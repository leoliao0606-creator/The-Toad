"""Read-only local latest-result preview for the standalone Nano runner."""
import base64
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
from socketserver import ThreadingMixIn
import threading
import time
from urllib.parse import urlsplit, parse_qs
import cv2
from realtime import fresh_state


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class Preview:
    def __init__(self, port, max_age_ms):
        self.lock = threading.Lock()
        self.condition = threading.Condition(self.lock)
        self.row = None
        self.jpeg = None
        self.max_age_ms = max_age_ms
        self.probe = None
        page = Path(__file__).with_name('live_preview.html').read_bytes()
        owner = self
        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                request_started = time.monotonic()
                port = owner.server.server_address[1]
                if (self.headers.get('Host') not in ('127.0.0.1:'+str(port), 'localhost:'+str(port))
                        or self.headers.get('Sec-Fetch-Site') == 'cross-site'):
                    self.send_error(403)
                    return
                parsed = urlsplit(self.path)
                if parsed.path == '/':
                    payload, kind = page, 'text/html; charset=utf-8'
                elif parsed.path == '/api/latest':
                    try:
                        after = int(parse_qs(parsed.query).get('after',['-1'])[0])
                    except ValueError:
                        self.send_error(400)
                        return
                    wait_started = time.monotonic()
                    with owner.condition:
                        if after >= 0:
                            owner.condition.wait_for(lambda: owner.row is not None and owner.row['sequence'] != after, timeout=.5)
                        waited = time.monotonic()-wait_started
                        row = fresh_state(owner.row, time.monotonic(), owner.max_age_ms) if owner.row else None
                        value = {'result': row, 'image_base64': owner.jpeg}
                    value['server_wait_ms'] = waited*1000.
                    value['server_monotonic_s'] = time.monotonic()
                    payload, kind = json.dumps(value, allow_nan=False).encode(), 'application/json'
                elif self.path == '/api/clock':
                    payload, kind = json.dumps({'server_monotonic_s':time.monotonic()}).encode(), 'application/json'
                elif self.path == '/api/capture-probe' and owner.probe is not None:
                    payload, kind = json.dumps(owner.probe.snapshot()).encode(), 'application/json'
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(payload)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' data:; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'")
                self.end_headers()
                try:
                    self.wfile.write(payload)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            def log_message(self, *args):
                pass
        self.server = Server(('127.0.0.1', port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        print('Read-only preview: http://127.0.0.1:{}'.format(self.server.server_address[1]), flush=True)

    def publish(self, image, row):
        started = time.monotonic()
        image = image.copy()
        selected = row['selected']
        if selected:
            width, height = row['source_size']
            scales = (float(image.shape[1])/width, float(image.shape[0])/height)*2
            x1, y1, x2, y2 = [int(round(float(v*s))) for v, s in zip(selected['bbox'], scales)]
            cv2.rectangle(image, (x1,y1), (x2,y2), (100,220,120), 2)
            cv2.putText(image, 'B1 {:.2f}'.format(selected['confidence']), (x1,max(18,y1-5)),
                cv2.FONT_HERSHEY_SIMPLEX, .5, (100,220,120), 1)
        ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if not ok:
            raise RuntimeError('Preview JPEG encoding failed')
        with self.lock:
            self.row = deepcopy(row)
            self.jpeg = base64.b64encode(encoded.tobytes()).decode('ascii')
            self.row['preview_encode_publish_ms'] = (time.monotonic()-started)*1000.
            self.row['preview_completed_monotonic_s'] = time.monotonic()
            self.condition.notify_all()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.)
