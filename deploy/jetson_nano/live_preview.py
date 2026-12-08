"""Local latest-result preview with an optional touch selector."""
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
from realtime import FROZEN_REPEATS, fresh_state


def draw_arm(image, arm, source_size):
    """Arm overlay: ring = where the arm points (measured), cross = the planned aim; state text."""
    width, height = source_size
    sx, sy = float(image.shape[1]) / width, float(image.shape[0]) / height
    overlay = arm.get('overlay') or {}
    point = overlay.get('boresight_px')
    if point:
        cv2.circle(image, (int(round(point[0] * sx)), int(round(point[1] * sy))), 14, (60, 200, 255), 2)
    point = overlay.get('aim_px')
    if point:
        x, y = int(round(point[0] * sx)), int(round(point[1] * sy))
        cv2.line(image, (x - 12, y), (x + 12, y), (255, 120, 220), 2)
        cv2.line(image, (x, y - 12), (x, y + 12), (255, 120, 220), 2)
    text = 'arm {} {}'.format(arm.get('mode'), arm.get('state'))
    if arm.get('error_deg') is not None:
        text += ' {:.1f} deg off'.format(arm['error_deg'])
    if arm.get('check_failed'):
        text += ' CHECK FAILED: ' + arm['check_failed'].get('suggestion', '')
    elif arm.get('controller') == 'stopped':
        text += ' ' + str(arm.get('message'))[:60]
    cv2.putText(image, text, (8, image.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 0, 0), 3)
    cv2.putText(image, text, (8, image.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, .5, (240, 240, 240), 1)
    return image


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class Preview:
    def __init__(self, port, max_age_ms, selection=None):
        self.lock = threading.Lock()
        self.condition = threading.Condition(self.lock)
        self.row = None
        self.jpeg = None
        self.max_age_ms = max_age_ms
        self.probe = None
        self.selection = selection
        page = Path(__file__).with_name('touch_preview.html' if selection else 'live_preview.html').read_bytes()
        self.incoming = None
        self.closed = False
        self.encoder = None
        owner = self
        class Handler(BaseHTTPRequestHandler):
            def local_request(self):
                port = owner.server.server_address[1]
                return (self.headers.get('Host') in ('127.0.0.1:'+str(port), 'localhost:'+str(port))
                        and self.headers.get('Sec-Fetch-Site') != 'cross-site')

            def do_GET(self):
                if not self.local_request():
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
                        row = owner.row
                        if row is not None:
                            frozen = row.get('capture_repeated_frames', 0) >= FROZEN_REPEATS
                            row = fresh_state(row, time.monotonic(), owner.max_age_ms, frozen=frozen)
                        value = {'result': row, 'image_base64': owner.jpeg}
                    if row is not None and selection is not None:
                        row['touch_target'] = selection.snapshot()
                        if row['selected'] is not None and not selection.is_current(row['selected']):
                            row = fresh_state(row, time.monotonic(), owner.max_age_ms, frozen=True)
                            row['stale_reason'] = 'selection_changed'
                        if not row['fresh']:
                            row['touch_candidates'] = []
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
                self.respond(payload, kind)

            def do_POST(self):
                if selection is None or self.path != '/api/target':
                    self.send_error(404)
                    return
                if (not self.local_request() or self.headers.get('Origin') != 'http://' + self.headers['Host']
                        or self.headers.get_content_type() != 'application/json'):
                    self.send_error(403)
                    return
                try:
                    size = int(self.headers.get('Content-Length', '0'))
                    if not 0 < size <= 256:
                        raise ValueError('invalid request size')
                    data = json.loads(self.rfile.read(size).decode('utf-8'))
                    if not isinstance(data, dict):
                        raise ValueError('invalid target request')
                    if data.get('action') == 'clear':
                        selection.clear()
                        accepted = True
                    elif (data.get('action') == 'choose' and type(data.get('sequence')) is int
                          and type(data.get('index')) is int):
                        accepted = selection.choose(data['sequence'], data['index'], time.monotonic())
                    else:
                        raise ValueError('invalid target request')
                except (ValueError, UnicodeError):
                    self.send_error(400)
                    return
                payload = json.dumps({'accepted': accepted}).encode()
                self.respond(payload, 'application/json', 200 if accepted else 409)

            def respond(self, payload, kind, status=200):
                self.send_response(status)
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
        if self.selection is not None:
            self.encoder = threading.Thread(target=self.encode_latest, daemon=True)
            self.encoder.start()
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        print('{}: http://127.0.0.1:{}'.format('Touch preview' if selection else 'Read-only preview',
                                               self.server.server_address[1]), flush=True)

    def publish(self, image, row):
        if self.selection is not None:
            # Keep one pending image and its observations. Slow JPEG work never queues up on the control loop.
            with self.condition:
                self.incoming = (image, dict(row))
                self.condition.notify_all()
            return
        self.encode(image, row)

    def encode_latest(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.incoming is not None)
                if self.closed:
                    return
                image, row = self.incoming
                self.incoming = None
            height, width = image.shape[:2]
            if width > 800:
                image = cv2.resize(image, (800, int(round(height * 800. / width))), interpolation=cv2.INTER_AREA)
            self.encode(image, row)

    def encode(self, image, row):
        started = time.monotonic()
        selected = row['selected']
        if selected and self.selection is None:
            image = image.copy()
            width, height = row['source_size']
            scales = (float(image.shape[1])/width, float(image.shape[0])/height)*2
            x1, y1, x2, y2 = [int(round(float(v*s))) for v, s in zip(selected['bbox'], scales)]
            cv2.rectangle(image, (x1,y1), (x2,y2), (100,220,120), 2)
            cv2.putText(image, 'B1 {:.2f}'.format(selected['confidence']), (x1,max(18,y1-5)),
                cv2.FONT_HERSHEY_SIMPLEX, .5, (100,220,120), 1)
        arm = row.get('arm')
        if arm and self.selection is None:
            image = draw_arm(image if selected else image.copy(), arm, row['source_size'])
        ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if not ok:
            raise RuntimeError('Preview JPEG encoding failed')
        with self.lock:
            self.row = deepcopy(row)
            self.jpeg = base64.b64encode(encoded.tobytes()).decode('ascii')
            self.row['preview_encode_publish_ms'] = (time.monotonic()-started)*1000.
            self.row['preview_completed_monotonic_s'] = time.monotonic()
            self.condition.notify_all()
        if self.selection is not None and self.probe is not None:
            self.probe.result(self.row)

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()
        if self.encoder is not None:
            self.encoder.join(timeout=2.)
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.)
