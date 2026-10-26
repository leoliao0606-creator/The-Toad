"""Local-only HTTP interface for synchronized recording inspection."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from .devices import available_devices
from .viewer_engine import ComparisonEngine


def make_handler(engine: ComparisonEngine):
    assets = Path(__file__).resolve().with_name("viewer_assets")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _json(self, data, status=200):
            body = json.dumps(data, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            target = urlsplit(self.path)
            if target.path == "/api/catalog":
                self._json(engine.catalog)
            elif target.path == "/api/devices":
                self._json(available_devices())
            elif target.path in {"/api/frame", "/api/state"}:
                try:
                    after = parse_qs(target.query).get("after", [None])[0]
                    after = int(after) if after is not None else None
                    self._json(engine.snapshot(after=after, timeout=1.))
                except ValueError:
                    self._json({"error": "Invalid revision"}, 400)
            elif target.path == "/api/health":
                self._json({"status": "ok"})
            elif target.path in {"/", "/viewer.css", "/viewer.js"}:
                filename = "index.html" if target.path == "/" else target.path[1:]
                path = assets / filename
                if not path.is_file():
                    self._json({"error": "Viewer asset not found"}, 404)
                    return
                body = path.read_bytes()
                mime = {".html": "text/html", ".css": "text/css", ".js": "text/javascript"}[path.suffix]
                self.send_response(200)
                self.send_header("Content-Type", mime + "; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-cache")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                self.wfile.write(body)
            else:
                self._json({"error": "Not found"}, 404)

        def do_POST(self):
            if urlsplit(self.path).path != "/api/control":
                self._json({"error": "Not found"}, 404)
                return
            origin = self.headers.get("Origin")
            allowed = {f"http://127.0.0.1:{self.server.server_port}", f"http://localhost:{self.server.server_port}"}
            if origin and origin not in allowed:
                self._json({"error": "Cross-origin control is not allowed"}, 403)
                return
            if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                self._json({"error": "Use application/json"}, 415)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 65536:
                    self._json({"error": "Control body is missing or too large"}, 413)
                    return
                command = json.loads(self.rfile.read(length))
                self._json(engine.control(command))
            except (ValueError, TypeError) as error:
                self._json({"error": str(error)}, 400)
            except RuntimeError as error:
                self._json({"error": str(error), "state": engine.snapshot()}, 503)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--display-width", type=int, default=960, help="Width of each comparison panel")
    parser.add_argument("--video", type=Path, action="append", default=[],
                        help="Register a local recording; repeat for multiple files")
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error("Port must be in 0..65535")
    try:
        engine = ComparisonEngine(args.root, display_width=args.display_width, video_paths=args.video)
    except (ValueError, OSError, RuntimeError) as error:
        parser.exit(2, f"Viewer could not load its inputs: {error}\n")
    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(engine))
    except OSError as error:
        engine.close()
        parser.exit(2, f"Viewer could not bind port {args.port}: {error}. Try --port with another unused port.\n")
    print(f"The Toad comparison viewer: http://127.0.0.1:{server.server_port}", flush=True)
    print("Playback is paused. Saved timing is not live sensor-to-output latency.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        engine.close()


if __name__ == "__main__":
    main()
