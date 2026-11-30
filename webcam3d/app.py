#!/usr/bin/env python3
"""Webcam -> AprilTags -> 3D.   One program: finds the tags a USB webcam sees, works out each tag's position and tilt in space,
and shows them as a live 3D scene in the browser.

    python app.py                    # webcam 0, then open http://localhost:9100
    python app.py --webcam 1         # another webcam
    python app.py --demo             # no webcam: synthetic tags moving over a table
    python app.py --ref -1           # no reference tag: the camera is the origin of the 3D scene

Print the tags from ../cars/tags (6 cm: tags_id0-20_60mm.pdf). Tag 0 lying flat on the table is the floor of the 3D scene; tags 10 / 11 / 12
are drawn as car 1 / 2 / 3, every other tag as a plain card. Needs only opencv-python and numpy.
"""
import argparse
import json
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from engine import Engine          # noqa: E402

SETTINGS = HERE / "settings.json"


def make_handler(engine):
    page = HERE / "web" / "index.html"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def handle(self):
            try:    # a browser closing a tab mid-picture is normal
                super().handle()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def reply(self, code, body, ctype="application/json"):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                self.reply(200, page.read_bytes(), "text/html; charset=utf-8")
            elif path == "/api/state":
                self.reply(200, engine.state())
            elif path == "/stream.mjpg":
                self.stream()
            else:
                self.reply(404, {"error": "not found"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return self.reply(400, {"error": "bad json"})
            if self.path.split("?")[0] == "/api/params":
                engine.set_params(body)
                self.reply(200, engine.p)
            else:
                self.reply(404, {"error": "not found"})

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            engine.viewers += 1
            last = engine.frame_id
            try:
                while engine.running:
                    with engine.cond:
                        if not engine.cond.wait_for(lambda: engine.frame_id != last, timeout=2):
                            continue
                        jpg, last = engine.jpeg, engine.frame_id
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                engine.viewers -= 1

    return Handler


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=9100)
    ap.add_argument("--webcam", type=int, default=None, metavar="N", help="number of the USB webcam (default: the saved one, else 0)")
    ap.add_argument("--demo", action="store_true", help="no webcam: synthetic tags")
    ap.add_argument("--fov", type=float, default=None, help="horizontal field of view of the webcam in degrees (default 64)")
    ap.add_argument("--tag-cm", type=float, default=None, help="side of the black square of the printed tags in cm (default 6)")
    ap.add_argument("--ref", type=int, default=None, help="id of the tag lying on the table (default 0); -1 = none, the camera is the origin")
    ap.add_argument("--size", default=None, help="picture size asked from the webcam, e.g. 1280x720")
    ap.add_argument("--no-browser", action="store_true", help="do not open the page")
    args = ap.parse_args(argv)
    over = dict(fov_deg=args.fov, tag_cm=args.tag_cm, ref_id=args.ref)
    if args.size:
        over["size"] = [int(v) for v in args.size.lower().split("x")]
    engine = Engine(demo=args.demo, webcam=args.webcam, overrides=over, settings_path=SETTINGS)
    threading.Thread(target=engine.loop, daemon=True).start()
    server = ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(engine))
    server.daemon_threads = True
    url = f"http://localhost:{args.port}"
    print(f"webcam3d on {url}  ({'demo' if args.demo else 'webcam %d' % engine.p['webcam']}, tag {engine.p['tag_cm']} cm, fov {engine.p['fov_deg']} deg)")
    if not args.no_browser:
        threading.Timer(1.0, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        engine.running = False


if __name__ == "__main__":
    main()
