#!/usr/bin/env python3
"""Exhibition dashboard for the camera cars: one page with every car's live picture and the numbers that matter.

    python showcase/server.py                # http://localhost:9000   (also reachable from other devices on the network)
    python showcase/server.py --port 8000 --cars showcase/cars.json

It runs on a PC, reads each car's bench (port 8090) and hands the browser one tidy JSON plus the pictures. It never
arms or drives a car; the only thing it can send is STOP (the page's emergency button). Standard library only.
A car that is off or unreachable shows as OFFLINE and does not disturb the others.
"""
import argparse
import http.client
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
POLL_S = 0.35
OFFLINE_AFTER_S = 2.0


class Relay:
    """One shared upstream MJPEG connection per (car, view). Only open while someone watches, so the car does no
    extra work when nobody looks."""

    def __init__(self, car, view):
        self.car, self.view = car, view
        self.cond = threading.Condition()
        self.jpeg, self.fid, self.clients = b"", 0, 0
        self.thread = None

    def add(self):
        with self.cond:
            self.clients += 1
            if self.thread is None or not self.thread.is_alive():
                self.thread = threading.Thread(target=self._run, daemon=True)
                self.thread.start()

    def remove(self):
        with self.cond:
            self.clients -= 1

    def _run(self):
        path = "/stream.mjpg" + ("?view=color" if self.view == "color" else "")
        while self.clients > 0:
            conn = None
            try:
                conn = http.client.HTTPConnection(self.car.host, self.car.port, timeout=5)
                conn.request("GET", path)
                resp = conn.getresponse()
                buf = b""
                while self.clients > 0:
                    chunk = resp.read(65536)
                    if not chunk:
                        break
                    buf += chunk
                    while True:
                        a = buf.find(b"\xff\xd8")
                        b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                        if a < 0 or b < 0:
                            break
                        with self.cond:
                            self.jpeg, self.fid = buf[a:b + 2], self.fid + 1
                            self.cond.notify_all()
                        buf = buf[b + 2:]
            except Exception:
                time.sleep(1.0)
            finally:
                if conn:
                    conn.close()


class Car:
    def __init__(self, cfg):
        self.id = cfg["id"]
        self.name = cfg.get("name", self.id)
        self.host = cfg["host"]
        self.port = int(cfg.get("port", 8090))
        self.hidden_if_offline = bool(cfg.get("hide_if_offline", False))
        self.role = cfg.get("role", "car")                   # "overhead" = the ceiling camera (its own page: /3d), not a car card
        self.floor = (0.0, b"", "")                          # cached bird's-eye picture of an overhead node
        self.state, self.seen = None, 0.0
        self.relays = {"color": Relay(self, "color"), "gray": Relay(self, "gray")}

    def poll_forever(self):
        conn = None
        while True:
            try:
                if conn is None:
                    conn = http.client.HTTPConnection(self.host, self.port, timeout=1.5)
                conn.request("GET", "/api/state")
                self.state, self.seen = json.loads(conn.getresponse().read()), time.time()
            except Exception:
                if conn:
                    conn.close()
                conn = None
            time.sleep(POLL_S)

    @property
    def online(self):
        return self.state is not None and time.time() - self.seen < OFFLINE_AFTER_S

    def floor_picture(self):
        """bird's-eye JPEG of the overhead node (cached 0.4 s) -> (bytes, "xmin,xmax,ymin,ymax")"""
        if time.time() - self.floor[0] < 0.4 and self.floor[1]:
            return self.floor[1], self.floor[2]
        conn = http.client.HTTPConnection(self.host, self.port, timeout=4)
        try:
            conn.request("GET", "/floor.jpg")
            r = conn.getresponse()
            body = r.read()
            if r.status != 200:
                return b"", ""
            self.floor = (time.time(), body, r.getheader("X-View-Cm") or "")
        finally:
            conn.close()
        return self.floor[1], self.floor[2]

    def summary(self):
        s = self.state if self.online else None
        out = dict(id=self.id, name=self.name, host=self.host, online=self.online, hidden=self.hidden_if_offline and not self.online, role=self.role)
        if not s:
            return out
        if self.role == "overhead":
            out.update(fps=s.get("fps"), cars=len(s.get("tags") or []), calibrated=(s.get("camera") or {}).get("calibrated"), demo=s.get("demo"), webcam=s.get("webcam"),
                       wifi=(s.get("sys") or {}).get("wifi"), temp=(s.get("sys") or {}).get("temp"))
            return out
        tg = s.get("tags") or {}
        p = s.get("params") or {}
        sy = s.get("sys") or {}
        out.update(
            armed=s.get("armed"), lost=s.get("lost"), err=s.get("err"), left=s.get("left"), right=s.get("right"),
            fps=s.get("fps"), drive_ok=s.get("drive_ok"), mode=(s.get("ind") or {}).get("mode"),
            wifi=sy.get("wifi"),
            temp=sy.get("temp"), cpu=sy.get("cpu"), mhz=sy.get("mhz"), undervolt=sy.get("undervolt"), video_fps=sy.get("video_fps"),
            line=dict(mode=p.get("LINE_MODE"), hue=p.get("LINE_HUE_DEG")),
            speed=p.get("BASE_SPEED"),
            tags=dict(enabled=tg.get("enabled"), state=tg.get("state"), seen=[dict(id=t["id"], side=t["side"]) for t in tg.get("tags", [])],
                      pose=tg.get("pose"), follow=tg.get("follow"),
                      ids={k: (tg.get("params") or {}).get(k) for k in ("ID_STOP", "ID_HALT", "ID_SLOW", "ID_FAST", "ID_LEAD")}),
        )
        return out


CARS = []


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def handle(self):
        try:    # the browser closing a tab / navigating away mid-picture is normal, not an error worth a traceback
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
            self.reply(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/api/cars":
            self.reply(200, dict(time=time.time(), cars=[c.summary() for c in CARS if c.role != "overhead"],
                                 overhead=next((c.summary() for c in CARS if c.role == "overhead"), None)))
        elif path in ("/webcam", "/webcam/"):
            self.reply(200, (HERE / "webcam.html").read_bytes(), "text/html; charset=utf-8")
        elif path in ("/3d", "/3d/"):
            self.reply(200, (HERE / "view3d.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/api/overhead":
            node = next((c for c in CARS if c.role == "overhead" and c.online), None)
            self.reply(200, node.state, ) if node else self.reply(503, {"error": "overhead camera offline"})
        elif path == "/overhead/floor.jpg":
            node = next((c for c in CARS if c.role == "overhead" and c.online), None)
            if node is None:
                return self.reply(503, {"error": "overhead camera offline"})
            try:
                jpg, view = node.floor_picture()
            except Exception:
                jpg = b""
            if not jpg:
                return self.reply(503, {"error": "no picture yet"})
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(jpg)
        elif path.startswith("/api/wifi/"):
            car = next((c for c in CARS if c.id == path.split("/")[3]), None)
            if car is None or not car.online:
                return self.reply(503, {"error": "offline"})
            self.proxy_wifi(car, "GET", "/api/wifi" + ("?" + self.path.partition("?")[2] if "?" in self.path else ""))
        elif path.startswith("/stream/"):
            car = next((c for c in CARS if c.id == path.split("/")[2]), None)
            if car is None or not car.online:
                return self.reply(503, {"error": "offline"})
            self.stream(car.relays["color" if "view=color" in self.path else "gray"])
        else:
            self.reply(404, {"error": "not found"})

    def stream(self, relay):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        relay.add()
        last = relay.fid
        try:
            while True:
                with relay.cond:
                    if not relay.cond.wait_for(lambda: relay.fid != last, timeout=3):
                        if not relay.car.online:
                            break
                        continue
                    jpg, last = relay.jpeg, relay.fid
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        finally:
            relay.remove()

    def proxy_wifi(self, car, method, path, body=None):
        """Hand a Wi-Fi request to one car's bench and return its answer unchanged (the password only passes through)."""
        try:
            conn = http.client.HTTPConnection(car.host, car.port, timeout=30)
            conn.request(method, path, body=body, headers={"Content-Type": "application/json"})
            resp = conn.getresponse()
            self.reply(resp.status, resp.read())
            conn.close()
        except Exception as e:
            self.reply(502, {"ok": False, "text": "차량에 연결하지 못했습니다 (" + type(e).__name__ + ")"})

    def proxy_overhead(self, path, body):
        """settings / calibration of the overhead (webcam) node, called from the /webcam page"""
        node = next((c for c in CARS if c.role == "overhead" and c.online), None)
        if node is None:
            return self.reply(503, {"ok": False, "text": "카메라 노드에 연결돼 있지 않습니다"})
        try:
            conn = http.client.HTTPConnection(node.host, node.port, timeout=10)
            conn.request("POST", path, body=body, headers={"Content-Type": "application/json"})
            resp = conn.getresponse()
            self.reply(resp.status, resp.read())
            conn.close()
        except Exception as e:
            self.reply(502, {"ok": False, "text": "카메라 노드에 연결하지 못했습니다 (" + type(e).__name__ + ")"})

    def do_POST(self):
        if self.path.split("?")[0] in ("/api/overhead/params", "/api/overhead/calibrate"):
            n = int(self.headers.get("Content-Length") or 0)
            return self.proxy_overhead("/api/" + self.path.split("?")[0].split("/")[3], self.rfile.read(n) or b"{}")
        parts = self.path.split("?")[0].split("/")
        if len(parts) == 5 and parts[1] == "api" and parts[2] == "wifi" and parts[4] in ("connect", "confirm", "prefer"):
            car = next((c for c in CARS if c.id == parts[3]), None)
            if car is None or not car.online:
                return self.reply(503, {"ok": False, "text": "이 차는 지금 연결돼 있지 않습니다"})
            n = int(self.headers.get("Content-Length") or 0)
            return self.proxy_wifi(car, "POST", "/api/wifi/" + parts[4], self.rfile.read(n) or b"{}")
        if self.path.split("?")[0] == "/api/stopall":
            done = {}
            for c in CARS:
                try:
                    conn = http.client.HTTPConnection(c.host, c.port, timeout=1.5)
                    conn.request("POST", "/api/stop", body=b"{}", headers={"Content-Type": "application/json"})
                    done[c.id] = conn.getresponse().status
                    conn.close()
                except Exception as e:
                    done[c.id] = type(e).__name__
            self.reply(200, done)
        else:
            self.reply(404, {"error": "not found"})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--bind", default="0.0.0.0", help="127.0.0.1 = this PC only")
    ap.add_argument("--cars", default=str(HERE / "cars.json"))
    args = ap.parse_args()
    for cfg in json.loads(Path(args.cars).read_text(encoding="utf-8")):
        CARS.append(Car(cfg))
        threading.Thread(target=CARS[-1].poll_forever, daemon=True).start()
    server = ThreadingHTTPServer((args.bind, args.port), Handler)
    server.daemon_threads = True
    print(f"showcase on http://localhost:{args.port}  ({len(CARS)} cars: {', '.join(c.id + '=' + c.host for c in CARS)})")
    print("add ?mock=1 to the address to preview the layout without any car")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
