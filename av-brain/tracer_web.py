#!/usr/bin/env python3
"""Pre-drive test bench for tracer.py: live composited video + tuning + motor checks in a browser.

    python3 tracer_web.py [--port 8000]   ->  http://<pi-ip>:8000

Motors stay off until ARM is pressed. ARM needs a heartbeat from the open page; if the tab closes,
the network drops or the page is hidden, the wheels stop within ~1 s. There is no authentication,
so only run this on a trusted network.
"""
import argparse
import json
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

import tracer as T

SCALE = 2
HEARTBEAT_TIMEOUT = 1.0
MANUAL_MAX_MS = 2000
AUTOSAVE_S = 0.8                       # wait this long after the last change before writing params to disk
LABELS = ("stop", "slow", "background")     # dataset/<label>/*.jpg, one folder per YOLO class
DATASET = Path(__file__).with_name("dataset")
SNAP_TIMEOUT = 2.0


def dataset_counts():
    return {name: len(list((DATASET / name).glob("*.jpg"))) for name in LABELS}


class Bench:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = b""
        self.frame_id = 0
        self.viewers = 0
        self.armed = False
        self.last_heartbeat = 0.0
        self.manual = (0.0, 0.0, 0.0)       # left, right, until (monotonic)
        self.jx = T.Junction()              # junction handler, see tracer.Junction
        self.save_lock = threading.Lock()
        self.save_timer = None
        self.saved_at = None
        self.save_error = None
        self.status = {}
        self.running = True
        self.cam = None
        self.drive = None
        self.drive_error = None
        self.exposure_dirty = False
        self.flip_dirty = False
        self.snap_lock = threading.Lock()   # one capture in flight at a time
        self.snap_req = None
        self.signs = None                   # signs.SignSystem, off until switched on from the page
        self.signs_error = None

    # --- commands from the web handlers -------------------------------------
    def snap(self, label):
        """Ask the loop for a full-size colour frame; returns the saved file name or raises."""
        with self.snap_lock:
            req = dict(label=label, done=threading.Event(), file=None, error=None)
            self.snap_req = req
            if not req["done"].wait(SNAP_TIMEOUT):
                self.snap_req = None
                raise RuntimeError("camera loop did not answer")
            if req["error"]:
                raise RuntimeError(req["error"])
            return req["file"]

    def set_armed(self, on):
        self.armed = bool(on)
        if on:
            self.last_heartbeat = time.monotonic()
            self.manual = (0.0, 0.0, 0.0)

    def pulse(self, side, speed, ms):
        if self.armed or self.drive is None:
            return False
        speed = max(-1.0, min(1.0, speed))
        until = time.monotonic() + min(ms, MANUAL_MAX_MS) / 1000
        self.manual = (speed if side == "left" else 0.0, speed if side == "right" else 0.0, until)
        return True

    def drive_cmd(self, left, right, ms):
        """Manual driving (ARM off): both wheels at once, each command only lasts `ms` so a lost page = stop."""
        if self.armed or self.drive is None:
            return False
        clamp = lambda v: max(-1.0, min(1.0, v))
        self.manual = (clamp(left), clamp(right), time.monotonic() + max(0, min(ms, 600)) / 1000)
        return True

    def autosave(self):
        """Every parameter change is written to params.json / sign_params.json (debounced), so a restart or power cut keeps it."""
        with self.save_lock:
            if self.save_timer:
                self.save_timer.cancel()
            self.save_timer = threading.Timer(AUTOSAVE_S, self._save_now)
            self.save_timer.daemon = True
            self.save_timer.start()

    def _save_now(self):
        try:
            T.save_params()
            if self.signs:
                self.signs.save_params()
            self.saved_at = time.time()
            self.save_error = None
        except Exception as e:
            self.save_error = f"{type(e).__name__}: {e}"

    def set_params(self, d):
        T.apply_params(d)
        if "EXPOSURE_US" in d or "GAIN" in d:
            self.exposure_dirty = True
        if "LEFT_INVERT" in d or "RIGHT_INVERT" in d or "VFLIP" in d or "HFLIP" in d:
            self.armed = False              # never change direction while driving
        if self.drive and ("LEFT_INVERT" in d or "RIGHT_INVERT" in d):
            self.drive.refresh_invert()
        if "VFLIP" in d or "HFLIP" in d:
            self.flip_dirty = True          # the loop reopens the camera with the new transform

    def save_snap(self, req):
        try:
            folder = DATASET / req["label"]
            folder.mkdir(parents=True, exist_ok=True)
            name = f"{time.strftime('%Y%m%d_%H%M%S')}_{int(time.time() * 1000) % 1000:03d}.jpg"
            if not cv2.imwrite(str(folder / name), T.grab_color(self.cam),
                               [cv2.IMWRITE_JPEG_QUALITY, 95]):
                raise OSError("imwrite failed")
            req["file"] = f"{req['label']}/{name}"
        except Exception as e:
            req["error"] = f"{type(e).__name__}: {e}"
        finally:
            req["done"].set()

    # --- the loop -----------------------------------------------------------
    def loop(self):
        pid = T.PID(T.KP, T.KI, T.KD)
        last_err = 0.0
        prev_t = time.monotonic()
        n, fps_t, fps = 0, prev_t, 0.0
        try:
            while self.running:
                if self.flip_dirty:
                    self.flip_dirty = False
                    if self.drive:
                        self.drive.stop()
                    self.cam.stop()
                    self.cam.close()
                    self.cam = T.open_camera()
                if self.exposure_dirty:
                    self.exposure_dirty = False
                    self.cam.set_controls({"ExposureTime": T.EXPOSURE_US, "AnalogueGain": T.GAIN})
                gray, uv = T.grab_lores(self.cam)
                req, self.snap_req = self.snap_req, None
                if req:
                    self.save_snap(req)
                now = time.monotonic()
                dt, prev_t = now - prev_t, now

                err, binary, near, far, info = T.find_line(gray, uv)
                stop_now, speed_scale = False, 1.0
                if self.signs:
                    self.signs.tick(lambda: T.grab_main(self.cam))
                    stop_now, speed_scale = self.signs.command(now)
                jx_cmd = None
                if self.armed:
                    jx_cmd = self.jx.update(info, err, now, self.signs)
                else:
                    self.jx.state, self.jx.scale = "idle", 1.0
                left, right, last_err = T.control_step(err, last_err, pid, dt, speed_scale * self.jx.scale, info["corner"])
                if jx_cmd:
                    left, right = jx_cmd
                    pid.prev = None
                info["jx"] = self.jx.label()
                if stop_now:
                    left = right = 0.0

                if self.armed and now - self.last_heartbeat > HEARTBEAT_TIMEOUT:
                    self.armed = False
                if self.drive:
                    if self.armed:
                        self.drive.set(left, right)
                    elif now < self.manual[2]:
                        self.drive.set(self.manual[0], self.manual[1])
                    else:
                        self.drive.stop()

                n += 1
                if now - fps_t >= 1.0:
                    fps, n, fps_t = n / (now - fps_t), 0, now
                sg = self.signs.status() if self.signs else None
                self.status = dict(fps=round(fps, 1), err=err, left=left, right=right,
                                   armed=self.armed, lost=err is None,
                                   drive_ok=self.drive is not None, drive_error=self.drive_error,
                                   params=T.get_params(), signs=sg, signs_error=self.signs_error,
                                   saved_at=self.saved_at, save_error=self.save_error,
                                   cross=info["cross"], jx=self.jx.label(), junction=info["junction"])

                if self.viewers:
                    jpg = cv2.imencode(".jpg", compose(gray, binary, err, near, far, left, right,
                                                       self.armed, fps, sg, info),
                                       [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
                    with self.cond:
                        self.jpeg, self.frame_id = jpg, self.frame_id + 1
                        self.cond.notify_all()
        finally:
            if self.drive:
                self.drive.stop()


def put(img, text, org, color=(255, 255, 255), scale=0.5, thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def compose(gray, binary, err, near, far, left, right, armed, fps, sg=None, info=None):
    """Camera frame + everything the controller sees/decides, at SCALE x."""
    s = s_ = SCALE
    vis = cv2.cvtColor(cv2.resize(gray, (T.W * s, T.H * s)), cv2.COLOR_GRAY2BGR)
    ry0, ry1, rx0, rx1 = T.roi_rect()           # the search window, adjustable live from the page
    y0, y1, x0, x1 = ry0 * s, ry1 * s, rx0 * s, rx1 * s
    roi_h = y1 - y0
    mask = cv2.resize(binary, (x1 - x0, roi_h), interpolation=cv2.INTER_NEAREST)

    dim = cv2.convertScaleAbs(vis, alpha=0.35)  # everything outside the window is darkened (uint8, fast)
    dim[y0:y1, x0:x1] = vis[y0:y1, x0:x1]
    vis = dim
    red = np.zeros((roi_h, x1 - x0, 3), np.uint8)
    red[:] = (0, 0, 255)
    red = cv2.bitwise_and(red, red, mask=mask)
    vis[y0:y1, x0:x1] = cv2.addWeighted(vis[y0:y1, x0:x1], 1.0, red, 0.55, 0)

    if info and info.get("red_mask") is not None:
        rm = cv2.resize(info["red_mask"], (T.W * s, T.H * s), interpolation=cv2.INTER_NEAREST)
        vis[rm > 0] = (0.4 * vis[rm > 0] + 0.6 * np.array((255, 0, 255))).astype(np.uint8)    # magenta = seen as red
    if info and T.JX_ON:                        # the junction decision line: a bar closer than this starts the manoeuvre
        row = int((ry1 - T.JX_TRIGGER_S * T.W / 2) * s)
        cv2.line(vis, (0, row), (T.W * s, row), (255, 0, 255), 1, cv2.LINE_AA)
        put(vis, "JUNCTION", (T.W * s - 96, row - 4), (255, 0, 255), 0.45)
    cx = T.W * s // 2
    mid = y0 + roi_h // 2
    cv2.rectangle(vis, (x0, y0), (x1 - 1, y1 - 1), (255, 255, 0), 2)
    cv2.line(vis, (x0, mid), (x1, mid), (255, 255, 0), 1, cv2.LINE_AA)
    put(vis, "FAR", (x0 + 6, y0 + 16), (255, 255, 0))
    put(vis, "NEAR", (x0 + 6, mid + 16), (255, 255, 0))
    cv2.line(vis, (cx, y0), (cx, y1), (0, 255, 0), 1, cv2.LINE_AA)

    def px(v):
        return int(cx + v * cx)
    if far is not None:
        cv2.circle(vis, (px(far), y0 + roi_h // 4), 7, (0, 165, 255), -1)
    if near is not None:
        cv2.circle(vis, (px(near), y0 + 3 * roi_h // 4), 7, (0, 255, 255), -1)
    if info and info.get("path"):               # advanced tracker: fitted centre line (s is in half-picture-widths from the ROI bottom)
        pl = np.array([[px(x), int((ry1 - s * T.W / 2) * s_)] for x, s in info["path"]], np.int32)
        cv2.polylines(vis, [pl], False, (255, 255, 255), 2, cv2.LINE_AA)
        if info.get("target"):
            tx, ts = info["target"]
            cv2.circle(vis, (px(max(-1.0, min(1.0, tx))), int((ry1 - ts * T.W / 2) * s_)), 8, (255, 0, 255), 2, cv2.LINE_AA)
    if err is not None:
        cv2.line(vis, (px(err), y0), (px(err), y1), (255, 80, 0), 3)
        cv2.arrowedLine(vis, (cx, y1 - 12), (px(err), y1 - 12), (255, 80, 0), 3, tipLength=0.2)
    else:
        put(vis, "LINE LOST", (cx - 90, mid), (0, 0, 255), 1.0, 2)

    # wheel command bars on both edges, centre = stopped
    top, bot = 40, max(80, y0 - 10)
    zero = (top + bot) // 2
    half = (bot - top) // 2
    for x, v, name in ((8, left, "L"), (T.W * s - 28, right, "R")):
        h = int(max(-1.0, min(1.0, v)) * half)
        cv2.rectangle(vis, (x, top), (x + 20, bot), (60, 60, 60), 1)
        cv2.rectangle(vis, (x, zero), (x + 20, zero - h), (0, 200, 0) if v >= 0 else (0, 0, 220), -1)
        cv2.line(vis, (x - 3, zero), (x + 23, zero), (255, 255, 255), 1)
        put(vis, f"{name} {v:+.2f}", (x - 2, top - 6))

    # binarized ROI picture-in-picture
    pip = cv2.resize(binary, ((x1 - x0) // (2 * s), roi_h // (2 * s)), interpolation=cv2.INTER_NEAREST)
    ph, pw = pip.shape
    vis[8:8 + ph, T.W * s - pw - 8:T.W * s - 8] = cv2.cvtColor(pip, cv2.COLOR_GRAY2BGR)
    cv2.rectangle(vis, (T.W * s - pw - 8, 8), (T.W * s - 8, 8 + ph), (255, 255, 255), 1)
    put(vis, "binary", (T.W * s - pw - 4, 8 + ph + 14))

    e = "lost" if err is None else f"{err:+.2f}"
    put(vis, f"{fps:4.1f} fps  err {e}", (96, 20), (255, 255, 255), 0.6)
    if info and err is not None:
        edge = {1: "  EDGE >>", -1: "  << EDGE"}.get(info["edge"], "")
        extra = f"  head {info['heading']:+.2f} curv {info['curv']:+.2f}" if info.get("path") else ""
        extra += "  COAST" if info.get("coast") else ""
        put(vis, f"corner {info['corner']:.2f}{edge}{extra}", (96, 92), (0, 165, 255) if info["corner"] > 0.05 else (160, 160, 160), 0.55)
    if info and (info.get("junction") or info.get("jx", "idle") != "idle"):
        jn = info.get("junction")
        arms = "" if not jn else "  " + "".join(c if jn[k] else "-" for c, k in (("L", "left"), ("S", "straight"), ("R", "right")))
        put(vis, f"JUNCTION{arms}  {info.get('jx', '')}", (96, 116), (0, 255, 255), 0.65, 2)
    if armed:
        cv2.rectangle(vis, (0, 0), (T.W * s - 1, T.H * s - 1), (0, 0, 255), 4)
        put(vis, "ARMED", (96, 44), (0, 0, 255), 0.7, 2)
    if sg and sg["enabled"]:
        f = T.W * s / T.CAP_W               # detector boxes are in main-stream (640x480) pixels
        for d in sg["dets"]:
            color = (0, 0, 255) if d["name"] == "stop" else (0, 200, 255)
            p0 = (int(d["x"] * f), int(d["y"] * f))
            cv2.rectangle(vis, p0, (int((d["x"] + d["w"]) * f), int((d["y"] + d["h"]) * f)), color, 2)
            put(vis, f"{d['name']} {d['conf']:.2f}", (p0[0], max(14, p0[1] - 6)), color)
        put(vis, f"sign {sg['state']}  {sg['ms']:.0f} ms", (96, 68), (0, 200, 255), 0.6)
    return vis


bench = Bench()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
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
        if self.path == "/":
            self.reply(200, PAGE.encode(), "text/html; charset=utf-8")
        elif self.path == "/api/state":
            self.reply(200, bench.status)
        elif self.path == "/api/dataset":
            self.reply(200, dataset_counts())
        elif self.path.startswith("/stream.mjpg"):
            self.stream()
        else:
            self.reply(404, {"error": "not found"})

    def stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        bench.viewers += 1
        last = bench.frame_id   # jpeg is only encoded while someone watches; wait for a fresh one
        try:
            while bench.running:
                with bench.cond:
                    if not bench.cond.wait_for(lambda: bench.frame_id != last, timeout=2):
                        continue
                    jpg, last = bench.jpeg, bench.frame_id
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                 % len(jpg) + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            bench.viewers -= 1

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self.reply(400, {"error": "bad json"})
        p = self.path
        if p == "/api/heartbeat":
            bench.last_heartbeat = time.monotonic()
            self.reply(200, {"ok": True})
        elif p == "/api/arm":
            if body.get("armed") and bench.drive is None:
                return self.reply(409, {"error": bench.drive_error or "motor driver not available"})
            bench.set_armed(body.get("armed"))
            self.reply(200, {"armed": bench.armed})
        elif p == "/api/stop":
            bench.armed = False
            bench.manual = (0.0, 0.0, 0.0)
            self.reply(200, {"armed": False})
        elif p == "/api/motor":
            ok = bench.pulse(body.get("side"), float(body.get("speed", 0.6)), int(body.get("ms", 1000)))
            self.reply(200 if ok else 409, {"ok": ok})
        elif p == "/api/jx":                # test: start a manoeuvre now (-1 left, 0 straight, 1 right, 2 stop first)
            ok = bench.armed and T.JX_ON
            if ok:
                bench.jx.start(max(-1, min(2, int(body.get("dir", 0)))), time.monotonic())
            self.reply(200 if ok else 409, {"ok": ok, "error": None if ok else "ARM 하고 교차로를 켜야 합니다"})
        elif p == "/api/drive":
            ok = bench.drive_cmd(float(body.get("left", 0)), float(body.get("right", 0)), int(body.get("ms", 300)))
            self.reply(200 if ok else 409, {"ok": ok})
        elif p == "/api/capture":
            if body.get("label") not in LABELS:
                return self.reply(400, {"error": f"label must be one of {list(LABELS)}"})
            if bench.armed:     # the extra colour conversion would stall the control loop
                return self.reply(409, {"error": "ARM 해제 후 촬영하세요"})
            try:
                file = bench.snap(body["label"])
            except RuntimeError as e:
                return self.reply(500, {"error": str(e)})
            self.reply(200, {"file": file, "counts": dataset_counts()})
        elif p == "/api/signs":
            if bench.signs is None:
                return self.reply(409, {"error": bench.signs_error or "sign model not loaded"})
            bench.signs.set_enabled(body.get("enabled"))
            self.reply(200, {"enabled": bench.signs.enabled})
        elif p == "/api/signs/params":
            if bench.signs is None:
                return self.reply(409, {"error": bench.signs_error or "sign model not loaded"})
            bench.signs.set_params(body)
            bench.autosave()
            self.reply(200, bench.signs.logic.p)
        elif p == "/api/params":
            bench.set_params(body)
            bench.autosave()
            self.reply(200, T.get_params())
        elif p == "/api/params/save":
            bench._save_now()
            self.reply(200, {"saved": str(T.PARAMS_FILE)})
        else:
            self.reply(404, {"error": "not found"})


PAGE = r"""<!doctype html>
<html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tracer Bench</title>
<style>
:root{--bg:#14161a;--panel:#1d2026;--line:#2d323b;--fg:#e6e8eb;--dim:#8b93a1;--ok:#3ecf6e;--bad:#ff4d4d;--acc:#4da3ff}
@media (prefers-color-scheme:light){:root{--bg:#f3f4f6;--panel:#fff;--line:#d9dce2;--fg:#1b1f26;--dim:#6b7280}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.4 system-ui,sans-serif}
main{max-width:1800px;margin:0 auto;padding:16px;display:grid;gap:16px;align-items:start;grid-template-columns:minmax(0,1.5fr) minmax(300px,1fr) minmax(300px,1fr)}
.col{display:grid;gap:16px;align-content:start}
main>section:first-child{position:sticky;top:16px}
@media (max-width:1300px){main{grid-template-columns:minmax(0,1fr) minmax(300px,380px)}.col:last-child{grid-column:1/-1;grid-template-columns:repeat(auto-fit,minmax(300px,1fr))}}
@media (max-width:860px){main{grid-template-columns:1fr}main>section:first-child{position:static}.col:last-child{grid-column:auto}}
.card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:12px}
h1{font-size:16px;margin:0 0 12px}h2{font-size:13px;margin:0 0 8px;color:var(--dim);font-weight:600}
img#v{width:100%;aspect-ratio:4/3;background:#000;border-radius:6px;display:block}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
button{font:inherit;color:var(--fg);background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:8px 12px;cursor:pointer}
button:hover{border-color:var(--acc)}
#arm{background:#1e5a34;border-color:var(--ok);color:#fff;font-weight:600}
#arm.on{background:#7a1f1f;border-color:var(--bad)}
#stop{background:var(--bad);border-color:var(--bad);color:#fff;font-weight:700;flex:1;padding:12px}
.s{display:grid;grid-template-columns:96px 1fr 56px;gap:8px;align-items:center;margin:6px 0}
.s span:last-child{text-align:right;font-variant-numeric:tabular-nums;color:var(--dim)}
input[type=range]{width:100%}
button.on{background:#1e5a34;border-color:var(--ok);color:#fff}
.pill{padding:2px 8px;border-radius:99px;font-size:12px;border:1px solid var(--line)}
.warn{color:var(--bad)}.dim{color:var(--dim)}
.legend{display:flex;gap:12px;flex-wrap:wrap;margin-top:8px;font-size:12px;color:var(--dim)}
.legend i{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:4px;vertical-align:-1px}
</style></head><body><main>
<section class="card"><h1>Tracer Bench <span id="st" class="pill">연결 중…</span></h1>
<img id="v" src="/stream.mjpg" alt="live">
<div class="legend">
<span><i style="background:#ff3b30"></i>검출된 선</span><span><i style="background:#00ffff"></i>가까운 밴드 중심</span>
<span><i style="background:#ffa500"></i>먼 밴드 중심</span><span><i style="background:#0050ff"></i>제어 오차</span>
<span><i style="background:#00ff00"></i>화면 중앙</span>
<span><i style="background:#00e5ff"></i>선 검색 영역: 영상의 하늘색 테두리를 끌어서 조절 (바깥은 어둡게 표시, 바로 반영)</span></div></section>
<section class="col">
<div class="card"><h2>주행</h2>
<div class="row"><button id="arm">ARM (주행 시작)</button><button id="stop">STOP (Space)</button></div>
<p class="dim" style="margin:8px 0 0">ARM 상태는 이 페이지가 열려 있고 보이는 동안만 유지됩니다. 탭을 닫거나 숨기면 1초 안에 정지합니다.
ARM 전에는 바퀴 명령이 영상의 L/R 막대로만 표시됩니다.</p></div>
<div class="card"><h2>교차로 (표지판으로 방향 결정)</h2>
<label class="row"><input type="checkbox" id="jx-on"> 사용: 교차로를 만나면 표지판이 정한 방향(없으면 아래 기본값)으로 갑니다</label>
<label class="row dim" style="margin-top:4px"><input type="checkbox" id="jx-color"> 빨간 가로선도 교차로 표시로 사용 (영상의 분홍색이 빨강으로 인식된 부분)</label>
<p class="dim" style="margin:8px 0 0">교차로는 선을 따라가다가 <b>선보다 훨씬 넓은 가로 막대</b>가 나오면 감지합니다. 영상에 <b>JUNCTION L S R</b>로 막대의 팔(왼쪽/직진/오른쪽)이 표시되고,
 원하는 방향의 팔이 없으면 직진 → T 기본값 → 반대쪽 순으로 바꿉니다. 한쪽으로만 꺾이고 직진이 없으면 교차로가 아니라 일반 코너입니다.</p>
<p id="jx-msg" class="dim" style="margin:8px 0">상태: -</p>
<div id="jx-map"></div><div id="jx-params"></div>
<div class="row" style="margin-top:8px"><button id="jx-l">왼쪽 시험</button><button id="jx-s">직진 시험</button><button id="jx-r">오른쪽 시험</button><button id="jx-x">정지 시험</button></div>
<p id="jx-test" class="dim" style="margin:8px 0 0">시험 버튼은 ARM 중에만 동작하고 지금 바로 그 동작을 시작합니다(바퀴를 띄워 두세요). 제자리 회전이 90°가 되도록 JX_TURN_S를 맞추세요.
 표지판은 교차로 앞에서 한 번 인식되면 10초(DIR_HOLD_S) 동안 기억됩니다.</p></div>
<div class="card"><h2>수동 조종 (ARM 해제 상태)</h2>
<div id="pad" style="display:grid;grid-template-columns:repeat(3,64px);gap:6px;justify-content:center;margin:4px 0 10px">
<span></span><button data-k="w">▲</button><span></span>
<button data-k="a">◀</button><button data-k="x" style="background:var(--bad);border-color:var(--bad);color:#fff">■</button><button data-k="d">▶</button>
<span></span><button data-k="s">▼</button><span></span></div>
<div class="s" style="grid-template-columns:96px 1fr 56px"><span>속도</span><input type="range" id="msp" min="0.1" max="1" step="0.05" value="0.5"><span id="mspv">0.50</span></div>
<p id="mdmsg" class="dim" style="margin:6px 0 0">버튼이나 W A S D / 방향키를 누르고 있는 동안만 움직입니다(키를 놓으면 정지, 두 키 동시에 누르면 곡선). 탭이 숨겨져도 정지합니다. 바퀴를 띄운 채로 먼저 확인하세요.</p></div>
<div class="card"><h2>파라미터</h2><div id="params"></div>
<div class="row" style="margin-top:8px"><button id="save">지금 저장</button><span id="savemsg" class="dim">값을 바꾸면 자동으로 저장됩니다</span></div></div>
<div class="card"><h2>방향 설정 (바꾸면 ARM이 해제됩니다)</h2><div id="toggles"></div>
<p class="dim" style="margin:8px 0 0">바퀴 반전은 전진 명령에 차가 뒤로 갈 때, 카메라 반전은 영상이 거꾸로 보일 때 켭니다. 직진이 한쪽으로 휘면 위 파라미터의 BALANCE로 맞춥니다(차가 오른쪽으로 쏠리면 +, 왼쪽으로 쏠리면 -). 카메라 반전은 카메라를 다시 열어서 1~2초 걸립니다. 파라미터 카드의 저장 버튼으로 저장해야 재시작 후에도 유지됩니다.</p></div>
</section>
<section class="col">
<div class="card"><h2>표지판 인식 (YOLO11n, cv2.dnn)</h2>
<label class="row"><input type="checkbox" id="sg-on"> 사용: 정지 표지판 → 멈춤, 속도제한 표지판 → 감속</label>
<p id="sg-msg" class="dim" style="margin:8px 0 0"></p><div id="sg-params"></div>
<p class="dim" style="margin:8px 0 0">켜져 있어도 ARM 전에는 바퀴가 움직이지 않고, 영상에 박스와 상태만 표시됩니다. 서비스를 재시작하면 꺼집니다.</p></div>
<div class="card"><h2>모터 점검 (ARM 해제 상태, 바퀴를 띄운 채로)</h2>
<div class="row" id="mt"></div><p id="mtmsg" class="dim" style="margin:8px 0 0">각 버튼은 0.6 속도로 1초 구동합니다.</p></div>
<div class="card"><h2>데이터 수집 (YOLO 학습용 컬러 프레임, ARM 해제 상태)</h2>
<div class="row" id="cap"></div>
<label class="row dim" style="margin-top:8px"><input type="checkbox" id="burst"> 연속 촬영 (0.5초 간격, 같은 버튼으로 중지)</label>
<p id="capmsg" class="dim" style="margin:8px 0 0">키보드 1 / 2 / 3 = 정지 / 감속 / 배경. dataset/&lt;클래스&gt;/ 에 640×480 JPEG로 저장됩니다.</p></div>
</section></main>
<script>
const SL={ROI_TOP:[0,220,1],ROI_BOTTOM:[20,240,1],ROI_LEFT:[0,280,1],ROI_RIGHT:[0,280,1],KP:[0,3,.01],KI:[0,1,.01],KD:[0,1,.01],BASE_SPEED:[0,1,.01],SLOW_ON_ERROR:[0,1,.01],LOST_SPIN:[0,1,.01],BALANCE:[-.3,.3,.01],
NEAR_W:[0,1,.05],MIN_AREA:[0,2000,10],MIN_CONTRAST:[0,120,1],EXPOSURE_US:[500,20000,100],GAIN:[1,16,.1],EDGE_W:[.2,1,.05],CORNER_SLOW:[0,1,.05],LOOKAHEAD:[.2,1,.05],TOPHAT_K:[16,120,2],COAST_S:[0,1.5,.05]};
const $=id=>document.getElementById(id);let armed=false,built=false,t;
const post=(u,b)=>fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{})}).then(r=>r.json().then(j=>({ok:r.ok,j})));
for(const [side,sp,l] of [['left',.6,'왼쪽 ▲'],['left',-.6,'왼쪽 ▼'],['right',.6,'오른쪽 ▲'],['right',-.6,'오른쪽 ▼']]){
 const b=document.createElement('button');b.textContent=l;
 b.onclick=async()=>{const r=await post('/api/motor',{side,speed:sp,ms:1000});$('mtmsg').textContent=r.ok?'구동 중…':'ARM을 해제하세요 / 모터 드라이버 없음'};
 $('mt').append(b)}
/* manual driving: hold to move, each command lasts 300 ms so a closed tab / lost link stops the car */
const MK={w:0,a:0,s:0,d:0};let mdTimer=null,mdActive=false;
function mdCalc(){const sp=+$('msp').value,f=MK.w-MK.s,t=MK.d-MK.a,cl=v=>Math.max(-1,Math.min(1,v));
 return [cl(f+t)*sp,cl(f-t)*sp]}
async function mdSend(){const [l,r]=mdCalc();
 if(!l&&!r){mdHalt();return}
 const x=await post('/api/drive',{left:l,right:r,ms:300});
 $('mdmsg').textContent=x.ok?`L ${l.toFixed(2)}  R ${r.toFixed(2)}`:'ARM을 해제하세요 / 모터 드라이버 없음';if(!x.ok)mdHalt()}
function mdStart(){if(!mdTimer){mdSend();mdTimer=setInterval(mdSend,120)}}
function mdHalt(){for(const k in MK)MK[k]=0;if(mdTimer){clearInterval(mdTimer);mdTimer=null}
 document.querySelectorAll('#pad button').forEach(b=>b.classList.remove('on'))}
function mdStop(){mdHalt();post('/api/stop')}
$('msp').oninput=()=>{$('mspv').textContent((+$('msp').value).toFixed(2))};
for(const b of document.querySelectorAll('#pad button')){const k=b.dataset.k;
 if(k==='x'){b.onclick=mdStop;continue}
 b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);MK[k]=1;b.classList.add('on');mdStart()});
 const up=()=>{MK[k]=0;b.classList.remove('on');if(!Object.values(MK).some(Boolean))mdStop()};
 b.addEventListener('pointerup',up);b.addEventListener('pointercancel',up)}
const KMAP={w:'w',a:'a',s:'s',d:'d',arrowup:'w',arrowleft:'a',arrowdown:'s',arrowright:'d'};
addEventListener('keydown',e=>{const k=KMAP[e.key.toLowerCase()];
 if(!k||e.repeat||e.ctrlKey||e.metaKey||e.altKey)return;
 if(k&&e.key.startsWith('Arrow')&&document.activeElement&&document.activeElement.tagName==='INPUT')return; /* keep arrows for sliders */
 e.preventDefault();MK[k]=1;document.querySelector(`#pad button[data-k=${k}]`).classList.add('on');mdStart()});
addEventListener('keyup',e=>{const k=KMAP[e.key.toLowerCase()];if(!k)return;
 MK[k]=0;document.querySelector(`#pad button[data-k=${k}]`).classList.remove('on');
 if(!Object.values(MK).some(Boolean)&&mdTimer)mdStop()});
addEventListener('blur',()=>{if(mdTimer)mdStop()});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&mdTimer)mdStop()});
/* junction card */
const DIRN=['무시','좌회전','직진','우회전','정지'];
const JXS={JX_TRIGGER_S:[.05,.7,.01],JX_PIVOT_S:[0,.3,.01],JX_FWD_S:[0,1.5,.05],JX_CONFIRM:[1,8,1],JX_SLOW:[0,1,.05],JX_SPEED:[.2,1,.05],JX_STOP_S:[.5,30,.5],JX_TURN_S:[.2,3,.05],JX_SPIN:[.2,1,.05],JX_COOLDOWN_S:[.5,6,.1],
RED_V:[100,200,1],RED_U:[90,170,1],RED_W:[.1,1,.05]};
const JXMAP=[['DIR_YIELD','양보 표지판 =','/api/signs/params',0],['DIR_PEDESTRIAN','횡단보도 표지판 =','/api/signs/params',0],
 ['DIR_NOENTRY','진입금지 표지판 =','/api/signs/params',0],['JX_DEFAULT','표지판이 없으면 =','/api/params',1],['JX_T_DIR','직진이 없는 T자에서 =','/api/params',2]];
const jxDone={};let jxSl=false;
function dirSelect(host,key,label,url,val,mode){const l=document.createElement('label');l.className='row';l.style.margin='6px 0';
 const ok=i=>mode===1?i>0:mode===2?(i===1||i===3):true;
 l.innerHTML=`<span style="min-width:170px">${label}</span><select>${DIRN.map((n,i)=>ok(i)?`<option value=${i} ${i===val?'selected':''}>${n}</option>`:'').join('')}</select>`;
 l.querySelector('select').onchange=e=>post(url,{[key]:+e.target.value});host.append(l)}
function jxBuild(p,sp){  /* the sign mappings appear once the sign module is switched on and reports its parameters */
 for(const [k,lb,url,md] of JXMAP){if(jxDone[k])continue;const v=url==='/api/params'?p[k]:(sp?sp[k]:undefined);if(v===undefined||v===null)continue;dirSelect($('jx-map'),k,lb,url,v,md);jxDone[k]=1}
 if(!jxSl){sliders($('jx-params'),JXS,p,'/api/params');jxSl=true}}
$('jx-on').onchange=e=>post('/api/params',{JX_ON:e.target.checked});
$('jx-color').onchange=e=>post('/api/params',{JX_COLOR:e.target.checked});
for(const [id,d] of [['jx-l',-1],['jx-s',0],['jx-r',1],['jx-x',2]])$(id).onclick=async()=>{const r=await post('/api/jx',{dir:d});$('jx-test').textContent=r.ok?'시작했습니다':(r.j.error||'실패')};
function jxView(s){$('jx-on').checked=!!s.params.JX_ON;$('jx-color').checked=!!s.params.JX_COLOR;
 const pend=s.signs&&s.signs.dir!=null?{'-1':'좌회전','0':'직진','1':'우회전','2':'정지'}[s.signs.dir]:'없음';
 const j=s.junction,arms=j?[j.left?'왼쪽':'',j.straight?'직진':'',j.right?'오른쪽':''].filter(Boolean).join('·')+` (거리 ${j.s.toFixed(2)}${j.red?', 빨간 표시':''})`:'없음';
 $('jx-msg').textContent=`상태 ${s.jx} · 보이는 교차로 ${arms} · 기억한 표지판 방향 ${pend}`;
 jxBuild(s.params,s.signs&&s.signs.params)}
const LB=[['stop','1','정지'],['slow','2','감속'],['background','3','배경']];let burst=null,busy=false;
function counts(c){for(const [l] of LB)$('c-'+l).textContent=c[l]}
function stopBurst(){if(burst){clearInterval(burst.id);$('b-'+burst.l).classList.remove('on');burst=null}}
async function snap(l){if(busy)return;busy=true;
 try{const r=await post('/api/capture',{label:l});
  if(r.ok){$('capmsg').textContent='저장됨: '+r.j.file;counts(r.j.counts)}else{$('capmsg').textContent=r.j.error||'촬영 실패';stopBurst()}
 }catch(e){$('capmsg').textContent='연결 끊김';stopBurst()}finally{busy=false}}
function capture(l){
 if($('burst').checked){const same=burst&&burst.l===l;stopBurst();
  if(!same){burst={l,id:setInterval(()=>snap(l),500)};$('b-'+l).classList.add('on');snap(l)}}
 else snap(l)}
for(const [l,k,n] of LB){const b=document.createElement('button');b.id='b-'+l;
 b.innerHTML=`${n} (${k}) · <span id="c-${l}">0</span>`;b.onclick=()=>capture(l);$('cap').append(b)}
addEventListener('keydown',e=>{const x=LB.find(v=>v[1]===e.key);if(x&&!e.repeat)capture(x[0])});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopBurst()});
fetch('/api/dataset').then(r=>r.json()).then(counts).catch(()=>{});
const SG={CONF:[.1,.95,.01],STOP_MIN_H:[10,200,1],SLOW_MIN_H:[10,200,1],CONFIRM:[1,8,1],STOP_HOLD_S:[.5,8,.1],
STOP_COOLDOWN_S:[0,15,.5],SLOW_SCALE:[.1,1,.05],SLOW_HOLD_S:[0,4,.1]};let sgBuilt=false;const tt={};
function sliders(d,spec,p,url){d.innerHTML='';
 for(const k in spec){const [mn,mx,st]=spec[k];const r=document.createElement('div');r.className='s';
  r.innerHTML=`<span>${k}</span><input type=range min=${mn} max=${mx} step=${st} value=${p[k]}><span>${p[k]}</span>`;
  const i=r.querySelector('input'),o=r.lastChild;i.dataset.k=k;i.dataset.u=url;
  i.oninput=()=>{o.textContent=i.value;clearTimeout(tt[url+k]);tt[url+k]=setTimeout(()=>post(url,{[k]:+i.value}),80)};d.append(r)}}
const TG=[['ADVANCED','고급 트래킹 (곡선 피팅·선행 조향·갭 복구)'],['LEFT_INVERT','왼쪽 바퀴 반전'],['RIGHT_INVERT','오른쪽 바퀴 반전'],['VFLIP','카메라 상하반전'],['HFLIP','카메라 좌우반전']];
function toggles(p){const d=$('toggles');d.innerHTML='';
 for(const [k,n] of TG){const l=document.createElement('label');l.className='row';l.style.margin='6px 0';
  l.innerHTML=`<input type=checkbox ${p[k]?'checked':''}> ${n}`;
  l.querySelector('input').onchange=e=>post('/api/params',{[k]:e.target.checked});d.append(l)}}
function build(p){sliders($('params'),SL,p,'/api/params');toggles(p);built=true}
/* drag the edges of the yellow search window right on the video; changes apply on the next frame */
const IW=320,IH=240,ROI={ROI_TOP:0,ROI_BOTTOM:IH,ROI_LEFT:0,ROI_RIGHT:0};let drag=null;
function setRoi(k,v){v=Math.round(v);ROI[k]=v;const i=document.querySelector(`#params input[data-k=${k}]`);
 if(i){i.value=v;i.oninput()}}
function edgeAt(e){const v=$('v'),b=v.getBoundingClientRect(),x=(e.clientX-b.left)/b.width*IW,y=(e.clientY-b.top)/b.height*IH,
 tx=10/b.width*IW,ty=10/b.height*IH,x1=IW-ROI.ROI_RIGHT,best=[];
 if(x>ROI.ROI_LEFT-tx&&x<x1+tx){best.push(['ROI_TOP',Math.abs(y-ROI.ROI_TOP)/ty],['ROI_BOTTOM',Math.abs(y-ROI.ROI_BOTTOM)/ty])}
 if(y>ROI.ROI_TOP-ty&&y<ROI.ROI_BOTTOM+ty){best.push(['ROI_LEFT',Math.abs(x-ROI.ROI_LEFT)/tx],['ROI_RIGHT',Math.abs(x-x1)/tx])}
 best.sort((a,b)=>a[1]-b[1]);return best.length&&best[0][1]<=1?{k:best[0][0],x,y}:null}
const vimg=$('v');vimg.style.touchAction='none';
vimg.addEventListener('pointerdown',e=>{const h=edgeAt(e);if(h){drag=h.k;vimg.setPointerCapture(e.pointerId);e.preventDefault()}});
vimg.addEventListener('pointermove',e=>{
 if(!drag){const h=edgeAt(e);vimg.style.cursor=h?(h.k.includes('TOP')||h.k.includes('BOTTOM')?'ns-resize':'ew-resize'):'';return}
 const b=vimg.getBoundingClientRect(),x=(e.clientX-b.left)/b.width*IW,y=(e.clientY-b.top)/b.height*IH;
 if(drag==='ROI_TOP')setRoi(drag,Math.max(0,Math.min(ROI.ROI_BOTTOM-20,y)));
 else if(drag==='ROI_BOTTOM')setRoi(drag,Math.min(IH,Math.max(ROI.ROI_TOP+20,y)));
 else if(drag==='ROI_LEFT')setRoi(drag,Math.max(0,Math.min(IW-ROI.ROI_RIGHT-40,x)));
 else setRoi(drag,Math.max(0,Math.min(IW-ROI.ROI_LEFT-40,IW-x)))});
vimg.addEventListener('pointerup',()=>{drag=null});vimg.addEventListener('pointercancel',()=>{drag=null});
$('sg-on').onchange=async e=>{const r=await post('/api/signs',{enabled:e.target.checked});if(!r.ok){e.target.checked=false;alert(r.j.error)}};
function signsView(s){const m=$('sg-msg'),c=$('sg-on');
 if(!s.signs){c.disabled=true;c.checked=false;m.textContent='모델을 불러오지 못했습니다: '+(s.signs_error||'models/tsd_256x320.onnx 없음');return}
 c.disabled=false;c.checked=s.signs.enabled;
 if(!sgBuilt){sliders($('sg-params'),SG,s.signs.params,'/api/signs/params');sgBuilt=true}
 const d=s.signs.dets.map(x=>x.name+' '+x.conf.toFixed(2)+' h'+Math.round(x.h)).join(', ')||'없음';
 m.textContent=s.signs.error?'오류로 꺼짐: '+s.signs.error:'상태 '+s.signs.state+' · 추론 '+s.signs.ms+' ms · 검출: '+d}
async function setArmed(on){const r=await post('/api/arm',{armed:on});if(!r.ok)alert(r.j.error);}
$('arm').onclick=()=>setArmed(!armed);
const stop=()=>post('/api/stop');$('stop').onclick=stop;
addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();stop()}});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop()});
$('save').onclick=async()=>{await post('/api/params/save')};
setInterval(()=>{if(armed)post('/api/heartbeat')},250);
setInterval(async()=>{try{const s=await (await fetch('/api/state')).json();if(!s.params)return;
 armed=s.armed;$('arm').classList.toggle('on',armed);$('arm').textContent=armed?'DISARM':'ARM (주행 시작)';
 const st=$('st');st.textContent=armed?'ARMED':(s.drive_ok?'PREVIEW':'모터 없음');st.className='pill '+(armed||!s.drive_ok?'warn':'');
 for(const k in ROI)if(s.params[k]!==undefined&&!drag)ROI[k]=s.params[k];
 if(s.save_error)$('savemsg').textContent='저장 실패: '+s.save_error;
 else if(s.saved_at)$('savemsg').textContent='자동 저장됨 '+new Date(s.saved_at*1000).toLocaleTimeString();
 signsView(s);jxView(s);if(!built)build(s.params)}catch(e){$('st').textContent='연결 끊김';armed=false}},300);
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--no-motors", action="store_true", help="do not touch GPIO")
    ap.add_argument("--signs", action="store_true", help="start with sign detection switched on")
    args = ap.parse_args()

    T.load_params()
    try:
        from signs import SignSystem
        bench.signs = SignSystem()
        bench.signs.set_enabled(args.signs)
    except Exception as e:          # the bench works without the model; the page says why
        bench.signs_error = f"{type(e).__name__}: {e}"
        print("sign detection unavailable:", bench.signs_error)
    if not args.no_motors:
        try:
            bench.drive = T.Drive()
        except Exception as e:      # keep the camera view usable without GPIO
            bench.drive_error = f"{type(e).__name__}: {e}"
            print("motor driver unavailable:", bench.drive_error)
    bench.cam = T.open_camera()
    worker = threading.Thread(target=bench.loop, daemon=True)
    worker.start()

    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    server.daemon_threads = True

    def shutdown(*_):
        bench.running = False
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    print(f"http://0.0.0.0:{args.port}  (motors {'on' if bench.drive else 'off'})")
    try:
        server.serve_forever()
    finally:
        bench.running = False
        worker.join(timeout=2)
        if bench.signs:
            bench.signs.close()
        if bench.drive:
            bench.drive.stop()
            bench.drive.close()
        bench.cam.stop()
        bench.cam.close()


if __name__ == "__main__":
    main()
