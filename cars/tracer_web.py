#!/usr/bin/env python3
"""Test bench + driving console for the cars (tracer.py, tags.py): live composited video + tuning + motor checks in a browser.

    python3 tracer_web.py [--port 8090]   ->  http://<pi-ip>:8090

Motors stay off until ARM is pressed. ARM needs a heartbeat from the open page; if the tab closes,
the network drops or the page is hidden, the wheels stop within ~1 s. There is no authentication,
so only run this on a trusted network.
"""
import argparse
import json
import signal
import subprocess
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
COLOR_FPS = 15                          # the colour picture (for showing the car off) is made at most this often, only while watched
COLOR_GAIN = 2.2                        # the exposure is fixed for the line, so the floor is dark: brighten the colour picture by this
AUTOSAVE_S = 0.8                       # wait this long after the last change before writing params to disk
SYS = {}                                # Pi health (temperature, CPU, power flags, video fps), refreshed by sys_loop


def _read(path):
    with open(path) as f:
        return f.read().strip()


def sys_loop(bench):
    """Every 2 s: CPU temperature, clock, load, memory and the firmware's power/throttle flags. Never touches the control loop."""
    prev = None
    wifi_every = 0
    while bench.running:
        d = {}
        try:
            d["temp"] = int(_read("/sys/class/thermal/thermal_zone0/temp")) / 1000
        except Exception:
            pass
        try:
            d["mhz"] = int(_read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq")) // 1000
        except Exception:
            pass
        try:
            v = [int(x) for x in _read("/proc/stat").splitlines()[0].split()[1:]]
            idle, tot = v[3] + v[4], sum(v)
            if prev:
                d["cpu"] = round(100 * (1 - (idle - prev[0]) / max(1, tot - prev[1])))
            prev = (idle, tot)
        except Exception:
            pass
        try:
            m = {l.split(":")[0]: int(l.split()[1]) for l in _read("/proc/meminfo").splitlines()}
            d["mem"] = round(100 * (1 - m["MemAvailable"] / m["MemTotal"]))
        except Exception:
            pass
        try:
            out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2).stdout
            t = int(out.split("=")[1], 16)
            d["throttled"] = hex(t)
            d["undervolt"] = bool(t & 0x1)          # under-voltage right now
            d["capped"] = bool(t & 0x2)             # clock capped right now
            d["slowed"] = bool(t & 0x4)             # throttled right now
            d["hot"] = bool(t & 0x8)                # soft temperature limit right now
            d["undervolt_past"] = bool(t & 0x10000) # since boot
            d["throttled_past"] = bool(t & 0x40000)
        except Exception:
            pass
        if wifi_every <= 0 and getattr(bench, "wifi", None):
            try:
                d["wifi"] = bench.wifi.summary()
            except Exception:
                pass
            wifi_every = 5
        wifi_every -= 1
        SYS.update(d)
        time.sleep(2.0)


class Bench:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = b""
        self.frame_id = 0
        self.viewers = 0
        self._shot = None                   # latest frame + decisions for the video thread (the control loop only drops it off)
        self._shot_evt = threading.Event()
        self.cond_c = threading.Condition()  # the colour stream has its own picture, counter and viewers
        self.jpeg_c = b""
        self.frame_id_c = 0
        self.viewers_c = 0
        self._cshot = None
        self._cshot_evt = threading.Event()
        self.armed = False
        self.last_heartbeat = 0.0
        self.manual = (0.0, 0.0, 0.0)       # left, right, until (monotonic)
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
        self.tags = None                    # tags.TagSystem, off until switched on from the page
        self.tags_error = None
        self.wifi = None                    # wifi.Wifi: which network the car is on and a safe way to change it
        self.ind = None                     # indicator.Indicator (status LED + buzzer), None if the pins could not be opened
        self.ind_error = None

    # --- commands from the web handlers -------------------------------------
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
        """Every parameter change is written to params.json / tag_params.json (debounced), so a restart or power cut keeps it."""
        with self.save_lock:
            if self.save_timer:
                self.save_timer.cancel()
            self.save_timer = threading.Timer(AUTOSAVE_S, self._save_now)
            self.save_timer.daemon = True
            self.save_timer.start()

    def _save_now(self):
        try:
            T.save_params()
            if self.tags:
                self.tags.save_params()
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
                yuv = self.cam.capture_array("lores")
                gray = T.line_image(yuv)
                now = time.monotonic()
                dt, prev_t = now - prev_t, now

                err, binary, near, far, info = T.find_line(gray, self.tags.masks(now) if self.tags else ())
                stop_now, speed_scale = False, 1.0
                if self.tags:
                    self.tags.tick(lambda: T.grab_main(self.cam))
                    stop_now, speed_scale = self.tags.command(now)
                left, right, last_err = T.control_step(err, last_err, pid, dt, speed_scale, info["corner"])
                if stop_now:
                    left = right = self.tags.back(now) if self.tags else 0.0      # 0 = stand still; < 0 = reverse straight
                    pid.prev = None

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
                tg = self.tags.status() if self.tags else None
                self.status = dict(fps=round(fps, 1), err=err, left=left, right=right,
                                   armed=self.armed, lost=err is None,
                                   drive_ok=self.drive is not None, drive_error=self.drive_error,
                                   params=T.get_params(), tags=tg, tags_error=self.tags_error,
                                   saved_at=self.saved_at, save_error=self.save_error, sys=dict(SYS),
                                   ind=dict(self.ind.info(), ok=True) if self.ind else dict(ok=False, error=self.ind_error))

                if self.ind:                                    # LED colour + beeps follow the status (own thread, never blocks)
                    self.ind.update(self.status, T.INDICATOR_ON, T.BUZZER_ON, now)
                if self.viewers and not self._shot_evt.is_set():
                    # hand the picture to the video thread (copies: the loop goes on at once); drawing and JPEG coding
                    # no longer run inside the control loop, so watching the page does not slow it down
                    self._shot = (gray.copy(), None if binary is None else binary.copy(), err, near, far, left, right,
                                  self.armed, fps, tg, info)
                    self._shot_evt.set()
                if self.viewers_c and not self._cshot_evt.is_set():
                    self._cshot = (yuv, info)                   # yuv is a fresh array every frame: nothing to copy
                    self._cshot_evt.set()
        finally:
            if self.drive:
                self.drive.stop()

    def video_loop(self):
        """Compose the overlay picture and JPEG-encode it for the page, at most VIDEO_FPS, only while someone watches."""
        last = 0.0
        vn, vt = 0, time.monotonic()
        while self.running:
            if not self._shot_evt.wait(0.5):
                continue
            shot, self._shot = self._shot, None
            self._shot_evt.clear()
            if shot is None or not self.viewers:
                continue
            wait = last + (1.0 / T.VIDEO_FPS if T.VIDEO_FPS > 0 else 0.0) - time.monotonic()      # VIDEO_FPS 0 = no limit
            if wait > 0:
                time.sleep(wait)
            last = time.monotonic()
            try:
                gray, binary, err, near, far, left, right, armed, fps, tg, info = shot
                jpg = cv2.imencode(".jpg", compose(gray, binary, err, near, far, left, right, armed, fps, tg, info),
                                   [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            except Exception as e:                                  # a drawing error must never touch the control loop
                print("video:", type(e).__name__, e)
                continue
            with self.cond:
                self.jpeg, self.frame_id = jpg, self.frame_id + 1
                self.cond.notify_all()
            vn += 1
            if last - vt >= 1.0:
                SYS["video_fps"] = round(vn / (last - vt), 1)
                vn, vt = 0, last


    def color_loop(self):
        """Colour picture (camera original, brightened, with the fitted line path) for /stream.mjpg?view=color."""
        last = 0.0
        while self.running:
            if not self._cshot_evt.wait(0.5):
                continue
            shot, self._cshot = self._cshot, None
            self._cshot_evt.clear()
            if shot is None or not self.viewers_c:
                continue
            wait = last + 1.0 / COLOR_FPS - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            last = time.monotonic()
            try:
                jpg = cv2.imencode(".jpg", compose_color(*shot), [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            except Exception as e:
                print("colour video:", type(e).__name__, e)
                continue
            with self.cond_c:
                self.jpeg_c, self.frame_id_c = jpg, self.frame_id_c + 1
                self.cond_c.notify_all()


def compose_color(yuv, info):
    """The camera's own colours (brightened) at SCALE x, with the path the tracker follows and its target point."""
    bgr = cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_I420)
    vis = cv2.resize(cv2.convertScaleAbs(bgr, alpha=COLOR_GAIN), (T.W * SCALE, T.H * SCALE), interpolation=cv2.INTER_LINEAR)
    if info and info.get("path"):
        s_ = SCALE
        cx = T.W * SCALE // 2
        ry1 = T.roi_rect()[1]
        px = lambda v: int(cx + v * cx)
        pl = np.array([[px(x), int((ry1 - s * T.W / 2) * s_)] for x, s in info["path"]], np.int32)
        cv2.polylines(vis, [pl], False, (255, 255, 255), 3, cv2.LINE_AA)
        if info.get("target"):
            tx, ts = info["target"]
            cv2.circle(vis, (px(max(-1.0, min(1.0, tx))), int((ry1 - ts * T.W / 2) * s_)), 9, (255, 0, 255), 2, cv2.LINE_AA)
    return vis


CAR_TAGS = {10: "car1", 11: "car2", 12: "car3"}            # rear tags (make_tags.py signs7)
SIGN_TAGS = {4: "LEFT", 5: "RIGHT", 6: "STRAIGHT"}         # printed in the 7-tag set, no action in the cars' code yet


def sign_name(i, p):
    """What a tag id means with the current parameters, for the label drawn next to it (OpenCV text is ASCII only)."""
    for key, name in (("ID_STOP", "STOP"), ("ID_HALT", "HALT"), ("ID_SLOW", "SLOW"), ("ID_FAST", "FAST")):
        if i == p.get(key, -1):
            return name
    if i == p.get("ID_LEAD", -1):
        return "LEAD " + CAR_TAGS.get(i, "")
    return CAR_TAGS.get(i) or SIGN_TAGS.get(i) or ""


def put(img, text, org, color=(255, 255, 255), scale=0.5, thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def compose(gray, binary, err, near, far, left, right, armed, fps, tg=None, info=None):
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
    if SYS.get("temp") is not None:             # Pi health under the picture's first line; red when the power/heat flags are on
        bad = SYS.get("undervolt") or SYS.get("slowed") or SYS.get("capped") or SYS.get("hot")
        flag = " UNDERVOLT" if SYS.get("undervolt") else (" THROTTLED" if SYS.get("slowed") or SYS.get("capped") else (" HOT" if SYS.get("hot") else ""))
        put(vis, f"{SYS['temp']:.0f}C {SYS.get('mhz', 0)}MHz cpu {SYS.get('cpu', 0)}% video {SYS.get('video_fps', 0):.0f}fps{flag}",
            (T.W * s - 330, T.H * s - 10), (0, 0, 255) if bad else (200, 200, 200), 0.45)
    if info and err is not None:
        edge = {1: "  EDGE >>", -1: "  << EDGE"}.get(info["edge"], "")
        extra = f"  head {info['heading']:+.2f} curv {info['curv']:+.2f}" if info.get("path") else ""
        extra += "  COAST" if info.get("coast") else ""
        put(vis, f"corner {info['corner']:.2f}{edge}{extra}", (96, 92), (0, 165, 255) if info["corner"] > 0.05 else (160, 160, 160), 0.55)
    if armed:
        cv2.rectangle(vis, (0, 0), (T.W * s - 1, T.H * s - 1), (0, 0, 255), 4)
        put(vis, "ARMED", (96, 44), (0, 0, 255), 0.7, 2)
    if tg and tg["enabled"]:
        f = T.W * s / T.CAP_W               # tag corners are in main-stream (640x480) pixels
        for d in tg["tags"]:
            pts = np.array([[int(x * f), int(y * f)] for x, y in d["corners"]], np.int32)
            cv2.polylines(vis, [pts], True, (0, 200, 255), 2, cv2.LINE_AA)
            nm = sign_name(d["id"], tg["params"])
            put(vis, f"{nm or 'id' + str(d['id'])}  {d['side']:.0f}px", (int(d["cx"] * f) - 30, int(d["cy"] * f)),
                (0, 255, 0) if nm.startswith("LEAD") else (0, 200, 255), 0.55, 2 if nm else 1)
        put(vis, f"tag {tg['state']}  {tg['ms']:.0f} ms", (96, 68), (0, 200, 255), 0.6)
        pz = tg.get("pose")
        if pz:
            lead = [d for d in tg["tags"] if d["id"] == pz["id"]]
            at = (int(lead[0]["cx"] * f) - 30, int(lead[0]["cy"] * f) + 22) if lead else (96, 116)
            put(vis, f"{pz['z'] * 100:.0f} cm  yaw {pz['yaw']:+.0f}", at, (0, 255, 0), 0.6, 2)
        if tg.get("follow", {}).get("backing"):
            put(vis, "BACKING OFF", (96, 140), (0, 140, 255), 0.7, 2)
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
        elif self.path.startswith("/api/wifi"):
            if bench.wifi is None:
                return self.reply(409, {"error": "wifi module not available"})
            q = self.path.partition("?")[2]
            self.reply(200, bench.wifi.status(scan="scan=1" in q, rescan="rescan=1" in q))
        elif self.path.startswith("/stream.mjpg"):
            self.stream("view=color" in self.path)
        else:
            self.reply(404, {"error": "not found"})

    def stream(self, color=False):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        cond = bench.cond_c if color else bench.cond
        fid = (lambda: bench.frame_id_c) if color else (lambda: bench.frame_id)
        pic = (lambda: bench.jpeg_c) if color else (lambda: bench.jpeg)
        if color:
            bench.viewers_c += 1
        else:
            bench.viewers += 1
        last = fid()            # a picture is only made while someone watches; wait for a fresh one
        try:
            while bench.running:
                with cond:
                    if not cond.wait_for(lambda: fid() != last, timeout=2):
                        continue
                    jpg, last = pic(), fid()
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                 % len(jpg) + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            if color:
                bench.viewers_c -= 1
            else:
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
        elif p == "/api/drive":
            ok = bench.drive_cmd(float(body.get("left", 0)), float(body.get("right", 0)), int(body.get("ms", 300)))
            self.reply(200 if ok else 409, {"ok": ok})
        elif p == "/api/tags":
            if bench.tags is None:
                return self.reply(409, {"error": bench.tags_error or "tag module not loaded"})
            bench.tags.set_enabled(body.get("enabled"))
            self.reply(200, {"enabled": bench.tags.enabled})
        elif p == "/api/tags/params":
            if bench.tags is None:
                return self.reply(409, {"error": bench.tags_error or "tag module not loaded"})
            bench.tags.set_params(body)
            bench.autosave()
            self.reply(200, bench.tags.logic.p)
        elif p == "/api/tags/calibrate":
            if bench.tags is None:
                return self.reply(409, {"error": bench.tags_error or "tag module not loaded"})
            try:
                f = bench.tags.calibrate_focal(float(body.get("distance_m")))
            except (TypeError, ValueError) as e:
                return self.reply(409, {"error": str(e)})
            bench.autosave()
            self.reply(200, {"focal_px": f})
        elif p == "/api/tags/resume":
            if bench.tags:
                bench.tags.resume(time.monotonic())
            self.reply(200, {"ok": True})
        elif p == "/api/indicator/test":
            if bench.ind is None:
                return self.reply(409, {"error": bench.ind_error or "LED / buzzer not available"})
            bench.ind.self_test()
            self.reply(200, {"ok": True})
        elif p in ("/api/wifi/connect", "/api/wifi/confirm", "/api/wifi/prefer"):
            if bench.wifi is None:
                return self.reply(409, {"ok": False, "text": "Wi-Fi 모듈을 불러오지 못했습니다"})
            if p.endswith("connect"):
                ok, text = bench.wifi.connect(armed=bench.armed, profile=body.get("profile"), ssid=body.get("ssid"), password=body.get("password"))
            elif p.endswith("confirm"):
                ok, text = bench.wifi.confirm()
            else:
                ok, text = bench.wifi.prefer(body.get("profile", ""))
            self.reply(200 if ok else 409, {"ok": ok, "text": text})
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
.banner{font-size:22px;font-weight:700;padding:10px 12px;border-radius:10px;margin:8px 0;text-align:center;background:#e8f5e9;color:#1b5e20}
.banner.stop{background:#ffebee;color:#b71c1c}.banner.slow{background:#fff3e0;color:#e65100}.banner.back{background:#fff8e1;color:#bf360c}.banner.off{background:#eee;color:#666}
.signs{display:flex;gap:8px;flex-wrap:wrap;margin:6px 0;min-height:44px}
.sign{display:flex;align-items:center;gap:8px;padding:6px 10px;border-radius:10px;background:#e3f2fd;color:#0d47a1;font-weight:600;border:2px solid transparent}
.sign small{display:block;font-weight:400;opacity:.75}.sign b{font-size:24px}
.sign.stop{background:#ffebee;color:#b71c1c}.sign.slow{background:#fff3e0;color:#e65100}.sign.go{background:#e8f5e9;color:#1b5e20}.sign.lead{background:#e0f7fa;color:#006064;border-color:#00acc1}.sign.unk{background:#eee;color:#555}
@media (prefers-color-scheme:dark){.banner{background:#1b3a1f;color:#a5d6a7}.banner.stop{background:#4a1c1c;color:#ef9a9a}.banner.slow{background:#4a3010;color:#ffcc80}.banner.back{background:#4a3a10;color:#ffb74d}.banner.off{background:#333;color:#aaa}
.sign{background:#16304d;color:#90caf9}.sign.stop{background:#4a1c1c;color:#ef9a9a}.sign.slow{background:#4a3010;color:#ffcc80}.sign.go{background:#1b3a1f;color:#a5d6a7}.sign.lead{background:#0b3a40;color:#80deea}.sign.unk{background:#333;color:#bbb}}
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
<p id="sysline" class="dim" style="margin:8px 0 0">시스템 -</p>
<div class="row" style="margin-top:8px"><button id="ind-test">LED·부저 시험</button><span id="ind-st" class="dim">LED -</span></div>
<p class="dim" style="margin:8px 0 0">ARM 상태는 이 페이지가 열려 있고 보이는 동안만 유지됩니다. 탭을 닫거나 숨기면 1초 안에 정지합니다.
ARM 전에는 바퀴 명령이 영상의 L/R 막대로만 표시됩니다.</p></div>
<div class="card"><h2>수동 조종 (ARM 해제 상태)</h2>
<div id="pad" style="display:grid;grid-template-columns:repeat(3,64px);gap:6px;justify-content:center;margin:4px 0 10px">
<span></span><button data-k="w">▲</button><span></span>
<button data-k="a">◀</button><button data-k="x" style="background:var(--bad);border-color:var(--bad);color:#fff">■</button><button data-k="d">▶</button>
<span></span><button data-k="s">▼</button><span></span></div>
<div class="s" style="grid-template-columns:96px 1fr 56px"><span>속도</span><input type="range" id="msp" min="0.1" max="1" step="0.05" value="0.5"><span id="mspv">0.50</span></div>
<p id="mdmsg" class="dim" style="margin:6px 0 0">버튼이나 W A S D / 방향키를 누르고 있는 동안만 움직입니다(키를 놓으면 정지, 두 키 동시에 누르면 곡선). 탭이 숨겨져도 정지합니다. 바퀴를 띄운 채로 먼저 확인하세요.</p></div>
<div class="card"><h2>파라미터</h2>
<div class="row" style="margin-bottom:8px;flex-wrap:wrap;gap:4px"><b>선 종류</b>
<button id="lm0">흰 바탕·검은 선</button><button class="lc" data-h="106">빨강</button><button class="lc" data-h="129">주황</button><button class="lc" data-h="167">노랑</button><button class="lc" data-h="240">초록</button><button class="lc" data-h="286">청록</button><button class="lc" data-h="347">파랑</button><button class="lc" data-h="60">분홍</button><button id="lm2">검은 바탕·흰 선</button></div>
<p class="dim" style="margin:0 0 8px">검은 바탕의 컬러선: 색 버튼을 누르면 LINE_MODE=1과 그 색(LINE_HUE_DEG)이 들어갑니다. 영상 오른쪽 위 이진 영상에서 선만 깨끗하게 나오도록 LINE_HUE_TOL(색 허용 폭), LINE_MIN_CHROMA(색 최소 강도), LINE_MIN_Y(바닥 밝기 컷)를 조정하고, 노출·게인도 맞춥니다.</p>
<div id="params"></div>
<div class="row" style="margin-top:8px"><button id="save">지금 저장</button><span id="savemsg" class="dim">값을 바꾸면 자동으로 저장됩니다</span></div></div>
<div class="card"><h2>방향 설정 (바꾸면 ARM이 해제됩니다)</h2><div id="toggles"></div>
<p class="dim" style="margin:8px 0 0">바퀴 반전은 전진 명령에 차가 뒤로 갈 때, 카메라 반전은 영상이 거꾸로 보일 때 켭니다. 직진이 한쪽으로 휘면 위 파라미터의 BALANCE로 맞춥니다(차가 오른쪽으로 쏠리면 +, 왼쪽으로 쏠리면 -). 카메라 반전은 카메라를 다시 열어서 1~2초 걸립니다. 파라미터 카드의 저장 버튼으로 저장해야 재시작 후에도 유지됩니다.</p></div>
</section>
<section class="col">
<div class="card"><h2>AprilTag (tag36h11)</h2>
<label class="row"><input type="checkbox" id="tg-on"> 사용: id 0 = 정지 후 재출발, 1 = 정지 대기, 2 = 감속, 3 = 감속·대기 해제 (id는 아래에서 변경)</label>
<div id="tg-banner" class="banner off">태그 꺼짐</div>
<div id="tg-signs" class="signs"></div>
<p id="tg-msg" class="dim" style="margin:8px 0 0"></p>
<div id="tg-dist" style="font-size:26px;font-weight:600;margin:6px 0">거리 -</div><p id="tg-pose" class="dim" style="margin:0 0 6px"></p>
<div class="row" style="margin:6px 0"><label>실측 거리 <input type="number" id="tg-cal-d" value="30" min="5" max="300" step="1" style="width:70px"> cm</label>
<button id="tg-cal">초점거리 보정</button></div>
<div id="tg-params"></div>
<div class="row" style="margin-top:8px"><button id="tg-resume">정지·대기 해제</button></div>
<p class="dim" style="margin:8px 0 0">거리 측정: ID_LEAD에 앞차 뒤에 붙인 태그 id를 넣으면 앞차까지의 거리·좌우 위치·앞차 방향을 표시합니다. 정확하게 쓰려면 TAG_SIZE_M(인쇄한 태그의 검은 정사각형 한 변)을 자로 재서 넣고, 태그를 정면으로 알려진 거리에 두고 "초점거리 보정"을 누릅니다(카메라 렌즈 앞에서 태그 면까지). FOLLOW_ON=1이면 간격에 따라 속도가 바뀝니다. FOLLOW_BACK_ON=1이면 FOLLOW_STOP_M보다 가까워져 정지한 뒤 FOLLOW_BACK_M까지 직선으로 짧게 후진해 간격을 벌립니다(뒤는 볼 수 없으니 최대 FOLLOW_BACK_MAX_S초, 앞차 태그가 안 보이면 즉시 중단, 정지 태그가 있으면 후진하지 않음). 켜져 있어도 ARM 전에는 바퀴가 움직이지 않고, 영상에 태그 테두리와 상태만 표시됩니다. id를 -1로 두면 그 동작은 꺼집니다. 서비스를 재시작하면 꺼집니다.</p></div>
<div class="card"><h2>Wi-Fi <span id="wf-now" class="pill">-</span></h2>
<p id="wf-info" class="dim" style="margin:0 0 8px">불러오는 중…</p>
<div id="wf-pend" style="display:none;margin:8px 0;padding:10px;border-radius:10px;background:#fff3e0;color:#b34700"></div>
<div class="row"><button id="wf-scan">주변 Wi-Fi 검색</button><button id="wf-ref">목록 새로고침</button></div>
<div id="wf-list" style="margin-top:8px"></div>
<div style="margin-top:10px"><b style="font-size:13px">새 네트워크 추가</b>
<div class="row" style="margin-top:6px"><input id="wf-ssid" placeholder="SSID" style="flex:1;min-width:0"><input id="wf-pw" type="password" placeholder="비밀번호 (열린 네트워크는 비움)" autocomplete="off" style="flex:1;min-width:0"><button id="wf-go">연결</button></div></div>
<p id="wf-msg" class="dim" style="margin:8px 0 0"></p>
<p class="dim" style="margin:6px 0 0;font-size:12px">바꾸면 이 차는 새 네트워크로 옮겨 가고, <b>이 화면에서 "확인"을 누르지 않으면 60초 뒤 원래 네트워크로 자동 복귀</b>합니다(접속이 끊겨 차를 잃지 않게). ARM(주행) 중에는 바꿀 수 없습니다. 비밀번호는 이 차의 NetworkManager에만 저장되고 이 화면·로그에 남지 않습니다. 새 Wi-Fi에서는 주소가 바뀌므로 Tailscale 이름(carN)으로 접속하는 것이 안전합니다.</p></div>
<div class="card"><h2>모터 점검 (ARM 해제 상태, 바퀴를 띄운 채로)</h2>
<div class="row" id="mt"></div><p id="mtmsg" class="dim" style="margin:8px 0 0">각 버튼은 0.6 속도로 1초 구동합니다.</p></div>
</section></main>
<script>
const SL={ROI_TOP:[0,220,1],ROI_BOTTOM:[20,240,1],ROI_LEFT:[0,280,1],ROI_RIGHT:[0,280,1],KP:[0,3,.01],KI:[0,1,.01],KD:[0,1,.01],BASE_SPEED:[0,1,.01],SLOW_ON_ERROR:[0,1,.01],LOST_SPIN:[0,1,.01],BALANCE:[-.3,.3,.01],
NEAR_W:[0,1,.05],MIN_AREA:[0,2000,10],MIN_CONTRAST:[0,120,1],EXPOSURE_US:[500,20000,100],GAIN:[1,16,.1],EDGE_W:[.2,1,.05],CORNER_SLOW:[0,1,.05],LOOKAHEAD:[.2,1,.05],TOPHAT_K:[16,120,2],COAST_S:[0,1.5,.05],
VIDEO_FPS:[0,60,1],INDICATOR_ON:[0,1,1],BUZZER_ON:[0,1,1],LINE_MODE:[0,2,1],LINE_HUE_DEG:[0,360,1],LINE_HUE_TOL:[5,90,1],LINE_MIN_CHROMA:[0,100,1],LINE_MIN_Y:[0,120,1]};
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
const TS={CONFIRM:[1,8,1],ID_STOP:[-1,50,1],ID_HALT:[-1,50,1],ID_SLOW:[-1,50,1],ID_FAST:[-1,50,1],STOP_MIN_SIDE:[10,200,1],SLOW_MIN_SIDE:[10,200,1],
STOP_HOLD_S:[.5,8,.1],COOLDOWN_S:[0,15,.5],SLOW_SCALE:[.1,1,.05],MASK_PAD:[0,40,1],
ID_LEAD:[-1,50,1],FOLLOW_ON:[0,1,1],TAG_SIZE_M:[.02,.15,.001],FOCAL_PX:[300,900,1],CAM_PITCH_DEG:[0,60,1],FOLLOW_MIN_SIDE:[8,100,1],
FOLLOW_DIST_M:[.1,1.5,.01],FOLLOW_STOP_M:[0,.5,.01],FOLLOW_KP:[0,10,.1],FOLLOW_MAX:[.2,1,.05],FOLLOW_YAW_SLOW:[0,1,.05],
FOLLOW_ALPHA:[.1,1,.05],FOLLOW_LOST_S:[.1,3,.1],FOLLOW_LOST_SCALE:[0,1,.05],
FOLLOW_BACK_ON:[0,1,1],FOLLOW_BACK_M:[.1,.6,.01],FOLLOW_BACK_SPEED:[.2,.8,.05],FOLLOW_BACK_MAX_S:[.2,3,.1],FOLLOW_BACK_COOL_S:[.5,5,.1]};let tgBuilt=false;const tt={};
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
$('lm0').onclick=()=>{post('/api/params',{LINE_MODE:0});built=false};
$('lm2').onclick=()=>{post('/api/params',{LINE_MODE:2});built=false};
document.querySelectorAll('.lc').forEach(b=>b.onclick=()=>{post('/api/params',{LINE_MODE:1,LINE_HUE_DEG:parseFloat(b.dataset.h)});built=false});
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
const IND_NAME={fault:'오류 (빨강 빠른 점멸)',backing:'후진 (빨강 점멸)',stop:'정지 (빨강)',lost:'선 놓침 (자홍 점멸)',slow:'감속 (노랑)',run:'주행 (초록)',lowpower:'저전압 (청록 점멸)',preview:'대기 (파랑)'};

function wfRow(parent,text,sub,btns){
 const d=document.createElement('div');d.style.cssText='display:flex;align-items:center;gap:8px;padding:6px 0;border-bottom:1px solid rgba(128,128,128,.2)';
 const t=document.createElement('div');t.style.flex='1';const b=document.createElement('b');b.textContent=text;t.append(b);
 if(sub){const s=document.createElement('div');s.className='dim';s.style.fontSize='12px';s.textContent=sub;t.append(s)}
 d.append(t);for(const x of btns||[])d.append(x);parent.append(d)}
function wfBtn(label,fn){const b=document.createElement('button');b.textContent=label;b.onclick=fn;return b}
async function wfPost(path,body){try{const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body||{})});return await r.json()}catch(e){return{ok:false,text:'요청이 끊겼습니다 (네트워크가 바뀌는 중일 수 있음)'}}}
async function wfConnect(body){
 if(!confirm('Wi-Fi를 바꿉니다. 바꾼 뒤 이 페이지에서 "확인"을 누르지 않으면 60초 뒤 자동으로 원래 네트워크로 돌아갑니다. 계속할까요?'))return;
 const r=await wfPost('/api/wifi/connect',body);$('wf-msg').textContent=r.text||'';setTimeout(()=>wfLoad(false),3000)}
async function wfConfirm(){const r=await wfPost('/api/wifi/confirm');$('wf-msg').textContent=r.text||'';wfLoad(false)}
async function wfPrefer(name){const r=await wfPost('/api/wifi/prefer',{profile:name});$('wf-msg').textContent=r.text||'';wfLoad(false)}
async function wfLoad(scan,rescan){
 try{const r=await fetch('/api/wifi'+(scan?'?scan=1'+(rescan?'&rescan=1':''):''),{cache:'no-store'});wfDraw(await r.json())}
 catch(e){$('wf-info').textContent='Wi-Fi 정보를 읽지 못했습니다 (연결이 바뀌는 중일 수 있습니다)'}}
function wfDraw(d){
 const c=d.current||{};
 $('wf-now').textContent=c.ssid?c.ssid+' · '+c.signal+'%':'연결 없음';
 $('wf-info').textContent=c.ssid?('IP '+(c.ip||'-')+' · 속도 '+(c.rate||'-')):'어떤 Wi-Fi에도 연결돼 있지 않습니다';
 const pend=$('wf-pend');
 if(d.pending){pend.style.display='block';pend.textContent='';
  pend.append('"'+d.pending.target+'"에 연결됨. 이 화면이 보이면 ');pend.append(wfBtn('확인',wfConfirm));
  pend.append(' — '+Math.ceil(d.pending.left)+'초 안에 확인하지 않으면 "'+d.pending.previous+'"로 돌아갑니다.')}
 else pend.style.display='none';
 const L=$('wf-list');L.textContent='';
 wfRow(L,'저장된 네트워크',null,[]);
 for(const p of d.profiles||[])wfRow(L,p.name+(p.active?'  ● 연결 중':''),(p.ssid&&p.ssid!==p.name?'SSID '+p.ssid+' · ':'')+'부팅 우선순위 '+p.priority,
  [wfBtn('연결',()=>wfConnect({profile:p.name})),wfBtn('부팅 때 먼저',()=>wfPrefer(p.name))]);
 if(d.scan){wfRow(L,'주변 네트워크',null,[]);
  for(const s of d.scan)wfRow(L,s.ssid+(s.active?'  ● 연결 중':''),'신호 '+s.signal+'% · '+s.security+(s.known?' · 저장됨':''),
   [wfBtn(s.known?'연결':'선택',()=>{const k=(d.profiles||[]).find(p=>p.ssid===s.ssid);if(k)wfConnect({profile:k.name});else{$('wf-ssid').value=s.ssid;$('wf-pw').focus()}})])}
 $('wf-msg').textContent=d.message||'';
}
$('wf-scan').onclick=()=>wfLoad(true,true);$('wf-ref').onclick=()=>wfLoad(true,false);
$('wf-go').onclick=()=>{const s=$('wf-ssid').value.trim();if(s)wfConnect({ssid:s,password:$('wf-pw').value})};
wfLoad(false);setInterval(()=>wfLoad(false),5000);
$('ind-test').onclick=async()=>{const r=await post('/api/indicator/test');if(!r.ok)alert(r.j.error)};
$('tg-on').onchange=async e=>{const r=await post('/api/tags',{enabled:e.target.checked});if(!r.ok){e.target.checked=false;alert(r.j.error)}};
$('tg-resume').onclick=()=>post('/api/tags/resume');
$('tg-cal').onclick=async()=>{const d=parseFloat($('tg-cal-d').value)/100;const r=await post('/api/tags/calibrate',{distance_m:d});
 if(!r.ok)alert(r.j.error);else{tgBuilt=false;alert('FOCAL_PX = '+r.j.focal_px)}};
const CARN={10:'1호차',11:'2호차',12:'3호차'},SIGN_EXTRA={4:'좌',5:'우',6:'직진'};
function signInfo(id,p){
 if(id===p.ID_STOP)return{i:'🛑',t:'정지',d:'멈췄다가 다시 출발',c:'stop'};
 if(id===p.ID_HALT)return{i:'✋',t:'일시정지',d:'해제될 때까지 대기',c:'stop'};
 if(id===p.ID_SLOW)return{i:'🐢',t:'감속',d:'속도 ×'+p.SLOW_SCALE,c:'slow'};
 if(id===p.ID_FAST)return{i:'🏁',t:'속도 복귀',d:'감속·대기 해제',c:'go'};
 if(id===p.ID_LEAD)return{i:'🚗',t:'앞차'+(CARN[id]?' ('+CARN[id]+')':''),d:'거리 측정 대상',c:'lead'};
 if(CARN[id])return{i:'🚙',t:CARN[id]+' 뒤 태그',d:'ID_LEAD='+id+'로 지정하면 추종',c:'unk'};
 if(SIGN_EXTRA[id])return{i:'🔖',t:SIGN_EXTRA[id],d:'아직 동작 없음',c:'unk'};
 return{i:'❔',t:'미지정 id '+id,d:'동작에 연결 안 됨',c:'unk'}}
function tagsView(s){const m=$('tg-msg'),c=$('tg-on');
 if(!s.tags){c.disabled=true;c.checked=false;m.textContent='태그 모듈을 불러오지 못했습니다: '+(s.tags_error||'');return}
 c.disabled=false;c.checked=s.tags.enabled;
 if(!tgBuilt){sliders($('tg-params'),TS,s.tags.params,'/api/tags/params');tgBuilt=true}
 const d=s.tags.tags.map(x=>'id'+x.id+' '+Math.round(x.side)+'px').join(', ')||'없음';
 m.textContent=s.tags.error?'오류로 꺼짐: '+s.tags.error:'추론 '+s.tags.ms+' ms · 검출: '+d;
 const st=s.tags.state||'',bn=$('tg-banner'),bk=s.tags.follow&&s.tags.follow.backing;
 let bt='주행 가능',bc='';
 if(!s.tags.enabled){bt='태그 꺼짐';bc='off'}
 else if(bk){bt='⏪ 후진 중 — 앞차와 간격 벌리는 중';bc='back'}
 else if(st.startsWith('STOP')){bt='🛑 정지 중 '+st.slice(5);bc='stop'}
 else if(st==='HALT'){bt='✋ 대기 중 — 해제 태그 또는 버튼 필요';bc='stop'}
 else if(st==='SLOW'){bt='🐢 감속 주행';bc='slow'}
 else if(s.tags.follow&&s.tags.follow.on&&s.tags.follow.scale<1){bt='🚗 앞차 간격 조절 중 (속도 ×'+s.tags.follow.scale+')';bc='slow'}
 bn.textContent=bt;bn.className='banner '+bc;
 const sg=$('tg-signs');sg.textContent='';
 if(!s.tags.enabled||!s.tags.tags.length){const e=document.createElement('span');e.className='dim';e.textContent=s.tags.enabled?'보이는 표지 없음':'';sg.append(e)}
 else for(const x of s.tags.tags){const f=signInfo(x.id,s.tags.params),n=document.createElement('div');n.className='sign '+f.c;
  const near=x.side>=(f.c==='stop'?s.tags.params.STOP_MIN_SIDE:f.c==='lead'?s.tags.params.FOLLOW_MIN_SIDE:s.tags.params.SLOW_MIN_SIDE);
  n.innerHTML='<b>'+f.i+'</b><div>'+f.t+'<small>'+f.d+' · id'+x.id+' · '+Math.round(x.side)+'px'+(f.c==='unk'||near?'':' · 아직 멀어서 무시')+'</small></div>';sg.append(n)}
 const P=s.tags.pose,F=s.tags.follow;
 $('tg-dist').textContent=P?'거리 '+(P.z*100).toFixed(1)+' cm':'거리 -';
 $('tg-pose').textContent=P?('좌우 '+(P.x*100).toFixed(1)+' cm · 방위 '+P.bearing.toFixed(1)+'° · 앞차 방향 '+P.yaw.toFixed(1)+'° · 직선거리 '+(P.range*100).toFixed(1)+' cm · 태그 '+Math.round(P.side)+' px'
  +(F.on?' · 추종 속도배율 '+F.scale:'')):(s.tags.params.ID_LEAD<0?'ID_LEAD를 앞차 태그 id로 설정하세요':'앞차 태그(id'+s.tags.params.ID_LEAD+')가 보이지 않습니다')}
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
 const y=s.sys||{};if(y.temp!==undefined){const bad=y.undervolt||y.slowed||y.capped||y.hot;
  $('sysline').innerHTML='온도 '+y.temp.toFixed(0)+'°C · '+(y.mhz||'-')+' MHz · CPU '+(y.cpu??'-')+'% · 메모리 '+(y.mem??'-')+'% · 제어 '+s.fps+' fps · 영상 '+(y.video_fps??'-')+' fps'
   +(y.undervolt?' · <b class="warn">전압 부족 (전원 확인)</b>':y.slowed||y.capped?' · <b class="warn">성능 제한 중</b>':y.hot?' · <b class="warn">과열 제한</b>':y.undervolt_past?' · <span class="dim">부팅 후 전압 부족 이력 있음</span>':'');
  $('sysline').className=bad?'':'dim'}
 const I=s.ind;$('ind-st').textContent=!I?'':!I.ok?'LED·부저 없음: '+(I.error||''):I.testing?'시험 중: 빨강→초록→파랑→흰색 + 도레미솔':'LED: '+(IND_NAME[I.mode]||I.mode)+(I.error?' · 오류 '+I.error:'');
 tagsView(s);if(!built)build(s.params)}catch(e){$('st').textContent='연결 끊김';armed=false}},300);
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--no-motors", action="store_true", help="do not touch GPIO")
    ap.add_argument("--tags", action="store_true", help="start with AprilTag commands switched on")
    ap.add_argument("--video-fps", type=int, default=None,
                    help="most pictures per second sent to the page, 0 = no limit (overrides the saved VIDEO_FPS; also a slider on the page)")
    args = ap.parse_args()

    T.load_params()
    if args.video_fps is not None:
        T.VIDEO_FPS = max(0, args.video_fps)
    try:
        from tags import TagSystem
        bench.tags = TagSystem()
        bench.tags.set_enabled(args.tags)
    except Exception as e:          # the bench works without the tag module; the page says why
        bench.tags_error = f"{type(e).__name__}: {e}"
        print("tag module unavailable:", bench.tags_error)
    if not args.no_motors:
        try:
            bench.drive = T.Drive()
        except Exception as e:      # keep the camera view usable without GPIO
            bench.drive_error = f"{type(e).__name__}: {e}"
            print("motor driver unavailable:", bench.drive_error)
    try:
        from wifi import Wifi
        bench.wifi = Wifi()
    except Exception as e:
        print("wifi module unavailable:", type(e).__name__, e)
    try:
        from indicator import Indicator
        bench.ind = Indicator(T.INDICATOR)
        bench.ind.start()
    except Exception as e:          # no LED / buzzer fitted or no GPIO (PC): the bench works without
        bench.ind_error = f"{type(e).__name__}: {e}"
        print("LED / buzzer unavailable:", bench.ind_error)
    bench.cam = T.open_camera()
    video = threading.Thread(target=bench.video_loop, daemon=True)
    video.start()
    threading.Thread(target=bench.color_loop, daemon=True).start()
    threading.Thread(target=sys_loop, args=(bench,), daemon=True).start()
    worker =threading.Thread(target=bench.loop, daemon=True)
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
        if bench.tags:
            bench.tags.close()
        if bench.ind:
            bench.ind.close()
        if bench.drive:
            bench.drive.stop()
            bench.drive.close()
        bench.cam.stop()
        bench.cam.close()


if __name__ == "__main__":
    main()
