"""The running program: picture source -> tag detection -> tag poses -> world scene, in one background thread."""
import json
import math
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import camera
import vision

DEFAULTS = dict(
    webcam=0,            # number of the USB webcam
    size=[1280, 720],    # asked from the webcam (the camera decides what it really gives)
    fps=30,
    fov_deg=64.0,        # horizontal field of view of the webcam; most webcams are 60-80
    tag_cm=6.0,          # side of the black square of the printed tags
    ref_id=0,            # tag lying flat on the table = the floor of the 3D scene; null = no reference, the camera is the origin
    gain=1.0,            # brightening of the picture shown on the page (not of the detection)
    hflip=False,
    vflip=False,
)


class Engine:
    def __init__(self, demo=False, webcam=None, overrides=None, settings_path=None):
        self.demo = demo
        self.settings_path = Path(settings_path) if settings_path else None
        p = dict(DEFAULTS)
        if self.settings_path is not None and self.settings_path.exists():
            try:
                p.update(json.loads(self.settings_path.read_text(encoding="utf-8")))
            except ValueError:
                print("ignoring unreadable", self.settings_path.name)
        if webcam is not None:
            p["webcam"] = int(webcam)
        p.update({k: v for k, v in (overrides or {}).items() if v is not None})
        self.p = p
        self.detector = vision.Detector()
        self.tracker = vision.Tracker()
        self.world = vision.World()
        self.patterns = {}
        self.lock = threading.Lock()
        self.cond = threading.Condition()
        self.jpeg, self.frame_id, self.viewers = b"", 0, 0
        self.src, self.reopen = None, False
        self.running = True
        self.error = None
        self.fps, self.detect_ms = 0.0, 0.0
        self.size = tuple(p["size"])
        self.dets = []
        self.seen_ids = []

    # ---- settings ---------------------------------------------------------------------------------
    def set_params(self, d):
        p = self.p
        for k, v in d.items():
            if k not in DEFAULTS:
                continue
            if k == "ref_id":
                v = None if v is None or int(v) < 0 else int(v)
            elif k == "size":
                v = [int(v[0]), int(v[1])]
            elif k in ("webcam", "fps"):
                v = int(v)
            elif k in ("hflip", "vflip"):
                v = bool(v)
            else:
                v = float(v)
            if k == "fov_deg":
                v = min(140.0, max(20.0, v))
            if k == "tag_cm":
                v = min(100.0, max(0.5, v))
            if k in ("webcam", "size", "fps") and p[k] != v:
                self.reopen = True
            p[k] = v
        if self.settings_path is not None and not self.demo:
            try:
                tmp = self.settings_path.with_suffix(".tmp")
                tmp.write_text(json.dumps(p, indent=2), encoding="utf-8")
                tmp.replace(self.settings_path)
            except OSError:
                pass

    # ---- thread -----------------------------------------------------------------------------------
    def _open(self):
        if self.src is not None:
            self.src.close()
            self.src = None
        size = tuple(self.p["size"])
        if self.demo:
            self.src = camera.DemoSource(size, self.p["fov_deg"], self.p["tag_cm"])
        else:
            self.src = camera.WebcamSource(self.p["webcam"], size, self.p["fps"])
        self.size = self.src.size

    def loop(self):
        n, t_fps = 0, time.monotonic()
        while self.running:
            try:
                if self.src is None or self.reopen:
                    self.reopen = False
                    self._open()
                frame = self.src.read()
                vf, hf = self.p["vflip"], self.p["hflip"]
                if vf or hf:
                    frame = cv2.flip(frame, -1 if (vf and hf) else (0 if vf else 1))
                h, w = frame.shape[:2]
                self.size = (w, h)
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                t0 = time.perf_counter()
                dets = self.detector.detect(gray)
                K = vision.intrinsics(w, h, self.p["fov_deg"])
                now = time.monotonic()
                with self.lock:
                    for tid, c in dets:
                        self.tracker.update(tid, vision.tag_poses(c, K, self.p["tag_cm"]), now)
                        if tid not in self.patterns:
                            self.patterns[tid] = vision.tag_pattern(tid)
                    self.dets = dets
                self.detect_ms = (time.perf_counter() - t0) * 1000
                self.error = None
                n += 1
                if now - t_fps >= 1.0:
                    self.fps, n, t_fps = n / (now - t_fps), 0, now
                if self.viewers:
                    self._stream_picture(frame, dets, K, now)
            except Exception as e:
                self.error = f"{type(e).__name__}: {e}"
                if self.src is not None:
                    try:
                        self.src.close()
                    except Exception:
                        pass
                    self.src = None
                time.sleep(1.5)                 # webcam busy / unplugged: say why on the page and try again

    def _stream_picture(self, frame, dets, K, now):
        img = cv2.convertScaleAbs(frame, alpha=float(self.p["gain"])) if self.p["gain"] != 1.0 else frame.copy()
        with self.lock:
            tracks = self.tracker.current(now)
        for tid, c in dets:
            pts = np.asarray(c, np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [pts], True, (0, 255, 0), 2, cv2.LINE_AA)
            tr = tracks.get(tid)
            if tr is not None:
                cv2.drawFrameAxes(img, K, None, cv2.Rodrigues(tr["R"])[0], tr["t"].reshape(3, 1), float(self.p["tag_cm"]) * 0.7, 2)
            org = (int(pts[:, 0, 0].min()), int(pts[:, 0, 1].min()) - 8)
            label = vision.CAR_NAMES.get(tid, f"id {tid}")
            cv2.putText(img, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
        if img.shape[1] > 960:
            s = 960 / img.shape[1]
            img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 78])[1].tobytes()
        with self.cond:
            self.jpeg, self.frame_id = jpg, self.frame_id + 1
            self.cond.notify_all()

    # ---- what the page gets -----------------------------------------------------------------------
    def state(self):
        now = time.monotonic()
        w, h = self.size
        f = (w / 2) / math.tan(math.radians(self.p["fov_deg"]) / 2)
        with self.lock:
            tracks = self.tracker.current(now)
            Rc, tc, mode, ref_age = self.world.frame(tracks, self.p["ref_id"], now)
            tags = vision.World.scene(tracks, Rc, tc, now, self.patterns)
            seen = sorted(tid for tid, _ in self.dets)
        return dict(
            source=self.src.label if self.src is not None else ("demo" if self.demo else f"webcam {self.p['webcam']}"),
            format=getattr(self.src, "fmt", None), fps=round(self.fps, 1), detect_ms=round(self.detect_ms, 1), error=self.error,
            size=[w, h], hfov_deg=round(self.p["fov_deg"], 1), vfov_deg=round(math.degrees(2 * math.atan(h / 2 / f)), 1),
            tag_cm=self.p["tag_cm"], params=dict(self.p),
            world=dict(mode=mode, ref_id=self.p["ref_id"], ref_age=round(ref_age, 1)),
            camera=dict(R=[round(float(v), 4) for v in Rc.ravel()], t=[round(float(v), 2) for v in tc]),
            tags=tags, seen=seen,
        )
