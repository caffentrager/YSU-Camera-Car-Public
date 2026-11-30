#!/usr/bin/env python3
"""Traffic sign detection for the tracer: YOLO11n (ONNX, cv2.dnn) in a worker thread + a small state machine.

The model is cvtechniques/TrafficSignDetection (13 US sign classes). Only two kinds matter here:
    stop          -> the car halts for STOP_HOLD_S, then drives on
    speedLimit*   -> "slow": BASE_SPEED is scaled by SLOW_SCALE while the sign is in view

The control loop calls tick() every iteration (cheap; it only hands a frame over when the worker is
idle) and command() to get (stop, speed_scale). Detection never blocks the control loop, and if it
stops delivering results the hold timers simply run out and the car carries on line following.
"""
import json
import os
import threading
import time
from collections import namedtuple
from pathlib import Path

import cv2
import numpy as np

MODEL = Path(__file__).with_name("models") / "tsd_256x320.onnx"
INPUT_W, INPUT_H = 320, 256             # the ONNX file is exported with a fixed 256x320 input
CLASS_NAMES = ("doNotEnter", "pedestrianCrossing", "speedLimit15", "speedLimit25", "speedLimit30",
               "speedLimit35", "speedLimit40", "speedLimit45", "speedLimit50", "speedLimit55",
               "speedLimit65", "stop", "yield")
DNN_THREADS = 2                         # leave two cores for the control loop and the web server
NMS_IOU = 0.45
PARAMS_FILE = Path(__file__).with_name("sign_params.json")

# box heights are in pixels of the 640x480 frame handed to the detector
DEFAULTS = dict(
    CONF=0.5,               # detector score threshold
    STOP_MIN_H=40,          # stop sign must be at least this tall (= close enough) to count
    SLOW_MIN_H=25,
    CONFIRM=3,              # consecutive detector results that must contain the sign
    STOP_HOLD_S=2.0,        # how long the car stands still
    STOP_COOLDOWN_S=4.0,    # no new stop for this long after one
    SLOW_SCALE=0.5,
    SLOW_HOLD_S=1.0,        # keep slowing this long after the last confirmed sighting
    # junction direction: which direction a sign means. 0 = ignore, 1 = left, 2 = straight, 3 = right
    DIR_YIELD=1,
    DIR_PEDESTRIAN=2,
    DIR_NOENTRY=3,
    DIR_MIN_H=25,           # a direction sign must be at least this tall to count
    DIR_HOLD_S=10.0,        # a confirmed direction is remembered this long, waiting for the junction
)
# detector class -> parameter that says what it means for a junction
DIR_CLASSES = {"yield": "DIR_YIELD", "pedestrianCrossing": "DIR_PEDESTRIAN", "doNotEnter": "DIR_NOENTRY"}

Detection = namedtuple("Detection", "name conf x y w h")    # x, y = top-left, source-frame pixels


def sign_kind(name):
    if name == "stop":
        return "stop"
    if name.startswith("speedLimit"):
        return "slow"
    return None


class OnnxDetector:
    """YOLO11 detect head exported to ONNX at a fixed size: output (1, 4 + nc, N), boxes as cx cy w h."""

    def __init__(self, path=MODEL, class_names=CLASS_NAMES):
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.names = class_names

    def detect(self, bgr, conf):
        h, w = bgr.shape[:2]
        scale = min(INPUT_W / w, INPUT_H / h)
        nw, nh = round(w * scale), round(h * scale)
        px, py = (INPUT_W - nw) // 2, (INPUT_H - nh) // 2
        img = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        img = cv2.copyMakeBorder(img, py, INPUT_H - nh - py, px, INPUT_W - nw - px,
                                 cv2.BORDER_CONSTANT, value=(114, 114, 114))
        self.net.setInput(cv2.dnn.blobFromImage(img, 1 / 255.0, (INPUT_W, INPUT_H), swapRB=True))
        out = self.net.forward()[0].T                       # (N, 4 + nc)
        scores = out[:, 4:]
        cls = scores.argmax(1)
        best = scores[np.arange(len(cls)), cls]
        keep = best >= conf
        if not keep.any():
            return []
        out, cls, best = out[keep], cls[keep], best[keep]
        boxes = np.empty((len(out), 4), np.float32)
        boxes[:, 0] = (out[:, 0] - out[:, 2] / 2 - px) / scale
        boxes[:, 1] = (out[:, 1] - out[:, 3] / 2 - py) / scale
        boxes[:, 2] = out[:, 2] / scale
        boxes[:, 3] = out[:, 3] / scale
        idx = cv2.dnn.NMSBoxes(boxes.tolist(), best.tolist(), conf, NMS_IOU)
        dets = []
        for i in np.array(idx).reshape(-1):
            x, y, bw, bh = boxes[i]
            x0, y0 = max(0.0, float(x)), max(0.0, float(y))
            dets.append(Detection(self.names[cls[i]], float(best[i]), x0, y0,
                                  min(float(x + bw), w) - x0, min(float(y + bh), h) - y0))
        return dets


class SignLogic:
    """Turns a stream of detector results into (stop, speed_scale). No camera, no threads of its own."""

    def __init__(self, params=None):
        self.p = dict(DEFAULTS)
        if params:
            self.set_params(params)
        self.lock = threading.Lock()
        self.hits = {"stop": 0, "slow": 0}
        self.stop_ready = True              # re-armed once the sign has left the view
        self.stop_until = 0.0
        self.cool_until = 0.0
        self.slow_until = 0.0
        self.dir_hits = 0                   # direction signs: consecutive sightings of the same meaning
        self.dir_last = 0
        self.dir_pending = None             # -1 left / 0 straight / +1 right, waiting for a junction
        self.dir_until = 0.0

    def set_params(self, d):
        for k, default in DEFAULTS.items():
            if k in d:
                self.p[k] = type(default)(d[k])

    def on_detections(self, dets, now):
        with self.lock:
            p = self.p
            seen = {"stop": False, "slow": False}
            for d in dets:
                kind = sign_kind(d.name)
                if kind and d.h >= (p["STOP_MIN_H"] if kind == "stop" else p["SLOW_MIN_H"]):
                    seen[kind] = True
            for kind in self.hits:
                self.hits[kind] = self.hits[kind] + 1 if seen[kind] else 0

            if not seen["stop"] and now >= self.cool_until:
                self.stop_ready = True
            if self.stop_ready and self.hits["stop"] >= p["CONFIRM"]:
                self.stop_ready = False
                self.stop_until = now + p["STOP_HOLD_S"]
                self.cool_until = self.stop_until + p["STOP_COOLDOWN_S"]
            if self.hits["slow"] >= p["CONFIRM"]:
                self.slow_until = now + p["SLOW_HOLD_S"]

            best_val, best_conf = 0, 0.0        # the most confident direction sign in view
            for d in dets:
                key = DIR_CLASSES.get(d.name)
                if key and p[key] and d.h >= p["DIR_MIN_H"] and d.conf > best_conf:
                    best_val, best_conf = p[key], d.conf
            self.dir_hits = (self.dir_hits + 1 if best_val == self.dir_last else 1) if best_val else 0
            self.dir_last = best_val
            if self.dir_hits >= p["CONFIRM"]:
                self.dir_pending = best_val - 2
                self.dir_until = now + p["DIR_HOLD_S"]

    def direction(self, now):
        """-1 / 0 / +1 (left / straight / right) the last confirmed sign asked for, or None."""
        with self.lock:
            return self.dir_pending if now < self.dir_until else None

    def consume_direction(self):
        with self.lock:
            self.dir_pending, self.dir_until = None, 0.0

    def command(self, now):
        with self.lock:
            return now < self.stop_until, (self.p["SLOW_SCALE"] if now < self.slow_until else 1.0)

    def state(self, now):
        with self.lock:
            if now < self.stop_until:
                return f"STOP {self.stop_until - now:.1f}s"
            if now < self.slow_until:
                return "SLOW"
            return "cooldown" if now < self.cool_until else "idle"


class SignSystem:
    def __init__(self, model=MODEL):
        self.detector = OnnxDetector(model)         # raises if the model file is missing or broken
        self.logic = SignLogic()
        self.load_params()
        self.enabled = False
        self.error = None
        self.dets = []
        self.ms = 0.0
        self.result_t = 0.0
        self.running = True
        self._slot = None
        self._busy = False
        self._wake = threading.Event()
        cv2.setNumThreads(DNN_THREADS)              # process-wide; the control loop's cv2 calls are tiny
        self._thread = threading.Thread(target=self._work, daemon=True)
        self._thread.start()

    # --- control loop side ---------------------------------------------------
    def set_enabled(self, on):
        self.enabled = bool(on)
        if on:
            self.error = None
        else:
            self.dets = []

    def tick(self, grab):
        """Hand the worker a fresh frame if it is idle. grab() returns the main-stream YUV420 array."""
        if self.enabled and not self._busy:
            self._slot = grab()
            self._busy = True
            self._wake.set()

    def command(self, now):
        return self.logic.command(now) if self.enabled else (False, 1.0)

    def direction(self, now):
        return self.logic.direction(now) if self.enabled else None

    def consume_direction(self):
        self.logic.consume_direction()

    # --- worker ---------------------------------------------------------------
    def _work(self):
        while self.running:
            self._wake.wait(0.5)
            yuv, self._slot = self._slot, None
            if yuv is None:
                continue
            self._wake.clear()
            try:
                t0 = time.perf_counter()
                bgr = cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_I420)
                dets = self.detector.detect(bgr, self.logic.p["CONF"])
                self.ms = (time.perf_counter() - t0) * 1000
                now = time.monotonic()
                if self.enabled:
                    self.logic.on_detections(dets, now)
                    self.dets, self.result_t = dets, now
            except Exception as e:                  # keep line following alive, just switch signs off
                self.error = f"{type(e).__name__}: {e}"
                self.enabled = False
            finally:
                self._busy = False

    def close(self):
        self.running = False
        self._wake.set()
        self._thread.join(timeout=2)

    # --- reporting / params -----------------------------------------------------
    def status(self):
        now = time.monotonic()
        fresh = self.enabled and now - self.result_t < 1.0
        return dict(enabled=self.enabled, error=self.error, ms=round(self.ms, 1),
                    state=self.logic.state(now) if self.enabled else "off",
                    dir=self.logic.direction(now) if self.enabled else None,
                    dets=[d._asdict() for d in self.dets] if fresh else [],
                    params=self.logic.p)

    def set_params(self, d):
        self.logic.set_params(d)

    def save_params(self):
        tmp = PARAMS_FILE.with_suffix(".tmp")                   # all-or-nothing: a power cut must not leave an empty file
        with open(tmp, "w") as f:
            f.write(json.dumps(self.logic.p, indent=2))
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, PARAMS_FILE)

    def load_params(self):
        if PARAMS_FILE.exists():
            try:
                self.logic.set_params(json.loads(PARAMS_FILE.read_text()))
            except ValueError:                                  # unreadable file: keep the defaults
                print(f"ignoring unreadable {PARAMS_FILE.name}, using defaults")
