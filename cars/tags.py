#!/usr/bin/env python3
"""AprilTag commands for the cars: a tag beside the track tells the car to stop or to slow down.

    TagDetector  OpenCV's aruco module with the AprilTag 36h11 family (no extra library needed)
    TagLogic     tag id -> action (stop / halt / slow / fast), confirmation, hold times; pure logic, unit-tested
    TagSystem    worker thread: the control loop hands over a frame with tick() and only reads command()

Rear tag of the car ahead (follow mode): the cars carry a tag on their back (make_tags.py prints them). The car behind
sees it with its front camera and gets the tag's pose: gap ahead, sideways offset, and the lead's heading relative to
its own ("yaw", + = the lead points more to the right than we do). FollowLogic turns the gap into a speed scale (keep
FOLLOW_DIST_M, stop under FOLLOW_STOP_M); the pose is also shown on the bench for debugging. Off while ID_LEAD = -1.
With FOLLOW_BACK_ON the car, once stopped under FOLLOW_STOP_M, reverses straight until the gap reaches FOLLOW_BACK_M
(at most FOLLOW_BACK_MAX_S, never while the lead tag is out of sight, never while a stop tag holds the car).

Actions (ids are parameters, -1 switches an action off):
    ID_STOP  stop for STOP_HOLD_S, then drive on (re-arms once the tag has left the picture)
    ID_HALT  stop and stay stopped until an ID_FAST tag is seen or resume() is called (bench button)
    ID_SLOW  drive at SLOW_SCALE x speed from now on
    ID_FAST  back to full speed (and lets a halted car go on)
A tag only counts once its side is long enough in the 640x480 picture (= the car is close enough):
STOP_MIN_SIDE for stop / halt, SLOW_MIN_SIDE for slow / fast.
"""
import json
import os
import threading
import time
from collections import namedtuple
from pathlib import Path

import cv2
import numpy as np

FAMILY = "DICT_APRILTAG_36h11"
PARAMS_FILE = Path(__file__).with_name("tag_params.json")

# corners: ((x, y) x4) in main-stream pixels, in the detector's order; side = mean edge length in pixels
Tag = namedtuple("Tag", "id cx cy side corners")
# level-frame pose of a tag seen by the camera: x = metres to the right, z = metres ahead (both measured level, the
# camera's downward tilt removed), range = straight-line distance, bearing = degrees to the right of the optical axis,
# yaw = degrees the tag's car points to the right of our heading (-> 0 when we follow it straight)
Pose = namedtuple("Pose", "id x z range bearing yaw side")

DEFAULTS = dict(
    CONFIRM=2,              # detections in a row before acting
    ID_STOP=0, ID_HALT=1, ID_SLOW=2, ID_FAST=3,
    STOP_MIN_SIDE=40.0,     # px: stop / halt only when the tag is this big (close)
    SLOW_MIN_SIDE=24.0,     # px: slow / fast only when the tag is this big
    STOP_HOLD_S=2.0,
    COOLDOWN_S=4.0,         # after a stop, ignore stop tags this long
    SLOW_SCALE=0.5,
    MASK_PAD=8,             # px (main stream) added around a tag when it is blanked out of the line picture
    MASK_HOLD_S=0.3,        # keep blanking this long after the last sighting (detections come at ~10 Hz)
    # --- follow the car ahead by the tag on its back ---
    ID_LEAD=-1,             # id of the tag on the back of the car ahead (-1 = no following)
    FOLLOW_ON=0,            # 1 = the gap changes our speed (the pose is measured and shown either way while ID_LEAD >= 0)
    TAG_SIZE_M=0.06,        # side of the printed tag's outer black square, metres (make_tags.py --size-mm)
    FOCAL_PX=530.0,         # camera focal length in 640x480 pixels; OV5647 (62 deg wide) ~530, calibrate for better numbers
    CAM_PITCH_DEG=0.0,      # camera tilted down by this angle (the pose is converted to the level frame)
    FOLLOW_MIN_SIDE=16.0,   # px: ignore a lead tag smaller than this (too far / too noisy)
    FOLLOW_DIST_M=0.30,     # gap to keep (metres ahead)
    FOLLOW_STOP_M=0.12,     # closer than this: stop
    FOLLOW_KP=3.0,          # speed scale = 1 + KP * (gap - FOLLOW_DIST_M), limited to 0..FOLLOW_MAX
    FOLLOW_MAX=1.0,         # never faster than the car's own BASE_SPEED (1.0)
    FOLLOW_YAW_SLOW=0.0,    # 0..1: slow down by this much when the lead points 45 deg away from us (it is cornering)
    FOLLOW_ALPHA=0.5,       # smoothing of the gap (1 = none)
    FOLLOW_LOST_S=0.5,      # lead tag missing this long: hold the last speed scale, then use FOLLOW_LOST_SCALE
    FOLLOW_LOST_SCALE=0.8,
    # --- back off when the lead is too close (needs FOLLOW_ON; the car has no rear sensor, so it is short and slow) ---
    FOLLOW_BACK_ON=0,       # 1 = after stopping under FOLLOW_STOP_M, reverse in a straight line until the gap reaches FOLLOW_BACK_M
    FOLLOW_BACK_M=0.20,     # reverse until the gap is this big (keep it above FOLLOW_STOP_M so it does not shuffle back and forth)
    FOLLOW_BACK_SPEED=0.35, # reverse wheel speed 0..1
    FOLLOW_BACK_MAX_S=1.0,  # reverse at most this long in one go
    FOLLOW_BACK_COOL_S=1.5, # after a reverse ends (any reason) do not start another for this long
)


class TagDetector:
    def __init__(self, family=FAMILY):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        self._det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, family)), params)

    def detect(self, gray):
        corners, ids, _ = self._det.detectMarkers(gray)
        out = []
        if ids is None:
            return out
        for c, i in zip(corners, ids.ravel()):
            q = c.reshape(4, 2).astype(float)
            side = float(np.mean([np.linalg.norm(q[k] - q[(k + 1) % 4]) for k in range(4)]))
            out.append(Tag(int(i), float(q[:, 0].mean()), float(q[:, 1].mean()), side,
                           tuple((float(x), float(y)) for x, y in q)))
        return out


def lead_pose(tag, p):
    """Pose of one tag from its four corners (solvePnP, IPPE_SQUARE). Uses TAG_SIZE_M, FOCAL_PX, CAM_PITCH_DEG of p.
    The camera frame is x right, y down, z ahead; the result is in the level frame (see Pose)."""
    h = p["TAG_SIZE_M"] / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)       # TL, TR, BR, BL of the marker
    f = p["FOCAL_PX"]
    K = np.array([[f, 0, 320.0], [0, f, 240.0], [0, 0, 1]])
    img = np.array(tag.corners, np.float64).reshape(4, 1, 2)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    t = tvec.ravel()
    n = cv2.Rodrigues(rvec)[0][:, 2]                    # the tag's normal; make it point from the tag towards us
    if n @ (-t) < 0:
        n = -n
    th = np.radians(p["CAM_PITCH_DEG"])
    c, s = np.cos(th), np.sin(th)

    def level(v):                                       # camera frame -> level frame (undo the downward tilt)
        return np.array([v[0], v[1] * c + v[2] * s, -v[1] * s + v[2] * c])
    tl, nl = level(t), level(n)
    return Pose(tag.id, float(tl[0]), float(tl[2]), float(np.linalg.norm(t)),
                float(np.degrees(np.arctan2(tl[0], tl[2]))), float(np.degrees(np.arctan2(-nl[0], -nl[2]))), tag.side)


class FollowLogic:
    """Keep a gap to the car ahead from the pose of its rear tag. Pure logic, unit-tested; p is TagLogic's parameter dict."""

    def __init__(self, p):
        self.p = p
        self.lock = threading.Lock()
        self.pose = None            # latest Pose of the lead tag (None = not in view now)
        self.z = None               # smoothed gap
        self.t = 0.0                # when the lead was last seen
        self.scale = 1.0            # speed scale last computed while the lead was in view
        self.backing = False        # reversing away from a lead that is too close
        self.back_t0 = 0.0
        self.back_cool = 0.0        # no new reverse before this time

    def reset(self):
        with self.lock:
            self.pose, self.z, self.t, self.scale = None, None, 0.0, 1.0
            self.backing, self.back_cool = False, 0.0

    def _end_back(self, now):
        if self.backing:
            self.backing = False
            self.back_cool = now + self.p["FOLLOW_BACK_COOL_S"]

    def back_speed(self):
        """Wheel speed to reverse at (negative), or 0.0. Only non-zero while command() says stop and the reverse is running."""
        return -float(np.clip(self.p["FOLLOW_BACK_SPEED"], 0.0, 1.0)) if self.backing else 0.0

    def update(self, pose, now):
        with self.lock:
            self.pose = pose
            if pose is None:
                return
            a = self.p["FOLLOW_ALPHA"]
            self.z = pose.z if self.z is None or now - self.t > self.p["FOLLOW_LOST_S"] else a * pose.z + (1 - a) * self.z
            self.t = now

    def active(self):
        return bool(self.p["FOLLOW_ON"]) and self.p["ID_LEAD"] >= 0

    def command(self, now):
        """(stop, speed scale)"""
        p = self.p
        if not self.active():
            self._end_back(now)
            return False, 1.0
        with self.lock:
            if self.z is None:                              # never saw a lead: drive on as usual
                return False, 1.0
            if now - self.t > p["FOLLOW_LOST_S"]:
                self._end_back(now)                         # cannot measure the gap any more: never reverse blind
                return False, p["FOLLOW_LOST_SCALE"]
            if self.backing:                                # reversing: go on until far enough, or out of time
                if self.z >= p["FOLLOW_BACK_M"] or now - self.back_t0 >= p["FOLLOW_BACK_MAX_S"] or not p["FOLLOW_BACK_ON"]:
                    self._end_back(now)
                else:
                    self.scale = 0.0
                    return True, 0.0
            if self.z < p["FOLLOW_STOP_M"]:
                if p["FOLLOW_BACK_ON"] and now >= self.back_cool:
                    self.backing, self.back_t0 = True, now
                self.scale = 0.0
                return True, 0.0
            sc = 1.0 + p["FOLLOW_KP"] * (self.z - p["FOLLOW_DIST_M"])
            if self.pose is not None and p["FOLLOW_YAW_SLOW"] > 0:
                sc *= 1.0 - p["FOLLOW_YAW_SLOW"] * min(abs(self.pose.yaw) / 45.0, 1.0)
            self.scale = float(np.clip(sc, 0.0, p["FOLLOW_MAX"]))
            return False, self.scale


class TagLogic:
    def __init__(self, params=None):
        self.p = dict(DEFAULTS)
        if params:
            self.set_params(params)
        self.lock = threading.Lock()
        self.hits = {}                  # id -> detections in a row that satisfied the size rule
        self.armed = {}                 # id -> False after it fired, True again once it has left the picture
        self.stop_until = 0.0
        self.cool_until = 0.0
        self.halted = False
        self.slow = False
        self.last = None                # (id, action) of the latest action taken, for display

    def set_params(self, d):
        for k, v in d.items():
            if k in DEFAULTS:
                self.p[k] = type(DEFAULTS[k])(v)

    def action(self, tid):
        for name in ("STOP", "HALT", "SLOW", "FAST"):
            if self.p["ID_" + name] == tid:
                return name.lower()
        return None

    def on_detections(self, tags, now):
        p = self.p
        with self.lock:
            present = {t.id for t in tags}
            for tid in list(self.hits):
                if tid not in present:
                    self.hits[tid] = 0
                    self.armed[tid] = True
            for t in tags:
                act = self.action(t.id)
                if act is None:
                    continue
                near = t.side >= (p["STOP_MIN_SIDE"] if act in ("stop", "halt") else p["SLOW_MIN_SIDE"])
                ready = True
                if act == "stop":
                    ready = self.armed.get(t.id, True) and now >= self.cool_until and not self.halted
                elif act == "halt":
                    ready = self.armed.get(t.id, True) and not self.halted
                if not (near and ready):
                    self.hits[t.id] = 0
                    continue
                self.hits[t.id] = self.hits.get(t.id, 0) + 1
                if self.hits[t.id] < p["CONFIRM"]:
                    continue
                self.hits[t.id] = 0
                if act == "stop":
                    self.stop_until = now + p["STOP_HOLD_S"]
                    self.cool_until = self.stop_until + p["COOLDOWN_S"]
                    self.armed[t.id] = False
                elif act == "halt":
                    self.halted = True
                    self.armed[t.id] = False
                elif act == "slow":
                    self.slow = True
                elif act == "fast":
                    self.slow, self.halted = False, False
                self.last = (t.id, act)

    def resume(self, now):
        """Let a halted / stopped car go (bench button)."""
        with self.lock:
            self.halted, self.stop_until = False, 0.0
            self.cool_until = max(self.cool_until, now + self.p["COOLDOWN_S"])

    def command(self, now):
        """(stop, speed scale)"""
        with self.lock:
            return self.halted or now < self.stop_until, (self.p["SLOW_SCALE"] if self.slow else 1.0)

    def state(self, now):
        with self.lock:
            if self.halted:
                return "HALT"
            if now < self.stop_until:
                return f"STOP {self.stop_until - now:.1f}s"
            if self.slow:
                return "SLOW"
            return "cooldown" if now < self.cool_until else "idle"


class TagSystem:
    def __init__(self, detector=None):
        self.detector = detector or TagDetector()
        self.logic = TagLogic()
        self.follow = FollowLogic(self.logic.p)
        self._tag_stop = False
        self.pose = None
        self.load_params()
        self.enabled = False
        self.error = None
        self.tags = []
        self.ms = 0.0
        self.result_t = 0.0
        self.running = True
        self._slot = None
        self._busy = False
        self._wake = threading.Event()
        self._thread = threading.Thread(target=self._work, daemon=True)
        self._thread.start()

    # --- control loop side ---------------------------------------------------
    def set_enabled(self, on):
        self.enabled = bool(on)
        if on:
            self.error = None
        else:
            self.tags = []
            self.logic.slow = self.logic.halted = False
            self.logic.stop_until = 0.0
            self.pose = None
            self.follow.reset()

    def tick(self, grab):
        """Hand the worker a fresh frame if it is idle. grab() returns the main-stream YUV420 array."""
        if self.enabled and not self._busy:
            self._slot = grab()
            self._busy = True
            self._wake.set()

    def command(self, now):
        if not self.enabled:
            return False, 1.0
        stop, scale = self.logic.command(now)
        f_stop, f_scale = self.follow.command(now)
        self._tag_stop = stop
        return stop or f_stop, scale * f_scale

    def back(self, now):
        """Wheel speed for reversing (negative) or 0.0. Call after command(); a stop tag always wins over reversing."""
        if not self.enabled or self._tag_stop:
            return 0.0
        return self.follow.back_speed()

    def masks(self, now, scale=0.5):
        """Boxes around the tags seen lately in picture (lores) pixels, for find_line(masks=...). scale = lores / main."""
        if not self.enabled or now - self.result_t > self.logic.p["MASK_HOLD_S"]:
            return []
        pad = self.logic.p["MASK_PAD"]
        out = []
        for t in self.tags:
            xs, ys = [c[0] for c in t.corners], [c[1] for c in t.corners]
            out.append(((min(xs) - pad) * scale, (min(ys) - pad) * scale, (max(xs) + pad) * scale, (max(ys) + pad) * scale))
        return out

    def resume(self, now):
        self.logic.resume(now)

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
                gray = yuv[:yuv.shape[0] * 2 // 3]          # Y plane of planar YUV420
                tags = self.detector.detect(gray)
                self.ms = (time.perf_counter() - t0) * 1000
                now = time.monotonic()
                if self.enabled:
                    self.logic.on_detections(tags, now)
                    self.tags, self.result_t = tags, now
                    self._lead(tags, now)
            except Exception as e:                  # keep line following alive, just switch tags off
                self.error = f"{type(e).__name__}: {e}"
                self.enabled = False
            finally:
                self._busy = False

    def calibrate_focal(self, distance_m):
        """Set FOCAL_PX from the lead tag in view, held straight behind at a measured distance (metres, camera to tag).
        pinhole: side_px = f * TAG_SIZE_M / distance. Returns the new focal length; the caller saves the params."""
        pose = self.pose
        if pose is None:
            raise ValueError("no lead tag in view (ID_LEAD set? tag big enough?)")
        f = pose.side * float(distance_m) / self.logic.p["TAG_SIZE_M"]
        self.logic.p["FOCAL_PX"] = round(f, 1)
        return self.logic.p["FOCAL_PX"]

    def _lead(self, tags, now):
        p = self.logic.p
        pose = None
        if p["ID_LEAD"] >= 0:
            cand = [t for t in tags if t.id == p["ID_LEAD"] and t.side >= p["FOLLOW_MIN_SIDE"]]
            if cand:
                pose = lead_pose(max(cand, key=lambda t: t.side), p)
        self.pose = pose
        self.follow.update(pose, now)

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
                    tags=[dict(id=t.id, side=round(t.side, 1), cx=round(t.cx), cy=round(t.cy),
                              corners=[[round(x), round(y)] for x, y in t.corners]) for t in self.tags] if fresh else [],
                    pose=(self.pose._asdict() if self.pose and fresh else None),
                    follow=dict(on=self.follow.active(), scale=round(self.follow.scale, 2), backing=self.follow.backing,
                                gap=None if self.follow.z is None else round(self.follow.z, 3)),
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
