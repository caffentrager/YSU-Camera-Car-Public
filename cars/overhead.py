#!/usr/bin/env python3
"""Overhead (ceiling / bird's-eye) camera node: finds the AprilTags on the roofs of the cars and says where each car is on the floor.

    Locator   pure geometry, unit-tested: pixel -> floor position / heading, camera pose from floor reference tags, bird's-eye picture
    Overhead  the node: camera, tag detection thread, tracking (smoothing, speed, trail), web API + pictures

Run on the Pi that hangs above the track (no motors are touched):

    python3 overhead.py --port 8090

    GET /api/state        tags with floor position (cm) and heading, camera pose, system info
    GET /stream.mjpg      the camera picture with the tags marked (only made while someone watches)
    GET /floor.jpg        the floor seen from straight above (bird's-eye), brightened: the texture for the 3D view
    GET /api/wifi ...     same Wi-Fi API as the cars' bench
    POST /api/calibrate   solve the camera pose from the floor reference tags that are in view now (saved)
    POST /api/params      height_cm, roof_cm, yaw_deg, focal_px, tag_cm, view_cm

World frame (cm): x to the right in the picture, y up in the picture, z up from the floor; origin = the point straight below the
camera until floor reference tags define it. heading_deg: 0 = +x, 90 = +y (counter-clockwise from above). A car's tag is stuck on its
roof with the tag's top edge towards the car's front (make_tags.py prints them; ids 10 / 11 / 12 = car1 / car2 / car3).
"""
import argparse
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

FAMILY = "DICT_APRILTAG_36h11"
HERE = Path(__file__).resolve().parent
PARAMS_FILE = HERE / "overhead.json"
WEBCAM_PARAMS_FILE = HERE / "overhead_webcam.json"
CAR_IDS = {10: "car1", 11: "car2", 12: "car3"}
DEFAULTS = dict(
    height_cm=200.0,        # camera height above the floor (used until the pose is solved from floor tags)
    roof_cm=8.0,            # height of the tags on the cars' roofs above the floor
    tag_cm=6.0,             # side of the black square of every tag (floor and car tags)
    focal_px=1071.0,        # focal length in pixels of the DETECTION picture (OV5647 62 deg wide: ~0.827 x width)
    yaw_deg=0.0,            # turn the world about the vertical axis (only for the straight-down default)
    view_cm=None,           # [xmin, xmax, ymin, ymax] of the bird's-eye picture; None = what the camera sees of the floor
    floor_tags={},          # {"id": [x_cm, y_cm]}: tags lying on the floor (upright, top edge towards +y) at known places
    pose=None,              # saved camera pose from calibrate(): {"rvec": [...], "tvec": [...], "err_px": ..}
    gain=2.2,               # brightening of the bird's-eye / stream picture (the exposure is low)
    # --- camera ---
    size=[1296, 972],       # detection picture = sensor mode: 640x480 fast, 1296x972 the whole view (2x2 binned), 1920x1080 cropped, 2592x1944 full (slow)
    ae=True,                # auto exposure; False = fixed exposure_us / analogue_gain
    exposure_us=10000,      # manual exposure time (the frame rate caps it: 30 fps -> at most 33000)
    analogue_gain=4.0,      # manual gain 1..16
    ev=0.0,                 # auto exposure compensation (stops)
    awb=True,               # auto white balance
    fps=30,                 # frame rate limit
    vflip=False,            # mirror the picture (the camera is hung upside down / looks into a mirror)
    hflip=False,
)


class Locator:
    """Geometry of one overhead camera. Nothing here touches hardware."""

    def __init__(self, size=(1296, 972), p=None):
        self.w, self.h = size
        self.p = dict(DEFAULTS, **(p or {}))
        self.set_default_pose()
        if self.p.get("pose"):
            self.rvec = np.array(self.p["pose"]["rvec"], float).reshape(3, 1)
            self.tvec = np.array(self.p["pose"]["tvec"], float).reshape(3, 1)
            self.calibrated = True
            self.err_px = self.p["pose"].get("err_px")

    # ---- camera model ----------------------------------------------------------------
    def resize(self, size):
        """the picture size changed (another sensor mode): the focal length in pixels scales with the width, a solved pose stays valid"""
        w, h = int(size[0]), int(size[1])
        if (w, h) == (self.w, self.h):
            return
        s = w / self.w
        self.p["focal_px"] = float(self.p["focal_px"]) * s
        self.w, self.h = w, h
        self.p["size"] = [w, h]
        if self.err_px is not None:
            self.err_px *= s

    @property
    def K(self):
        f = float(self.p["focal_px"])
        return np.array([[f, 0, self.w / 2], [0, f, self.h / 2], [0, 0, 1]], float)

    def set_default_pose(self):
        """Straight down at (0, 0, height_cm); picture x -> world +x, picture up -> world +y."""
        R0 = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)
        th = math.radians(self.p["yaw_deg"])
        Rz = np.array([[math.cos(th), -math.sin(th), 0], [math.sin(th), math.cos(th), 0], [0, 0, 1]])
        R = R0 @ Rz
        self.rvec = cv2.Rodrigues(R)[0]
        self.tvec = np.array([[0.0], [0.0], [float(self.p["height_cm"])]])
        self.calibrated, self.err_px = False, None

    @property
    def R(self):
        return cv2.Rodrigues(self.rvec)[0]

    @property
    def center(self):
        """camera position in the world (cm)"""
        return (-self.R.T @ self.tvec).ravel()

    def pixel_to_world(self, uv, z=0.0):
        """Where the ray through picture point (u, v) meets the horizontal plane at height z (cm) -> (x, y)."""
        u, v = uv
        f = self.p["focal_px"]
        d = self.R.T @ np.array([(u - self.w / 2) / f, (v - self.h / 2) / f, 1.0])
        C = self.center
        if abs(d[2]) < 1e-9:
            return None
        s = (z - C[2]) / d[2]
        if s <= 0:
            return None
        P = C + s * d
        return float(P[0]), float(P[1])

    def world_to_pixel(self, xyz):
        pts, _ = cv2.projectPoints(np.array([xyz], float).reshape(1, 1, 3), self.rvec, self.tvec, self.K, None)
        return float(pts[0, 0, 0]), float(pts[0, 0, 1])

    # ---- cars ---------------------------------------------------------------------------
    def locate(self, tags, ids=None):
        """tags = [(id, corners 4x2 px in aruco order TL TR BR BL)] -> car list. The tag is on a roof (z = roof_cm); its top edge
        (TL-TR) points to the car's front."""
        z = float(self.p["roof_cm"])
        out = []
        for tid, c in tags:
            if ids is not None and tid not in ids:
                continue
            c = np.asarray(c, float).reshape(4, 2)
            ctr = self.pixel_to_world(c.mean(0), z)
            front = self.pixel_to_world((c[0] + c[1]) / 2, z)
            back = self.pixel_to_world((c[2] + c[3]) / 2, z)
            if not (ctr and front and back):
                continue
            side_px = float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]))
            out.append(dict(id=int(tid), x=ctr[0], y=ctr[1], heading=math.degrees(math.atan2(front[1] - back[1], front[0] - back[0])), side_px=side_px))
        return out

    # ---- pose from floor reference tags -------------------------------------------------------
    def calibrate(self, tags):
        """Solve the camera pose from the floor reference tags that are visible: p['floor_tags'] gives each one's centre (cm).
        Returns (ok, text); on success the pose is kept (and p['pose'] is filled so it can be saved)."""
        ft = {int(k): v for k, v in self.p["floor_tags"].items()}
        s = float(self.p["tag_cm"]) / 2
        obj, img = [], []
        for tid, c in tags:
            if tid in ft:
                X, Y = ft[tid]
                obj += [[X - s, Y + s, 0], [X + s, Y + s, 0], [X + s, Y - s, 0], [X - s, Y - s, 0]]
                img += np.asarray(c, float).reshape(4, 2).tolist()
        if len(obj) < 4:
            return False, f"바닥 기준 태그가 1개 이상 보여야 합니다 (지금 0개, 설정된 id: {sorted(ft)})"
        obj, img = np.array(obj, np.float64), np.array(img, np.float64)
        if len(obj) == 4:
            # one tag: a flat square has two mirror-like solutions; take the one where the camera looks (almost) straight down
            n, rvs, tvs, _ = cv2.solvePnPGeneric(obj, img, self.K, None, flags=cv2.SOLVEPNP_IPPE)
            ok, best = n > 0, None
            for r, t in zip(rvs, tvs):
                z = float((cv2.Rodrigues(r)[0].T @ np.array([0.0, 0.0, 1.0]))[2])         # optical axis height component: -1 = straight down
                if best is None or z < best[0]:
                    best = (z, r, t)
            if ok:
                rvec, tvec = best[1], best[2]
        else:
            ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, None, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return False, "자세 계산 실패"
        proj, _ = cv2.projectPoints(obj, rvec, tvec, self.K, None)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        self.rvec, self.tvec, self.calibrated, self.err_px = rvec, tvec, True, err
        self.p["pose"] = dict(rvec=rvec.ravel().tolist(), tvec=tvec.ravel().tolist(), err_px=err)
        c = self.center
        note = " — 1개만 썼으니 멀리 있는 차는 오차가 조금 클 수 있습니다(2개 이상이면 더 좋음)" if len(obj) == 4 else ""
        return True, f"기준 태그 {len(obj) // 4}개로 카메라 자세를 계산했습니다 (위치 {c[0]:.0f}, {c[1]:.0f}, 높이 {c[2]:.0f} cm, 오차 {err:.2f}px){note}"

    # ---- bird's-eye picture ------------------------------------------------------------------------
    def footprint(self):
        """[xmin, xmax, ymin, ymax] of the floor the picture covers (the four picture corners meet the floor)"""
        pts = [self.pixel_to_world(uv, 0.0) for uv in ((0, 0), (self.w, 0), (self.w, self.h), (0, self.h))]
        pts = [p for p in pts if p]
        if not pts:
            return [-100, 100, -75, 75]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return [min(xs), max(xs), min(ys), max(ys)]

    def view(self):
        v = self.p.get("view_cm")
        return list(v) if v else self.footprint()

    def birdseye(self, img, out_w=900):
        """The floor plane seen from straight above: (picture, view_cm). Anything standing above the floor is smeared outwards (that is
        what the 3D view hides by drawing the cars on top)."""
        xmin, xmax, ymin, ymax = self.view()
        s = out_w / (xmax - xmin)
        out_h = max(2, int(round((ymax - ymin) * s)))
        Hwp = self.K @ np.column_stack([self.R[:, 0], self.R[:, 1], self.tvec.ravel()])          # floor (x, y, 1) -> picture
        A = np.array([[s, 0, -xmin * s], [0, -s, ymax * s], [0, 0, 1]], float)                  # floor -> output pixel
        M = A @ np.linalg.inv(Hwp)                                                              # picture -> output pixel
        return cv2.warpPerspective(img, M, (out_w, out_h), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0)), [xmin, xmax, ymin, ymax]


# =====================================================================================================================
#  the node
# =====================================================================================================================
def angle_mix(old, new, a):
    """circular low-pass of an angle in degrees"""
    r = math.radians
    return math.degrees(math.atan2(a * math.sin(r(new)) + (1 - a) * math.sin(r(old)), a * math.cos(r(new)) + (1 - a) * math.cos(r(old))))


class Tracker:
    """Smooths what the locator says and remembers where each car has been."""

    def __init__(self, alpha=0.55, hold_s=1.5, trail_cm=3.0, trail_n=240):
        self.alpha, self.hold_s, self.trail_cm, self.trail_n = alpha, hold_s, trail_cm, trail_n
        self.t = {}

    def update(self, cars, now):
        for c in cars:
            tr = self.t.get(c["id"])
            if tr is None or now - tr["seen"] > 3.0:
                self.t[c["id"]] = dict(x=c["x"], y=c["y"], heading=c["heading"], speed=0.0, seen=now, side_px=c["side_px"], trail=[(c["x"], c["y"])])
                continue
            a = self.alpha
            dt = max(1e-3, now - tr["seen"])
            nx, ny = a * c["x"] + (1 - a) * tr["x"], a * c["y"] + (1 - a) * tr["y"]
            v = math.hypot(nx - tr["x"], ny - tr["y"]) / dt
            tr["speed"] = 0.7 * tr["speed"] + 0.3 * v
            tr["x"], tr["y"] = nx, ny
            tr["heading"] = angle_mix(tr["heading"], c["heading"], a)
            tr["seen"], tr["side_px"] = now, c["side_px"]
            lx, ly = tr["trail"][-1]
            if math.hypot(nx - lx, ny - ly) >= self.trail_cm:
                tr["trail"].append((nx, ny))
                del tr["trail"][:-self.trail_n]

    def snapshot(self, now, trail=80):
        out = []
        for tid, tr in sorted(self.t.items()):
            age = now - tr["seen"]
            if age > self.hold_s:
                continue
            out.append(dict(id=tid, name=CAR_IDS.get(tid, f"tag {tid}"), x=round(tr["x"], 1), y=round(tr["y"], 1), heading=round(tr["heading"], 1),
                            speed=round(tr["speed"], 1), age=round(age, 2), side_px=round(tr["side_px"], 1),
                            trail=[[round(x, 1), round(y, 1)] for x, y in tr["trail"][-trail:]]))
        return out


class SyntheticScene:
    """Stands in for the camera (python3 overhead.py --demo): three tagged boxes driving round an oval over a dark floor with a
    coloured track, drawn through the same pinhole model, so the whole pipeline and the 3D page can be tried on any PC."""

    def __init__(self, loc):
        self.loc = loc
        self.dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILY))
        self.t0 = time.time()
        self.floor = self._floor()

    def _oval(self):
        xmin, xmax, ymin, ymax = self.loc.footprint()
        return 0.34 * (xmax - xmin), 0.30 * (ymax - ymin)

    def _floor(self):
        w, h = self.loc.w, self.loc.h
        img = np.full((h, w, 3), (38, 34, 30), np.uint8)
        rx, ry = self._oval()
        pts = [self.loc.world_to_pixel((rx * math.cos(2 * math.pi * k / 120), ry * math.sin(2 * math.pi * k / 120), 0.0)) for k in range(120)]
        cv2.polylines(img, [np.array(pts, np.int32).reshape(-1, 1, 2)], True, (40, 40, 230), 16, cv2.LINE_AA)
        return img

    def pose(self, k, t):
        rx, ry = self._oval()
        a = t * (0.5 - 0.12 * k) + k * 2.1
        return rx * math.cos(a), ry * math.sin(a), math.degrees(math.atan2(ry * math.cos(a), -rx * math.sin(a)))

    def frame(self):
        t = time.time() - self.t0
        bgr = self.floor.copy()
        for k, tid in enumerate((10, 11, 12)):
            x, y, hd = self.pose(k, t)
            self._tag(bgr, tid, x, y, self.loc.p["roof_cm"], hd, self.loc.p["tag_cm"])
        bgr = cv2.GaussianBlur(bgr, (3, 3), 0)
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), bgr

    def _tag(self, canvas, tid, x, y, z, hd, side):
        m = cv2.aruco.generateImageMarker(self.dict, tid, 80)
        img = np.full((100, 100), 255, np.uint8)
        img[10:90, 10:90] = m
        th = math.radians(hd)
        f, r = np.array([math.cos(th), math.sin(th)]), np.array([math.sin(th), -math.cos(th)])
        hs, c = side / 2 * 1.25, np.array([x, y])
        quad = [c + f * hs - r * hs, c + f * hs + r * hs, c - f * hs + r * hs, c - f * hs - r * hs]
        px = np.array([self.loc.world_to_pixel((q[0], q[1], z)) for q in quad], np.float32)
        M = cv2.getPerspectiveTransform(np.array([[0, 0], [99, 0], [99, 99], [0, 99]], np.float32), px)
        warped = cv2.warpPerspective(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), M, (self.loc.w, self.loc.h), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full((100, 100), 255, np.uint8), M, (self.loc.w, self.loc.h))
        canvas[mask > 127] = warped[mask > 127]


class Overhead:
    PARAM_KEYS = ("height_cm", "roof_cm", "tag_cm", "focal_px", "yaw_deg", "view_cm", "floor_tags", "gain", "vflip", "hflip",
                  "size", "ae", "exposure_us", "analogue_gain", "ev", "awb", "fps")
    LIVE_KEYS = ("ae", "exposure_us", "analogue_gain", "ev", "awb", "fps")
    REOPEN_KEYS = ("size", "vflip", "hflip")

    def __init__(self, size=(1296, 972), demo=False, params_file=PARAMS_FILE, webcam=None, overrides=None):
        self.demo, self.webcam = demo, webcam        # webcam: index of a USB camera on a PC (cv2.VideoCapture); None = the Pi camera
        self.bgr = demo or webcam is not None        # these sources deliver colour BGR pictures; the Pi camera delivers YUV420
        if webcam is not None and params_file == PARAMS_FILE:
            params_file = WEBCAM_PARAMS_FILE         # a PC webcam has its own calibration, never mixed with the Pi's
        self.params_file = Path(params_file)
        p = {}
        if self.params_file.exists():
            try:
                p = json.loads(self.params_file.read_text(encoding="utf-8"))
            except ValueError:
                print("ignoring unreadable", self.params_file.name)
        if webcam is not None:
            p.setdefault("gain", 1.0)                           # a webcam picture is already bright; the Pi's low exposure needs 2.2
            p.setdefault("size", [1280, 720])
            p.setdefault("focal_px", 0.8 * p["size"][0])        # typical 60-70 deg webcam; correct it with --focal or the page
            p.setdefault("height_cm", 50.0)
            p.setdefault("roof_cm", 0.0)                        # a printed tag lying on the table / held flat
            p.setdefault("floor_tags", {"0": [0, 0]})           # tag id 0 laid flat in the middle of the table = world origin
        p.update(overrides or {})                               # command line options win over the saved ones
        if size is not None:
            p["size"] = list(size)
        self.size = tuple(p.get("size") or DEFAULTS["size"])
        self.loc = Locator(self.size, p)
        self.reopen = False                                     # picture size / flips changed: open the camera again
        self.controls_dirty = False                             # exposure etc. changed: tell the camera
        self.meta = {}
        self.tracker = Tracker()
        self.running = True
        self.lock = threading.Lock()
        self.tags = []                  # last detections [(id, corners)]
        self.floor_seen = []
        self.fps, self.detect_ms = 0.0, 0.0
        self.last_frame = None          # last picture (demo: colour, camera: YUV420) for the floor texture
        self.cond = threading.Condition()
        self.jpeg, self.frame_id, self.viewers = b"", 0, 0
        self.floor_cache = (0.0, b"", [0, 0, 0, 0])
        self.message = ""
        self.error = None
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILY)), self._det_params())
        self.scene = SyntheticScene(self.loc) if demo else None
        self.cam = None

    @staticmethod
    def _det_params():
        d = cv2.aruco.DetectorParameters()
        # the AprilTag corner refinement runs on EVERY candidate square and cost ~490 ms per 1296x972 picture on car3 (a ceiling full of
        # little marks); without it the same picture takes ~35 ms. Refine only the tags that were really found (refine_corners).
        d.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
        d.minMarkerPerimeterRate = 0.06      # ignore anything smaller than ~19 px per side (our tags are 30 px and up)
        return d

    @staticmethod
    def refine_corners(gray, tags):
        """sub-pixel corners for the found tags only"""
        out = []
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.02)
        for tid, c in tags:
            c = np.ascontiguousarray(c, np.float32).reshape(4, 1, 2)
            side = float(np.mean([np.linalg.norm(c[k, 0] - c[(k + 1) % 4, 0]) for k in range(4)]))
            win = max(2, int(side / 12))
            try:
                cv2.cornerSubPix(gray, c, (win, win), (-1, -1), crit)
            except cv2.error:
                pass
            out.append((tid, c.reshape(4, 2)))
        return out

    def save_params(self):
        keep = {k: v for k, v in self.loc.p.items() if v is not None}
        tmp = self.params_file.with_suffix(".tmp")
        tmp.write_text(json.dumps(keep, indent=2), encoding="utf-8")
        tmp.replace(self.params_file)

    # ---- camera + detection thread ----------------------------------------------------------------
    def camera_controls(self):
        p = self.loc.p
        dur = int(1e6 / max(1, float(p["fps"])))
        c = {"AwbEnable": bool(p["awb"]), "FrameDurationLimits": (dur, dur)}
        if p["ae"]:
            c.update(AeEnable=True, ExposureValue=float(p["ev"]))
        else:
            c.update(AeEnable=False, ExposureTime=int(p["exposure_us"]), AnalogueGain=float(p["analogue_gain"]))
        return c

    def open_webcam(self):
        """USB camera on a PC. The camera decides the real picture size; the geometry follows it."""
        w, h = self.size
        if self.cam is not None:
            self.cam.release()
        backends = [cv2.CAP_DSHOW, cv2.CAP_ANY] if sys.platform == "win32" else [cv2.CAP_ANY]
        cap = None
        for be in backends:
            cap = cv2.VideoCapture(int(self.webcam), be)
            if cap.isOpened():
                break
            cap.release()
        if cap is None or not cap.isOpened():
            raise RuntimeError(f"cannot open webcam {self.webcam} (try --webcam 1, and close other programs that use it)")
        # Uncompressed YUY2 (the default of many webcams) is limited by USB bandwidth to ~10 fps at 1280x720; MJPG gives 30 fps.
        # The format has to be asked for BEFORE the size.
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        cap.set(cv2.CAP_PROP_FPS, float(self.loc.p["fps"]))
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        ok, frame = cap.read()
        if not ok:
            cap.release()
            raise RuntimeError(f"webcam {self.webcam} gives no picture")
        real = (frame.shape[1], frame.shape[0])
        if real != (w, h):
            self.loc.resize(real)                        # focal length (px) scales with the width
            self.size = real
        fcc = int(cap.get(cv2.CAP_PROP_FOURCC) or 0)
        self.meta = dict(format="".join(chr((fcc >> 8 * i) & 255) for i in range(4)).strip("\x00 ") or "?", fps_set=round(cap.get(cv2.CAP_PROP_FPS) or 0))
        self.floor_cache = (0.0, b"", [0, 0, 0, 0])
        return cap

    def open_camera(self):
        if self.webcam is not None:
            return self.open_webcam()
        from libcamera import Transform
        from picamera2 import Picamera2
        w, h = self.size
        cam = Picamera2()
        cfg = cam.create_video_configuration(
            main={"size": (w, h), "format": "YUV420"}, lores={"size": (w // 2, h // 2), "format": "YUV420"}, raw={"size": (w, h)},
            transform=Transform(vflip=bool(self.loc.p.get("vflip")), hflip=bool(self.loc.p.get("hflip"))),
            controls=self.camera_controls(), buffer_count=4)
        cam.configure(cfg)
        cam.start()
        return cam

    def _camera_housekeeping(self, now):
        """apply changed options; every second read back what the camera really uses"""
        if self.demo:
            self.reopen = self.controls_dirty = False
            return
        if self.reopen:
            self.reopen = False
            try:
                if self.webcam is not None:
                    self.cam.release()
                else:
                    self.cam.stop()
                    self.cam.close()
            except Exception:
                pass
            try:
                self.cam = self.open_camera()
            except Exception as e:
                if self.webcam is None:
                    raise
                self.cam, self.reopen = None, True       # webcam busy / wrong number: say why and keep trying
                self.error = f"{type(e).__name__}: {e}"
                time.sleep(1)
                return
            time.sleep(0.5)
        if self.webcam is not None:                      # exposure etc. are the webcam driver's business
            self.controls_dirty = False
            return
        if self.controls_dirty:
            self.controls_dirty = False
            try:
                self.cam.set_controls(self.camera_controls())
            except Exception as e:
                self.error = f"camera controls: {type(e).__name__}: {e}"
        if now - getattr(self, "_meta_t", 0) > 1.0:
            self._meta_t = now
            try:
                m = self.cam.capture_metadata()
                self.meta = {k: (round(float(m[k]), 2) if k != "ExposureTime" else int(m[k])) for k in ("ExposureTime", "AnalogueGain", "Lux") if k in m}
            except Exception:
                pass

    def loop(self):
        n, t_fps = 0, time.monotonic()
        while self.running and not self.demo and self.cam is None:
            try:
                self.cam = self.open_camera()
            except Exception as e:                       # e.g. webcam busy: keep trying, the page shows the reason
                self.error = f"{type(e).__name__}: {e}"
                time.sleep(2)
        while self.running:
            try:
                self._camera_housekeeping(time.monotonic())
                if self.demo:
                    time.sleep(1 / 15)
                    gray, frame = self.scene.frame()
                elif self.webcam is not None:
                    if self.cam is None:
                        continue
                    ok, frame = self.cam.read()
                    if not ok:
                        raise RuntimeError("webcam stopped delivering pictures")
                    vf, hf = bool(self.loc.p.get("vflip")), bool(self.loc.p.get("hflip"))
                    if vf or hf:
                        frame = cv2.flip(frame, -1 if (vf and hf) else (0 if vf else 1))
                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    self.error = None
                else:
                    frame = self.cam.capture_array("main")      # YUV420, rows = 1.5 x height, columns = the (padded) stride
                    gray = frame[:self.size[1], :self.size[0]]  # the Y plane without the padding columns
                t0 = time.perf_counter()
                corners, ids, _ = self.detector.detectMarkers(gray)
                self.detect_ms = (time.perf_counter() - t0) * 1000
                tags = [] if ids is None else self.refine_corners(gray, [(int(i), c.reshape(4, 2)) for i, c in zip(ids.ravel(), corners)])
                self.detect_ms = (time.perf_counter() - t0) * 1000
                now = time.monotonic()
                cars = self.loc.locate(tags, ids=CAR_IDS)
                floor_ids = {int(k) for k in self.loc.p["floor_tags"]}
                with self.lock:
                    self.tags = tags
                    self.floor_seen = sorted(i for i, _ in tags if i in floor_ids)
                    self.tracker.update(cars, now)
                    self.last_frame = frame
                n += 1
                if now - t_fps >= 1.0:
                    self.fps, n, t_fps = n / (now - t_fps), 0, now
                if self.viewers:
                    self._make_stream_picture(frame, tags)
            except Exception as e:
                self.error = f"{type(e).__name__}: {e}"
                time.sleep(0.5)

    # ---- pictures ---------------------------------------------------------------------------------
    def _to_bgr(self, frame):
        return frame if self.bgr else cv2.cvtColor(frame, cv2.COLOR_YUV2BGR_I420)[:, :self.size[0]]    # drop the padding columns

    def _bright(self, bgr):
        return cv2.convertScaleAbs(bgr, alpha=float(self.loc.p["gain"]))

    def _make_stream_picture(self, frame, tags):
        img = self._bright(self._to_bgr(frame))
        s = 960 / img.shape[1]
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        for tid, c in tags:
            pts = (np.asarray(c) * s).astype(np.int32)
            car = tid in CAR_IDS
            cv2.polylines(img, [pts.reshape(-1, 1, 2)], True, (0, 255, 0) if car else (255, 200, 0), 2, cv2.LINE_AA)
            cv2.circle(img, (int(pts[0, 0]), int(pts[0, 1])), 5, (0, 0, 255), -1)             # top-left corner: the car's front is on this side
            label = CAR_IDS.get(tid, f"id{tid}")
            org = (int(pts[:, 0].min()), int(pts[:, 1].min()) - 8)
            cv2.putText(img, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
        with self.cond:
            self.jpeg, self.frame_id = jpg, self.frame_id + 1
            self.cond.notify_all()

    @staticmethod
    def _hide_roof_tags(bgr, tags):
        """The tags are above the floor, so on a floor picture they would be smeared; paint them out (the 3D view draws the cars)."""
        hh, ww = bgr.shape[:2]
        for tid, c in tags:
            if tid not in CAR_IDS:
                continue
            c = np.asarray(c, np.float32)
            ctr = c.mean(0)
            pts = (ctr + (c - ctr) * 1.5).astype(np.int32)
            x0, y0 = np.maximum(pts.min(0) - 12, 0)
            x1, y1 = np.minimum(pts.max(0) + 12, [ww, hh])
            if x1 - x0 < 4 or y1 - y0 < 4:
                continue
            crop = bgr[y0:y1, x0:x1].copy()
            mask = np.zeros(crop.shape[:2], np.uint8)
            cv2.fillConvexPoly(mask, pts - np.array([x0, y0], np.int32), 255)
            bgr[y0:y1, x0:x1] = cv2.inpaint(crop, mask, 3, cv2.INPAINT_TELEA)

    def floor_jpeg(self, out_w=900):
        """bird's-eye picture of the floor (cached for 0.5 s)"""
        now = time.time()
        if now - self.floor_cache[0] < 0.5 and self.floor_cache[1]:
            return self.floor_cache[1], self.floor_cache[2]
        with self.lock:
            frame, tags = self.last_frame, list(self.tags)
        if frame is None:
            return b"", [0, 0, 0, 0]
        img = self._bright(self._to_bgr(frame))
        self._hide_roof_tags(img, tags)
        out, view = self.loc.birdseye(img, out_w)
        jpg = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        self.floor_cache = (now, jpg, view)
        return jpg, view

    # ---- state ------------------------------------------------------------------------------------------
    def state(self):
        try:
            from tracer_web import SYS
            sysinfo = dict(SYS)
        except Exception:
            sysinfo = {}
        now = time.monotonic()
        with self.lock:
            tags = self.tracker.snapshot(now)
            floor_seen = list(self.floor_seen)
            seen = [dict(id=i, u=round(float(c[:, 0].mean())), v=round(float(c[:, 1].mean())),
                         side_px=round(float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)])), 1)) for i, c in self.tags]
        loc = self.loc
        return dict(role="overhead", fps=round(self.fps, 1), detect_ms=round(self.detect_ms, 1), demo=self.demo, webcam=self.webcam, error=self.error,
                    camera=dict(size=[loc.w, loc.h], focal_px=round(loc.p["focal_px"], 1), height_cm=loc.p["height_cm"], calibrated=loc.calibrated,
                                controls=dict(ae=bool(loc.p["ae"]), exposure_us=loc.p["exposure_us"], analogue_gain=loc.p["analogue_gain"], ev=loc.p["ev"],
                                              awb=bool(loc.p["awb"]), fps=loc.p["fps"], gain=loc.p["gain"], hflip=bool(loc.p["hflip"]),
                                              vflip=bool(loc.p["vflip"]), meta=dict(self.meta)),
                                err_px=None if loc.err_px is None else round(loc.err_px, 2), position_cm=[round(float(v), 1) for v in loc.center]),
                    world=dict(view_cm=[round(v, 1) for v in loc.view()], roof_cm=loc.p["roof_cm"], tag_cm=loc.p["tag_cm"],
                               floor_tags={str(k): v for k, v in loc.p["floor_tags"].items()}),
                    tags=tags, floor_tags_seen=floor_seen, seen=seen, message=self.message, sys=sysinfo)

    def calibrate(self):
        with self.lock:
            tags = list(self.tags)
        ok, text = self.loc.calibrate(tags)
        if ok:
            self.save_params()
            self.floor_cache = (0.0, b"", [0, 0, 0, 0])
        self.message = text
        return ok, text

    def set_params(self, d):
        d = dict(d)
        reopen = False
        if "webcam" in d:
            n = d.pop("webcam")
            if self.webcam is not None and n is not None and int(n) != self.webcam:
                self.webcam = int(n)
                reopen = True
        if "size" in d:
            sz = d.pop("size")
            if isinstance(sz, str):
                sz = [int(v) for v in sz.lower().split("x")]
            sz = [int(sz[0]), int(sz[1])]
            if sz != [self.loc.w, self.loc.h]:
                self.loc.resize(sz)
                self.size = (sz[0], sz[1])
                reopen = True
                if self.scene is not None:
                    self.scene = SyntheticScene(self.loc)
        for k in self.PARAM_KEYS:
            if k in d:
                self.loc.p[k] = d[k]
        if self.webcam is not None and "fps" in d:
            reopen = True                                # the frame rate is asked from the webcam when it is opened
        if reopen or any(k in d for k in self.REOPEN_KEYS):
            self.reopen = True
        if any(k in d for k in self.LIVE_KEYS):
            self.controls_dirty = True
        if d.get("reset_pose"):
            self.loc.p["pose"] = None
            self.loc.set_default_pose()
        elif any(k in d for k in ("height_cm", "yaw_deg")) and not self.loc.calibrated:
            self.loc.set_default_pose()
        self.save_params()
        self.floor_cache = (0.0, b"", [0, 0, 0, 0])


PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Overhead camera</title><style>body{margin:0;background:#0b0f17;color:#e9eef6;font:15px system-ui,"Malgun Gothic",sans-serif}main{max-width:980px;margin:auto;padding:16px}
img{width:100%;border-radius:12px;background:#000}table{width:100%;border-collapse:collapse;margin:10px 0}td,th{padding:5px 8px;border-bottom:1px solid #2a3344;text-align:left}
.hide{display:none!important}button{font:inherit;padding:7px 14px;border-radius:99px;border:1px solid #3a4560;background:#151d29;color:#e9eef6;cursor:pointer}.d{color:#8794a8}</style></head><body><main>
<h2><span id="ttl">천장 카메라</span> <span class="d" id="st"></span></h2><img src="/stream.mjpg" alt="live">
<p><button id="cal">바닥 기준 태그로 보정</button> <span class="d" id="msg"></span></p>
<table><thead><tr><th>태그</th><th>x (cm)</th><th>y (cm)</th><th>방향 (°)</th><th>속도 (cm/s)</th></tr></thead><tbody id="tb"></tbody></table>
<p class="d" id="cam"></p><h3 style="margin:18px 0 6px">카메라 조절</h3>
<div id="cc" style="display:grid;grid-template-columns:130px 1fr 70px;gap:8px 10px;align-items:center">
<div class="pi" style="display:contents">
<span>노출</span><select id="c_ae"><option value="1">자동</option><option value="0">수동</option></select><span></span>
<span>노출 시간</span><input type="range" id="c_exposure_us" min="200" max="33000" step="100"><span id="v_exposure_us" class="d"></span>
<span>게인</span><input type="range" id="c_analogue_gain" min="1" max="16" step="0.1"><span id="v_analogue_gain" class="d"></span>
<span>밝기 보정(EV)</span><input type="range" id="c_ev" min="-3" max="3" step="0.25"><span id="v_ev" class="d"></span>
</div>
<span>화면 밝기 배율</span><input type="range" id="c_gain" min="0.5" max="6" step="0.1"><span id="v_gain" class="d"></span>
<div class="pi" style="display:contents"><span>프레임 속도</span><select id="c_fps"><option>10</option><option>15</option><option>20</option><option>30</option><option>40</option></select><span class="d">fps</span></div>
<span>해상도</span><select id="c_size"><option value="640x480">640×480 (가장 빠름)</option><option value="1296x972">1296×972 (전체 화각, 기본)</option><option value="1920x1080">1920×1080 (가장자리 잘림)</option><option value="2592x1944">2592×1944 (최대, 느림)</option></select><span></span>
<div class="pi" style="display:contents"><span>자동 화이트밸런스</span><input type="checkbox" id="c_awb"><span></span></div>
<span>좌우 뒤집기</span><input type="checkbox" id="c_hflip"><span></span>
<span>상하 뒤집기</span><input type="checkbox" id="c_vflip"><span></span>
</div>
<p class="d pi" id="c_now" style="font-size:13px"></p>
<p class="d pi" style="font-size:12px">노출·게인·EV·화이트밸런스·프레임 속도는 바로 적용됩니다. 해상도와 뒤집기는 카메라를 다시 열어서 1~2초 걸립니다. 값은 저장되어 재부팅 후에도 유지됩니다. 해상도를 바꾸면 초점거리(화소)가 비례해서 바뀌고 보정 결과는 그대로 유지됩니다.</p>
</main><script>
const $=s=>document.querySelector(s);
const CC=['ae','exposure_us','analogue_gain','ev','gain','fps','size','awb','hflip','vflip'];
let ccInit=false,ccBusy=0;
function ccPost(o){ccBusy=Date.now()+1500;fetch('/api/params',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(o)})}
CC.forEach(k=>{const el=$('#c_'+k);el.addEventListener('input',()=>{let v;
 if(el.type==='checkbox')v=el.checked;else if(k==='ae')v=el.value==='1';else if(k==='size')v=el.value.split('x').map(Number);else if(el.tagName==='SELECT')v=Number(el.value);else v=Number(el.value);
 const lab=$('#v_'+k);if(lab)lab.textContent=el.value;ccPost({[k]:v});
 if(k==='ae')ccManual(!v)})});
function ccManual(m){$('#c_exposure_us').disabled=!m;$('#c_analogue_gain').disabled=!m;$('#c_ev').disabled=m}
function ccDraw(s){
 const c=s.camera.controls;if(!c||Date.now()<ccBusy)return;
 if(!ccInit){ccInit=true;if(s.webcam!=null){document.querySelectorAll('.pi').forEach(e=>e.classList.add('hide'));$('#ttl').textContent='웹캠';
  $('#c_size').innerHTML='<option value="640x480">640×480 (빠름)</option><option value="1280x720">1280×720 (기본)</option><option value="1920x1080">1920×1080 (선명, 느림)</option>';
  $('#cc').insertAdjacentHTML('beforeend','<span class="d" style="grid-column:1/-1;font-size:12px">카메라 높이·화각·태그 크기·웹캠 번호는 대시보드(포트 9000)의 /webcam 화면에서 바꿉니다.</span>')}}
 const set=(k,v)=>{const el=$('#c_'+k);if(!el||document.activeElement===el)return;if(el.type==='checkbox')el.checked=!!v;else el.value=v;const l=$('#v_'+k);if(l)l.textContent=v};
 set('ae',c.ae?'1':'0');set('exposure_us',c.exposure_us);set('analogue_gain',c.analogue_gain);set('ev',c.ev);set('gain',c.gain);set('fps',c.fps);
 set('size',s.camera.size[0]+'x'+s.camera.size[1]);set('awb',c.awb);set('hflip',c.hflip);set('vflip',c.vflip);ccManual(!c.ae);
 const m=c.meta||{};$('#c_now').textContent='지금 카메라: 노출 '+(m.ExposureTime||'-')+' µs · 게인 '+(m.AnalogueGain?m.AnalogueGain.toFixed(1):'-')+' · 조도 '+(m.Lux!=null?Math.round(m.Lux):'-')
}

$('#cal').onclick=async()=>{const r=await fetch('/api/calibrate',{method:'POST'});const j=await r.json();$('#msg').textContent=j.text||''};
setInterval(async()=>{try{const s=await (await fetch('/api/state')).json();
 $('#st').textContent=s.fps+' fps · 검출 '+s.detect_ms+' ms'+(s.demo?' · 데모':'')+(s.webcam!=null?' · 웹캠':'');ccDraw(s);
 $('#cam').textContent='카메라 높이 '+s.camera.height_cm+' cm · '+(s.camera.calibrated?'보정됨(오차 '+s.camera.err_px+'px)':'보정 안 됨(수직 하향 가정)')+' · 바닥 기준 태그 '+s.floor_tags_seen.length+'개 보임';
 const tb=$('#tb');tb.textContent='';for(const t of s.tags){const r=tb.insertRow();[t.name,t.x,t.y,t.heading,t.speed].forEach(v=>r.insertCell().textContent=v)}
 if(s.message)$('#msg').textContent=s.message}catch(e){}},500);
</script></body></html>"""


def make_handler(node):
    from wifi import Wifi
    wifi = Wifi()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def handle(self):
            try:    # a browser closing a tab mid-picture is normal, not an error worth a traceback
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
            if path == "/":
                self.reply(200, PAGE.encode(), "text/html; charset=utf-8")
            elif path == "/api/state":
                self.reply(200, node.state())
            elif path == "/floor.jpg":
                jpg, view = node.floor_jpeg()
                if not jpg:
                    return self.reply(503, {"error": "no picture yet"})
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-View-Cm", ",".join(f"{v:.2f}" for v in view))
                self.end_headers()
                self.wfile.write(jpg)
            elif path == "/stream.mjpg":
                self.stream()
            elif path.startswith("/api/wifi"):
                q = self.path.partition("?")[2]
                self.reply(200, wifi.status(scan="scan=1" in q, rescan="rescan=1" in q))
            else:
                self.reply(404, {"error": "not found"})

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            node.viewers += 1
            last = node.frame_id
            try:
                while node.running:
                    with node.cond:
                        if not node.cond.wait_for(lambda: node.frame_id != last, timeout=2):
                            continue
                        jpg, last = node.jpeg, node.frame_id
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                node.viewers -= 1

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return self.reply(400, {"error": "bad json"})
            p = self.path.split("?")[0]
            if p == "/api/calibrate":
                ok, text = node.calibrate()
                self.reply(200 if ok else 409, {"ok": ok, "text": text})
            elif p == "/api/params":
                node.set_params(body)
                self.reply(200, {k: node.loc.p[k] for k in Overhead.PARAM_KEYS})
            elif p == "/api/wifi/connect":
                ok, text = wifi.connect(armed=False, profile=body.get("profile"), ssid=body.get("ssid"), password=body.get("password"))
                self.reply(200 if ok else 409, {"ok": ok, "text": text})
            elif p == "/api/wifi/confirm":
                ok, text = wifi.confirm()
                self.reply(200 if ok else 409, {"ok": ok, "text": text})
            elif p == "/api/wifi/prefer":
                ok, text = wifi.prefer(body.get("profile", ""))
                self.reply(200 if ok else 409, {"ok": ok, "text": text})
            elif p == "/api/stop":
                self.reply(200, {"armed": False})                   # nothing here drives; keeps "stop all" harmless
            else:
                self.reply(404, {"error": "not found"})

    return Handler, wifi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--demo", action="store_true", help="no camera: three tagged boxes drive round an oval (try it on any PC)")
    ap.add_argument("--webcam", nargs="?", const=0, type=int, default=None, metavar="N",
                    help="use USB webcam number N (default 0) of this PC instead of the Pi camera; has its own saved settings (overhead_webcam.json)")
    ap.add_argument("--height", type=float, default=None, help="camera height above the floor / table in cm (webcam default 50)")
    ap.add_argument("--tag-cm", type=float, default=None, help="side of the black square of the printed tags in cm")
    ap.add_argument("--roof-cm", type=float, default=None, help="height of the car tags above the floor in cm")
    ap.add_argument("--focal", type=float, default=None, help="focal length in pixels of the picture (webcam default 0.8 x width)")
    ap.add_argument("--size", default=None, help="detection picture size, e.g. 1296x972 (default: the saved one, else 1296x972 = the whole view)")
    args = ap.parse_args()
    size = tuple(int(v) for v in args.size.lower().split("x")) if args.size else None
    over = {k: v for k, v in dict(height_cm=args.height, tag_cm=args.tag_cm, roof_cm=args.roof_cm, focal_px=args.focal).items() if v is not None}
    node = Overhead(size, demo=args.demo, webcam=args.webcam, overrides=over)
    threading.Thread(target=node.loop, daemon=True).start()
    Handler, wifi = make_handler(node)

    class Shim:                          # what tracer_web.sys_loop needs: temperature, power flags, Wi-Fi line
        running = True

    shim = Shim()
    shim.wifi = wifi
    try:
        import tracer_web
        threading.Thread(target=tracer_web.sys_loop, args=(shim,), daemon=True).start()
    except Exception as e:
        print("system info unavailable:", type(e).__name__, e)
    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    server.daemon_threads = True
    print(f"overhead node on http://0.0.0.0:{args.port}  ({'demo' if args.demo else 'webcam %d' % args.webcam if args.webcam is not None else 'camera'} {node.size[0]}x{node.size[1]})")
    try:
        server.serve_forever()
    finally:
        node.running = False
        shim.running = False


if __name__ == "__main__":
    main()
