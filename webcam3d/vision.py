"""AprilTag detection and 6-DoF tag pose (no camera, no web: pure functions, unit-tested).

Frames used here
    camera frame   OpenCV: x right, y down, z forward (cm)
    tag frame      x right, y up (in the tag picture), z out of the paper
    world frame    z up.  Reference tag present: the reference tag's frame (the paper it lies on is the floor, its centre the origin).
                   Otherwise the camera frame turned to z-up: X = x, Y = z (forward), Z = -y.
"""
import math
import time

import cv2
import numpy as np

FAMILY = "DICT_APRILTAG_36h11"
CAR_NAMES = {10: "car1", 11: "car2", 12: "car3"}
HOLD_S = 0.6            # a tag that was just lost stays in the scene (faded) this long
REF_HOLD_S = 8.0        # the reference tag's last pose is kept this long after it is covered / lost
CAM_TO_WORLD = np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]])      # camera frame -> z-up frame (no reference tag)


def dictionary():
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILY))


def intrinsics(w, h, hfov_deg):
    """pinhole camera matrix from the horizontal field of view (no lens distortion)"""
    f = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])


def tag_pattern(tag_id):
    """the 8x8 picture of a tag (border included) as a string of 64 characters, '1' = black"""
    img = cv2.aruco.generateImageMarker(dictionary(), int(tag_id), 8)
    return "".join("1" if v < 128 else "0" for v in img.ravel())


class Detector:
    def __init__(self):
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE      # refined below, only for the tags that were really found
        p.minMarkerPerimeterRate = 0.02
        self.det = cv2.aruco.ArucoDetector(dictionary(), p)

    def detect(self, gray):
        """[(id, corners 4x2)] in the order top-left, top-right, bottom-right, bottom-left of the tag picture"""
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None:
            return []
        out = []
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.02)
        for tid, c in zip(ids.ravel(), corners):
            c = np.ascontiguousarray(c, np.float32).reshape(4, 1, 2)
            side = float(np.mean([np.linalg.norm(c[k, 0] - c[(k + 1) % 4, 0]) for k in range(4)]))
            win = max(2, int(side / 12))
            try:
                cv2.cornerSubPix(gray, c, (win, win), (-1, -1), crit)
            except cv2.error:
                pass
            out.append((int(tid), c.reshape(4, 2)))
        return out


def tag_poses(corners, K, tag_cm):
    """Both solutions of the square-pose problem, best first: [(R 3x3, t 3, reprojection error px)].
    A flat square seen from afar has two almost equally good poses (the 'flip'); the tracker picks the one that continues the motion."""
    s = float(tag_cm) / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)
    img = np.asarray(corners, np.float64).reshape(4, 2)
    try:
        n, rvs, tvs, errs = cv2.solvePnPGeneric(obj, img, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    except cv2.error:
        return []
    out = []
    for rv, tv in zip(rvs, tvs):
        proj, _ = cv2.projectPoints(obj, rv, tv, K, None)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        t = tv.reshape(3)
        if t[2] > 0:                                         # in front of the camera
            out.append((cv2.Rodrigues(rv)[0], t, err))
    return sorted(out, key=lambda a: a[2])


def rot_angle(Ra, Rb):
    """angle (degrees) between two rotations"""
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def rot_blend(Ra, Rb, a):
    """a fraction a of the way from Ra to Rb"""
    rv = cv2.Rodrigues(Ra.T @ Rb)[0]
    return Ra @ cv2.Rodrigues(rv * a)[0]


def euler_zyx(R):
    """(yaw, pitch, roll) in degrees of a rotation matrix (Z up)"""
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    pitch = math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0]))))
    roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    return yaw, pitch, roll


class Tracker:
    """Smooths every tag's pose over time and chooses between the two flip solutions."""

    def __init__(self, alpha=0.6):
        self.alpha = alpha
        self.t = {}

    def update(self, tid, solutions, now):
        if not solutions:
            return
        best = solutions[0]
        tr = self.t.get(tid)
        if tr is not None and now - tr["seen"] < 1.0:
            # among the nearly equally good solutions take the one closest to where the tag was
            ok = [s for s in solutions if s[2] <= best[2] * 2 + 1.0]
            best = min(ok, key=lambda s: rot_angle(tr["R"], s[0]))
            R = rot_blend(tr["R"], best[0], self.alpha)
            t = self.alpha * best[1] + (1 - self.alpha) * tr["t"]
            trail = tr["trail"]
        else:
            R, t, trail = best[0], best[1].copy(), []
        trail.append(t.copy())
        self.t[tid] = dict(R=R, t=t, seen=now, err=best[2], trail=trail[-60:])

    def current(self, now):
        return {tid: tr for tid, tr in self.t.items() if now - tr["seen"] <= HOLD_S}


class World:
    """Chooses the world frame (reference tag or camera) and turns tracker output into world poses for the 3D page."""

    def __init__(self):
        self.ref = None          # (R, t, time) of the reference tag in the camera frame

    def frame(self, tracks, ref_id, now):
        """(Rc, tc, mode, age): camera pose in the world, i.e. X_world = Rc @ X_camera + tc"""
        if ref_id is not None and ref_id in tracks:
            tr = tracks[ref_id]
            self.ref = (tr["R"], tr["t"], tr["seen"])
        elif ref_id is None:
            self.ref = None
        if self.ref is not None and now - self.ref[2] <= REF_HOLD_S:
            R0, t0, seen = self.ref
            return R0.T, -R0.T @ t0, "tag", max(0.0, now - seen)
        return CAM_TO_WORLD, np.zeros(3), "camera", 0.0

    @staticmethod
    def scene(tracks, Rc, tc, now, patterns=None):
        out = []
        for tid, tr in sorted(tracks.items()):
            R = Rc @ tr["R"]
            t = Rc @ tr["t"] + tc
            yaw, pitch, roll = euler_zyx(R)
            out.append(dict(id=tid, name=CAR_NAMES.get(tid, f"tag {tid}"), age=round(now - tr["seen"], 2),
                            R=[round(float(v), 4) for v in R.ravel()], t=[round(float(v), 2) for v in t],
                            dist=round(float(np.linalg.norm(tr["t"])), 1), yaw=round(yaw, 1), pitch=round(pitch, 1), roll=round(roll, 1),
                            tilt=round(math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2])))), 1), err=round(tr["err"], 2),
                            trail=[[round(float(v), 1) for v in Rc @ p + tc] for p in tr["trail"][-40::2]],
                            bits=(patterns or {}).get(tid)))
        return out
