"""Picture sources: a USB webcam, or a synthetic scene so everything can be tried without one (--demo)."""
import math
import sys
import time

import cv2
import numpy as np

import vision


class WebcamSource:
    """USB camera through OpenCV. Asks for MJPG: the uncompressed YUY2 many webcams default to is stuck at ~10 fps at 1280x720."""

    def __init__(self, index=0, size=(1280, 720), fps=30):
        self.index, self.fps_wanted = int(index), float(fps)
        self.cap = None
        self.size = tuple(size)
        self.fmt = "?"
        self.label = f"webcam {self.index}"
        self.open(size)

    def open(self, size):
        backends = [cv2.CAP_DSHOW, cv2.CAP_ANY] if sys.platform == "win32" else [cv2.CAP_ANY]
        cap = None
        for be in backends:
            cap = cv2.VideoCapture(self.index, be)
            if cap.isOpened():
                break
            cap.release()
        if cap is None or not cap.isOpened():
            raise RuntimeError(f"cannot open webcam {self.index} (try --webcam 1, and close other programs that use it)")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))      # the format has to be asked for BEFORE the size
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        cap.set(cv2.CAP_PROP_FPS, self.fps_wanted)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        ok, frame = cap.read()
        if not ok:
            cap.release()
            raise RuntimeError(f"webcam {self.index} gives no picture")
        fcc = int(cap.get(cv2.CAP_PROP_FOURCC) or 0)
        self.fmt = "".join(chr((fcc >> 8 * i) & 255) for i in range(4)).strip("\x00 ") or "?"
        self.size = (frame.shape[1], frame.shape[0])
        self.cap = cap

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError("webcam stopped delivering pictures")
        return frame

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


class DemoSource:
    """A table with the floor tag (id 0) in the middle and three tags moving above it, drawn through the same pinhole model the
    program assumes, so the whole chain (detect -> pose -> 3D) can be run and tested on any PC."""

    label = "demo"
    fmt = "demo"

    def __init__(self, size=(1280, 720), hfov_deg=64.0, tag_cm=6.0):
        self.size, self.tag_cm = tuple(size), float(tag_cm)
        self.K = vision.intrinsics(size[0], size[1], hfov_deg)
        self.t0 = time.time()
        self.tex = {}
        eye = np.array([0.0, -26.0, 52.0])
        f = np.array([0.0, 4.0, 0.0]) - eye
        f /= np.linalg.norm(f)
        right = np.cross(f, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        down = np.cross(f, right)
        self.Rwc, self.eye = np.stack([right, down, f], axis=1), eye       # columns = camera axes in the world

    @staticmethod
    def rot(yaw, pitch, roll):
        y, p, r = map(math.radians, (yaw, pitch, roll))
        Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        return Rz @ Ry @ Rx

    def poses(self, t):
        """[(id, R tag->world, position)] at time t"""
        a = 0.6 * t
        return [
            (0, self.rot(0, 0, 0), np.array([0.0, 0.0, 0.0])),
            (10, self.rot(math.degrees(a) + 90, 0, 0), np.array([15 * math.cos(a), 11 * math.sin(a), 0.0])),
            (11, self.rot(30, 0, 40 * math.sin(1.1 * t)), np.array([-17.0, 10.0, 4.0])),
            (12, self.rot(50 * t, 25, 0), np.array([16.0, 13.0, 9.0 + 3 * math.sin(t)])),
        ]

    def _texture(self, tid):
        if tid not in self.tex:
            m = cv2.aruco.generateImageMarker(vision.dictionary(), tid, 8)
            big = cv2.resize(m, None, fx=20, fy=20, interpolation=cv2.INTER_NEAREST)
            self.tex[tid] = cv2.copyMakeBorder(big, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)     # a white margin of one cell
        return self.tex[tid]

    def project(self, pts_w):
        cam = (np.asarray(pts_w, float) - self.eye) @ self.Rwc            # = Rwc^T (p - eye) for every row
        uv = (cam @ self.K.T)
        return uv[:, :2] / uv[:, 2:3], cam[:, 2]

    def render(self, t):
        w, h = self.size
        img = np.full((h, w, 3), (84, 80, 76), np.uint8)
        for k in range(-60, 61, 10):                                       # a 10 cm grid on the table
            for a, b in (((k, -60, 0), (k, 60, 0)), ((-60, k, 0), (60, k, 0))):
                uv, z = self.project([a, b])
                if (z > 1).all():
                    cv2.line(img, tuple(int(v) for v in uv[0]), tuple(int(v) for v in uv[1]), (96, 92, 88), 1, cv2.LINE_AA)
        order = []
        for tid, R, pos in self.poses(t):
            hs = self.tag_cm * 0.625                                       # texture = 10 cells, a cell is tag_cm / 8
            quad = np.array([[-hs, hs, 0], [hs, hs, 0], [hs, -hs, 0], [-hs, -hs, 0]]) @ R.T + pos
            uv, z = self.project(quad)
            order.append((float(z.mean()), tid, uv))
        for _, tid, uv in sorted(order, reverse=True):
            tex = self._texture(tid)
            n = tex.shape[0]
            M = cv2.getPerspectiveTransform(np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32), uv.astype(np.float32))
            warped = cv2.warpPerspective(cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR), M, (w, h), flags=cv2.INTER_AREA)
            mask = cv2.warpPerspective(np.full((n, n), 255, np.uint8), M, (w, h))
            img[mask > 127] = warped[mask > 127]
        return cv2.GaussianBlur(img, (3, 3), 0)

    def read(self):
        time.sleep(1 / 30)
        return self.render(time.time() - self.t0)

    def close(self):
        pass
