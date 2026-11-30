#!/usr/bin/env python3
"""overhead.py with a USB webcam (no camera needed: cv2.VideoCapture is replaced by a fake that shows a printed car tag).

    python test_webcam.py
"""
import sys
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import overhead


class FakeCapture:
    """1280x720 table with the roof tag of car1 (id 10) lying 200 px right of the middle, a bit turned"""
    opened = 0

    def __init__(self, index, backend=None):
        FakeCapture.opened += 1
        self.ok = index == 0

    def isOpened(self):
        return self.ok

    def set(self, *a):
        return True

    def get(self, prop):
        return 0

    def release(self):
        self.ok = False

    def read(self):
        if not self.ok:
            return False, None
        img = np.full((720, 1280, 3), 90, np.uint8)
        tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, overhead.FAMILY)), 10, 160)
        tag = cv2.copyMakeBorder(tag, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
        M = cv2.getRotationMatrix2D((120, 120), 30, 1.0)
        tag = cv2.warpAffine(cv2.cvtColor(tag, cv2.COLOR_GRAY2BGR), M, (240, 240), borderValue=(90, 90, 90))
        img[240:480, 740:980] = tag
        time.sleep(0.03)
        return True, img


def test_webcam_finds_the_tag_and_its_floor_position():
    cv2.VideoCapture = FakeCapture
    with tempfile.TemporaryDirectory() as d:
        node = overhead.Overhead(None, webcam=0, params_file=overhead.PARAMS_FILE, overrides=dict(height_cm=50.0, tag_cm=6.0, roof_cm=0.0))
        node.params_file = Path(d) / "w.json"
        assert node.params_file.name != "overhead.json" and node.bgr and node.size == (1280, 720)
        threading.Thread(target=node.loop, daemon=True).start()
        for _ in range(100):
            time.sleep(0.1)
            st = node.state()
            if st["tags"]:
                break
        node.running = False
        assert st["error"] is None, st["error"]
        car = next(t for t in st["tags"] if t["id"] == 10)
        assert car["x"] > 5 and abs(car["y"]) < 3, car          # right of the middle, on the middle row
        assert node.floor_jpeg()[0][:2] == b"\xff\xd8"                  # the floor picture works from a colour frame


def test_unavailable_webcam_reports_an_error_instead_of_crashing():
    cv2.VideoCapture = FakeCapture
    node = overhead.Overhead(None, webcam=3, overrides={})
    try:
        node.open_webcam()
    except RuntimeError as e:
        assert "cannot open webcam 3" in str(e)
    else:
        raise AssertionError("should have raised")


def test_wrong_webcam_number_is_reported_and_the_right_one_recovers():
    cv2.VideoCapture = FakeCapture
    with tempfile.TemporaryDirectory() as d:
        node = overhead.Overhead(None, webcam=0, overrides=dict(roof_cm=0.0))
        node.params_file = Path(d) / "w.json"
        threading.Thread(target=node.loop, daemon=True).start()

        def wait(cond):
            for _ in range(100):
                time.sleep(0.1)
                if cond(node.state()):
                    return True
            return False
        assert wait(lambda st: st["tags"])
        node.set_params({"webcam": 3})
        assert wait(lambda st: st["error"] and "cannot open webcam 3" in st["error"]), node.state()["error"]
        node.set_params({"webcam": 0})
        assert wait(lambda st: st["error"] is None and st["tags"] and st["webcam"] == 0)
        node.running = False


if __name__ == "__main__":
    n = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok  ", name)
            n += 1
    print(n, "passed")
