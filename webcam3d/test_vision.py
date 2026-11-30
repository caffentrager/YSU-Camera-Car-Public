#!/usr/bin/env python3
"""Tests for webcam3d (no webcam needed):  python test_vision.py"""
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera
import engine as E
import vision


def _frame(t, size=(1280, 720)):
    src = camera.DemoSource(size)
    return src, src.render(t)


def test_pose_of_a_flat_tag_matches_the_true_position_and_angle():
    src, img = _frame(0.0)
    import cv2
    dets = dict(vision.Detector().detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)))
    assert {0, 10, 11, 12} <= set(dets), sorted(dets)
    for tid, R_true, pos in src.poses(0.0):
        R, t, err = vision.tag_poses(dets[tid], src.K, 6.0)[0]
        # the tag pose in the camera frame, compared with the truth in the same frame
        t_true = src.Rwc.T @ (pos - src.eye)
        R_true_cam = src.Rwc.T @ R_true
        assert np.linalg.norm(t - t_true) < 0.6, (tid, t, t_true)
        assert err < 1.5, (tid, err)
        assert vision.rot_angle(R, R_true_cam) < 5.0 or tid == 11, (tid, vision.rot_angle(R, R_true_cam))


def test_reference_tag_makes_the_table_the_floor():
    src, img = _frame(0.0)
    import cv2
    dets = vision.Detector().detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    tr, now = vision.Tracker(), time.monotonic()
    for tid, c in dets:
        tr.update(tid, vision.tag_poses(c, src.K, 6.0), now)
    tracks = tr.current(now)
    Rc, tc, mode, _ = vision.World().frame(tracks, 0, now)
    assert mode == "tag"
    tags = {t["id"]: t for t in vision.World.scene(tracks, Rc, tc, now)}
    assert np.allclose(tags[0]["t"], [0, 0, 0], atol=0.01) and tags[0]["tilt"] < 0.5          # the reference tag IS the origin
    for tid, R_true, pos in src.poses(0.0):
        assert np.linalg.norm(np.array(tags[tid]["t"]) - pos) < 0.7, (tid, tags[tid]["t"], pos)   # world position = the table position
    assert abs(tags[12]["pitch"] - 25) < 4, tags[12]
    # camera position in the world: where the demo camera really is
    assert np.linalg.norm(tc - src.eye) < 1.5, (tc, src.eye)


def test_a_tilted_card_reports_its_tilt():
    src, img = _frame(1.428)                       # the demo's card 11 is tilted 40 degrees about its x axis here
    import cv2
    dets = vision.Detector().detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    tr, now = vision.Tracker(), time.monotonic()
    for tid, c in dets:
        tr.update(tid, vision.tag_poses(c, src.K, 6.0), now)
    tracks = tr.current(now)
    Rc, tc, _, _ = vision.World().frame(tracks, 0, now)
    tag = next(t for t in vision.World.scene(tracks, Rc, tc, now) if t["id"] == 11)
    assert abs(tag["tilt"] - 40) < 6, tag


def test_without_reference_the_camera_is_the_origin_with_z_up():
    src, img = _frame(0.0)
    import cv2
    dets = vision.Detector().detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    tr, now = vision.Tracker(), time.monotonic()
    for tid, c in dets:
        tr.update(tid, vision.tag_poses(c, src.K, 6.0), now)
    Rc, tc, mode, _ = vision.World().frame(tr.current(now), None, now)
    assert mode == "camera" and np.allclose(tc, 0)
    tag10 = next(t for t in vision.World.scene(tr.current(now), Rc, tc, now) if t["id"] == 10)
    assert tag10["t"][1] > 20 and tag10["t"][2] < 0        # forward is +Y, the table lies below the camera (Z < 0)


def test_tracker_keeps_the_pose_continuous_across_the_flip_ambiguity():
    src, _ = _frame(0.0)
    import cv2
    det, tr = vision.Detector(), vision.Tracker()
    now, jumps, last = time.monotonic(), [], None
    for k in range(60):
        t = k / 15
        gray = cv2.cvtColor(src.render(t), cv2.COLOR_BGR2GRAY)
        for tid, c in det.detect(gray):
            if tid == 12:
                tr.update(tid, vision.tag_poses(c, src.K, 6.0), now + k / 15)
                R = tr.t[12]["R"]
                if last is not None:
                    jumps.append(vision.rot_angle(last, R))
                last = R
    assert max(jumps) < 40, max(jumps)          # a spinning tag turns smoothly, no sudden 90 degree flips


def test_lost_tag_fades_then_disappears():
    tr = vision.Tracker()
    src, img = _frame(0.0)
    import cv2
    c = dict(vision.Detector().detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)))[10]
    tr.update(10, vision.tag_poses(c, src.K, 6.0), 100.0)
    assert 10 in tr.current(100.3) and 10 not in tr.current(101.0)


def test_engine_demo_end_to_end_and_settings():
    with tempfile.TemporaryDirectory() as d:
        eng = E.Engine(demo=True, settings_path=Path(d) / "s.json")
        threading.Thread(target=eng.loop, daemon=True).start()
        st = None
        for _ in range(100):
            time.sleep(0.1)
            st = eng.state()
            if len(st["tags"]) >= 4:
                break
        assert st["error"] is None and {0, 10, 11, 12} <= {t["id"] for t in st["tags"]}, st["error"]
        assert st["world"]["mode"] == "tag" and all(t["bits"] and len(t["bits"]) == 64 for t in st["tags"])
        eng.set_params(dict(ref_id=-1, fov_deg=999, tag_cm=7))
        assert eng.p["ref_id"] is None and eng.p["fov_deg"] == 140 and eng.p["tag_cm"] == 7
        for _ in range(30):
            time.sleep(0.1)
            if eng.state()["world"]["mode"] == "camera":
                break
        assert eng.state()["world"]["mode"] == "camera"
        eng.running = False


def test_stream_picture_is_a_jpeg():
    eng = E.Engine(demo=True)
    eng.viewers = 1
    threading.Thread(target=eng.loop, daemon=True).start()
    for _ in range(60):
        time.sleep(0.1)
        if eng.jpeg:
            break
    eng.running = False
    assert eng.jpeg[:2] == b"\xff\xd8"


class FakeCap:
    """a webcam that only exists as number 0 and shows the demo table"""
    log = []
    demo = None

    def __init__(self, index, backend=None):
        self.ok = index == 0

    def isOpened(self):
        return self.ok

    def set(self, prop, val):
        FakeCap.log.append(prop)
        return True

    def get(self, prop):
        import cv2
        return int(cv2.VideoWriter_fourcc(*"MJPG")) if prop == cv2.CAP_PROP_FOURCC else 0

    def read(self):
        if not self.ok:
            return False, None
        if FakeCap.demo is None:
            FakeCap.demo = camera.DemoSource((640, 360))
        return True, FakeCap.demo.render(0.0)

    def release(self):
        self.ok = False


def test_webcam_asks_for_mjpg_before_the_size_and_reports_the_real_size():
    import cv2
    cv2.VideoCapture = FakeCap
    FakeCap.log.clear()
    src = camera.WebcamSource(0, (1280, 720), 30)
    assert FakeCap.log.index(cv2.CAP_PROP_FOURCC) < FakeCap.log.index(cv2.CAP_PROP_FRAME_WIDTH)
    assert src.fmt == "MJPG" and src.size == (640, 360)          # the camera gave less than asked: the program follows the real size


def test_wrong_webcam_number_is_reported_and_the_right_one_recovers():
    import cv2
    cv2.VideoCapture = FakeCap
    eng = E.Engine(webcam=3)
    threading.Thread(target=eng.loop, daemon=True).start()

    def wait(cond):
        for _ in range(80):
            time.sleep(0.1)
            if cond(eng.state()):
                return True
        return False
    assert wait(lambda st: st["error"] and "cannot open webcam 3" in st["error"]), eng.state()["error"]
    eng.set_params({"webcam": 0})
    assert wait(lambda st: st["error"] is None and {0, 10, 11, 12} <= {t["id"] for t in st["tags"]}), eng.state()["error"]
    assert eng.state()["size"] == [640, 360] and eng.state()["format"] == "MJPG"
    eng.running = False


if __name__ == "__main__":
    n = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok  ", name)
            n += 1
    print(n, "passed")
