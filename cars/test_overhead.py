"""Tests for the overhead camera geometry (overhead.Locator) with synthetic pictures: tags rendered into a pinhole camera at known
places, then found and located again. Run: python test_overhead.py"""
import math

import cv2
import numpy as np

import overhead as O

W, H = 1296, 972
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
DET = cv2.aruco.ArucoDetector(DICT, O.Overhead._det_params())      # the settings the node really uses


def tag_image(tid, marker=80, pad=10):
    m = cv2.aruco.generateImageMarker(DICT, tid, marker)
    img = np.full((marker + 2 * pad, marker + 2 * pad), 255, np.uint8)
    img[pad:pad + marker, pad:pad + marker] = m
    return img


def render(cam, items, floor_gray=70):
    """items = [(id, x, y, z, heading_deg, side_cm)] -> picture. A tag lies flat at height z, its top edge towards `heading`."""
    canvas = np.full((H, W), floor_gray, np.uint8)
    for tid, x, y, z, hd, side in items:
        th = math.radians(hd)
        f = np.array([math.cos(th), math.sin(th)])
        r = np.array([math.sin(th), -math.cos(th)])
        hs = side / 2 * 1.25                                    # the picture includes the white margin (100 px for the 80 px marker)
        c = np.array([x, y])
        quad = [c + f * hs - r * hs, c + f * hs + r * hs, c - f * hs + r * hs, c - f * hs - r * hs]          # TL TR BR BL
        px = np.array([cam.world_to_pixel((q[0], q[1], z)) for q in quad], np.float32)
        src = np.array([[0, 0], [99, 0], [99, 99], [0, 99]], np.float32)
        M = cv2.getPerspectiveTransform(src, px)
        warped = cv2.warpPerspective(tag_image(tid), M, (W, H), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full((100, 100), 255, np.uint8), M, (W, H))
        canvas = np.where(mask > 127, warped, canvas)
    return cv2.GaussianBlur(canvas, (3, 3), 0)


def detect(img):
    corners, ids, _ = DET.detectMarkers(img)
    if ids is None:
        return []
    return [(int(i), c.reshape(4, 2)) for i, c in zip(ids.ravel(), corners)]


def tilted_pose(cx, cy, cz, tilt_x_deg=4.0, tilt_y_deg=-3.0, yaw=12.0):
    """a camera at (cx, cy, cz) looking almost straight down, slightly tilted and turned -> rvec, tvec"""
    R0 = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)
    ax, ay, az = (math.radians(a) for a in (tilt_x_deg, tilt_y_deg, yaw))
    Rx = cv2.Rodrigues(np.array([ax, 0, 0.0]))[0]
    Ry = cv2.Rodrigues(np.array([0, ay, 0.0]))[0]
    Rz = cv2.Rodrigues(np.array([0, 0, az]))[0]
    R = Rx @ Ry @ R0 @ Rz
    t = -R @ np.array([cx, cy, cz])
    return cv2.Rodrigues(R)[0].ravel().tolist(), t.ravel().tolist()


def angdiff(a, b):
    return abs((a - b + 180) % 360 - 180)


def test_straight_down_cars_found_with_roof_height_correction():
    truth = O.Locator((W, H), dict(height_cm=220.0, roof_cm=8.0))
    cars = [(10, 30.0, -20.0, 8.0, 40.0, 6.0), (11, -45.0, 35.0, 8.0, 200.0, 6.0), (12, 70.0, 45.0, 8.0, -90.0, 6.0)]
    found = detect(render(truth, cars))
    assert sorted(i for i, _ in found) == [10, 11, 12], [i for i, _ in found]
    got = {c["id"]: c for c in truth.locate(found)}
    for tid, x, y, z, hd, _ in cars:
        g = got[tid]
        assert math.hypot(g["x"] - x, g["y"] - y) < 0.8, (tid, g, x, y)
        assert angdiff(g["heading"], hd) < 2.0, (tid, g["heading"], hd)
    # without the roof height the far-out car would be placed too far from the middle (parallax): the correction is worth having
    naive = O.Locator((W, H), dict(height_cm=220.0, roof_cm=0.0))
    g = {c["id"]: c for c in naive.locate(found)}[12]
    assert math.hypot(g["x"] - 70, g["y"] - 45) > 1.5, g


def test_pixel_world_round_trip_with_yaw_and_tilt():
    rv, tv = tilted_pose(15, -10, 230)
    loc = O.Locator((W, H), dict(pose=dict(rvec=rv, tvec=tv)))
    for z in (0.0, 8.0, 20.0):
        for xy in ((0, 0), (50, 30), (-80, 55)):
            u, v = loc.world_to_pixel((xy[0], xy[1], z))
            x, y = loc.pixel_to_world((u, v), z)
            assert math.hypot(x - xy[0], y - xy[1]) < 1e-6, (z, xy, x, y)
    assert np.allclose(loc.center, [15, -10, 230], atol=1e-6)


def test_calibration_from_floor_tags_recovers_the_camera_and_places_cars():
    rv, tv = tilted_pose(20, -15, 230)
    truth = O.Locator((W, H), dict(pose=dict(rvec=rv, tvec=tv), roof_cm=8.0))
    floor = {0: (-60, -40), 1: (60, -40), 2: (60, 40), 3: (-60, 40)}
    items = [(i, x, y, 0.0, 90.0, 6.0) for i, (x, y) in floor.items()] + [(10, 10.0, 5.0, 8.0, 135.0, 6.0), (11, -30.0, 20.0, 8.0, 10.0, 6.0)]
    found = detect(render(truth, items))
    assert {0, 1, 2, 3, 10, 11} <= {i for i, _ in found}
    me = O.Locator((W, H), dict(height_cm=200.0, roof_cm=8.0, floor_tags={k: list(v) for k, v in floor.items()}))
    ok, text = me.calibrate(found)
    assert ok and me.calibrated, text
    assert np.linalg.norm(me.center - np.array([20, -15, 230])) < 3.0, me.center
    assert me.err_px < 1.0, me.err_px
    got = {c["id"]: c for c in me.locate(found, ids=O.CAR_IDS)}
    assert set(got) == {10, 11}                                              # the floor tags are not cars
    for tid, x, y, z, hd, _ in items[4:]:
        assert math.hypot(got[tid]["x"] - x, got[tid]["y"] - y) < 1.5, (tid, got[tid], x, y)
        assert angdiff(got[tid]["heading"], hd) < 3.0, (tid, got[tid]["heading"], hd)


def test_calibration_needs_a_floor_tag_but_one_is_enough():
    me = O.Locator((W, H), dict(floor_tags={0: [0, 0], 1: [50, 0]}))
    ok, text = me.calibrate([(7, [[0, 0], [10, 0], [10, 10], [0, 10]])])              # not a reference tag
    assert not ok and "1개 이상" in text
    rv, tv = tilted_pose(20, -15, 230)
    truth = O.Locator((W, H), dict(pose=dict(rvec=rv, tvec=tv), roof_cm=8.0))
    for where in ((0.0, 0.0), (-70.0, -45.0), (20.0, 0.0)):                           # anywhere, not only at the corners of the map
        cars = [(10, 10.0, 5.0, 8.0, 135.0, 8.0), (11, -30.0, 20.0, 8.0, 10.0, 8.0), (12, 60.0, -40.0, 8.0, 200.0, 8.0)]
        found = detect(render(truth, [(0, where[0], where[1], 0.0, 90.0, 8.0)] + cars))
        assert {0, 10, 11, 12} <= {i for i, _ in found}
        me = O.Locator((W, H), dict(height_cm=200.0, roof_cm=8.0, tag_cm=8.0, floor_tags={0: list(where)}))
        ok, text = me.calibrate(found)
        assert ok and "1개만" in text, text
        got = {c["id"]: c for c in me.locate(found, ids=O.CAR_IDS)}
        for tid, x, y, z, hd, _ in cars:
            assert math.hypot(got[tid]["x"] - x, got[tid]["y"] - y) < 3.0, (where, tid, got[tid], x, y)
            assert angdiff(got[tid]["heading"], hd) < 4.0, (where, tid, got[tid]["heading"], hd)


def test_birdseye_puts_a_floor_point_where_the_world_says():
    rv, tv = tilted_pose(10, 5, 210)
    loc = O.Locator((W, H), dict(pose=dict(rvec=rv, tvec=tv), view_cm=[-100, 100, -70, 70]))
    img = np.zeros((H, W), np.uint8)
    u, v = loc.world_to_pixel((30.0, 20.0, 0.0))
    cv2.circle(img, (int(round(u)), int(round(v))), 6, 255, -1)
    out, view = loc.birdseye(img, out_w=800)
    ys, xs = np.nonzero(out > 128)
    s = 800 / 200.0
    ex, ey = (30 - view[0]) * s, (view[3] - 20) * s
    assert out.shape == (int(round(140 * s)), 800), out.shape
    assert abs(xs.mean() - ex) < 2.5 and abs(ys.mean() - ey) < 2.5, (xs.mean(), ys.mean(), ex, ey)


def test_changing_the_picture_size_keeps_the_geometry():
    rv, tv = tilted_pose(15, -10, 230)
    loc = O.Locator((W, H), dict(pose=dict(rvec=rv, tvec=tv)))
    u, v = loc.world_to_pixel((40.0, 25.0, 8.0))
    f0 = loc.p["focal_px"]
    loc.resize((648, 486))                                                   # half the size
    u2, v2 = loc.world_to_pixel((40.0, 25.0, 8.0))
    assert abs(u2 - u / 2) < 1e-6 and abs(v2 - v / 2) < 1e-6, (u, v, u2, v2)
    assert abs(loc.p["focal_px"] - f0 / 2) < 1e-9 and loc.p["size"] == [648, 486]
    assert math.hypot(*np.subtract(loc.pixel_to_world((u2, v2), 8.0), (40.0, 25.0))) < 1e-6
    loc.resize((2592, 1944))
    u3, v3 = loc.world_to_pixel((40.0, 25.0, 8.0))
    assert abs(u3 - u * 2) < 1e-6 and abs(v3 - v * 2) < 1e-6


def test_node_params_for_the_camera_set_the_right_flags():
    node = O.Overhead((W, H), demo=True, params_file="Z:/does/not/exist.json")
    node.save_params = lambda: None
    node.set_params({"exposure_us": 5000, "ae": False})
    assert node.controls_dirty and not node.reopen and node.loc.p["ae"] is False
    node.controls_dirty = False
    node.set_params({"size": [640, 480]})
    assert node.reopen and (node.loc.w, node.loc.h) == (640, 480) and abs(node.loc.p["focal_px"] - 1071.0 * 640 / 1296) < 1e-6
    node.reopen = False
    node.set_params({"hflip": True})
    assert node.reopen and node.loc.p["hflip"] is True
    c = node.camera_controls()
    assert c["AeEnable"] is False and c["ExposureTime"] == 5000 and c["FrameDurationLimits"] == (33333, 33333), c
    node.set_params({"ae": True, "ev": 0.5})
    c = node.camera_controls()
    assert c["AeEnable"] is True and c["ExposureValue"] == 0.5 and "ExposureTime" not in c


def test_default_footprint_and_origin():
    loc = O.Locator((W, H), dict(height_cm=200.0))
    assert np.allclose(loc.pixel_to_world((W / 2, H / 2), 0.0), (0, 0), atol=1e-6)
    x0, x1, y0, y1 = loc.footprint()
    assert abs((x1 - x0) - 2 * 200 * (W / 2) / 1071.0) < 0.5 and y1 > 0 > y0, (x0, x1, y0, y1)        # about 242 x 181 cm from 2 m


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for n, f in tests:
        try:
            f()
            print("ok  ", n)
        except Exception as e:
            failed += 1
            print("FAIL", n, "->", type(e).__name__, e)
    print(f"{len(tests) - failed} passed" + (f", {failed} FAILED" if failed else ""))
    raise SystemExit(1 if failed else 0)
