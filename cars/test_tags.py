#!/usr/bin/env python3
"""Tests for tags.py: rear-tag pose (rendered with a known pose, detected, solved) and the follow logic. Run: python test_tags.py"""
import sys
import time

import cv2
import numpy as np

import tags as G

P = dict(G.DEFAULTS)
DICT = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, G.FAMILY))


def render(tag_id, x, z, yaw_deg, pitch_deg=0.0, size=None, height=0.0, f=None):
    """640x480 picture of a tag whose centre is x m right / z m ahead (level frame, `height` m above the optical axis'
    level), on the back of a car heading yaw_deg to the right of ours; the camera is tilted down by pitch_deg."""
    size = size or P["TAG_SIZE_M"]
    f = f or P["FOCAL_PX"]
    h = size / 2
    psi, th = np.radians(yaw_deg), np.radians(pitch_deg)
    u = np.array([np.cos(psi), 0, -np.sin(psi)])        # the tag's right (seen from behind), level frame x right, y down, z ahead
    up = np.array([0, -1.0, 0])
    c0 = np.array([x, -height, z])
    pts = [c0 - h * u + h * up, c0 + h * u + h * up, c0 + h * u - h * up, c0 - h * u - h * up]     # TL TR BR BL
    cs, sn = np.cos(th), np.sin(th)
    cam = [np.array([v[0], v[1] * cs - v[2] * sn, v[1] * sn + v[2] * cs]) for v in pts]         # level -> camera frame
    K = np.array([[f, 0, 320.0], [0, f, 240.0], [0, 0, 1]])
    img = np.array([(K @ v)[:2] / (K @ v)[2] for v in cam], np.float32)
    m = 200
    marker = cv2.aruco.generateImageMarker(DICT, tag_id, m)
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [m, 0], [m, m], [0, m]]), img)
    canvas = np.full((480, 640), 255, np.uint8)
    warped = cv2.warpPerspective(marker, H, (640, 480), flags=cv2.INTER_AREA, borderValue=255)
    mask = cv2.warpPerspective(np.full((m, m), 255, np.uint8), H, (640, 480))
    canvas[mask > 0] = warped[mask > 0]
    return canvas


def pose_of(img, tag_id, p=None):
    det = G.TagDetector().detect(img)
    mine = [t for t in det if t.id == tag_id]
    assert mine, f"tag {tag_id} not detected ({[t.id for t in det]})"
    return G.lead_pose(mine[0], p or P)


def test_pose_straight_behind():
    pose = pose_of(render(10, 0.0, 0.40, 0.0), 10)
    assert abs(pose.z - 0.40) < 0.02 and abs(pose.x) < 0.01, pose
    assert abs(pose.yaw) < 3 and abs(pose.bearing) < 1.5, pose


def test_pose_offset_and_lead_turned():
    for x, z, yaw in ((0.08, 0.35, 20.0), (-0.10, 0.50, -25.0), (0.0, 0.30, 35.0), (0.05, 0.60, -15.0)):
        pose = pose_of(render(11, x, z, yaw), 11)
        assert abs(pose.z - z) < 0.03 * z + 0.01, (x, z, yaw, pose)
        assert abs(pose.x - x) < 0.02, (x, z, yaw, pose)
        assert abs(pose.yaw - yaw) < 7, (x, z, yaw, pose)           # sign: + = the lead points more to the right than we do
        assert (pose.yaw > 0) == (yaw > 0)


def test_pose_with_tilted_camera():
    p = dict(P, CAM_PITCH_DEG=25.0)
    for x, z, yaw in ((0.0, 0.40, 0.0), (0.06, 0.45, 20.0), (-0.05, 0.35, -20.0)):
        # the tag sits 10 cm below the camera so that it stays in view of a camera tilted down by 25 degrees
        pose = pose_of(render(12, x, z, yaw, pitch_deg=25.0, height=-0.10), 12, p)
        assert abs(pose.z - z) < 0.04 * z + 0.01, (x, z, yaw, pose)
        assert abs(pose.yaw - yaw) < 8, (x, z, yaw, pose)
    # a tag well below the axis: the level-frame gap differs from the raw camera z, and only the tilt-aware pose is right
    img = render(12, 0.0, 0.40, 0.0, pitch_deg=25.0, height=-0.20)
    flat = pose_of(img, 12, P)
    right = pose_of(img, 12, p)
    assert abs(right.z - 0.40) < 0.01 and abs(flat.z - 0.40) > 0.03, (flat, right)


def test_distance_accuracy():
    """The gap is the main output: within 3 % (+1 cm) from 15 cm out to 1 m, tag straight behind or turned."""
    for z in (0.15, 0.25, 0.40, 0.70, 1.00):
        for yaw in (0.0, 15.0, -15.0):
            pose = pose_of(render(10, 0.0, z, yaw), 10)
            assert abs(pose.z - z) < 0.03 * z + 0.01, (z, yaw, pose)
            assert abs(pose.range - z) < 0.03 * z + 0.01, (z, yaw, pose)


def test_wrong_focal_length_scales_the_distance():
    """A focal length that is 10 % off gives a 10 % wrong gap: that is why calibrate_focal exists."""
    img = render(10, 0.0, 0.40, 0.0)
    wrong = pose_of(img, 10, dict(P, FOCAL_PX=P["FOCAL_PX"] * 1.1))
    assert abs(wrong.z / 0.40 - 1.1) < 0.03, wrong


def test_calibrate_focal_from_a_known_distance():
    sysm = G.TagSystem()
    try:
        sysm.logic.set_params(dict(ID_LEAD=10, FOCAL_PX=400.0))           # a wrong start value
        sysm.set_enabled(True)
        yuv = np.vstack([render(10, 0.0, 0.50, 0.0), np.full((240, 640), 128, np.uint8)])
        sysm.tick(lambda: yuv)
        for _ in range(100):
            if sysm.pose is not None:
                break
            time.sleep(0.02)
        assert sysm.pose is not None
        f = sysm.calibrate_focal(0.50)
        assert abs(f - P["FOCAL_PX"]) < 0.04 * P["FOCAL_PX"], f
        assert abs(sysm.logic.p["FOCAL_PX"] - f) < 1e-6
    finally:
        sysm.close()


def test_far_tag_is_small_and_ignored():
    img = render(10, 0.0, 2.5, 0.0)
    det = G.TagDetector().detect(img)
    for t in det:
        assert t.side < P["FOLLOW_MIN_SIDE"] + 1


def make_follow(**kw):
    p = dict(G.DEFAULTS, ID_LEAD=10, FOLLOW_ON=1, **kw)
    return p, G.FollowLogic(p)


def pose(z, yaw=0.0):
    return G.Pose(10, 0.0, z, z, 0.0, yaw, 80.0)


def test_follow_off_changes_nothing():
    p, f = make_follow()
    p["FOLLOW_ON"] = 0
    f.update(pose(0.05), 1.0)
    assert f.command(1.0) == (False, 1.0)
    p["FOLLOW_ON"], p["ID_LEAD"] = 1, -1
    assert f.command(1.0) == (False, 1.0)


def test_follow_gap_to_speed():
    p, f = make_follow(FOLLOW_ALPHA=1.0)
    assert f.command(0.0) == (False, 1.0)                               # never saw the lead: drive on
    f.update(pose(0.60), 1.0)
    assert f.command(1.0) == (False, 1.0)                               # far: capped at FOLLOW_MAX
    f.update(pose(0.30), 1.1)
    assert f.command(1.1) == (False, 1.0)                               # at the wanted gap
    f.update(pose(0.20), 1.2)
    stop, sc = f.command(1.2)
    assert not stop and abs(sc - 0.7) < 1e-6, sc                        # 1 + 3 * (0.2 - 0.3)
    f.update(pose(0.10), 1.3)
    assert f.command(1.3) == (True, 0.0)                                # closer than FOLLOW_STOP_M


def test_follow_smoothing_and_yaw():
    p, f = make_follow(FOLLOW_ALPHA=0.5, FOLLOW_YAW_SLOW=0.5)
    f.update(pose(0.30), 1.0)
    f.update(pose(0.20), 1.05)
    assert abs(f.z - 0.25) < 1e-9
    p["FOLLOW_YAW_SLOW"] = 0.5
    f.update(pose(0.25, yaw=45.0), 1.1)
    f.z = 0.30
    _, sc = f.command(1.1)
    assert abs(sc - 0.5) < 1e-6, sc                                     # lead pointing 45 deg away: half speed


def test_follow_lost_lead():
    p, f = make_follow(FOLLOW_ALPHA=1.0)
    f.update(pose(0.22), 1.0)
    held = f.command(1.0)[1]
    f.update(None, 1.3)
    assert f.command(1.3) == (False, held)                              # short loss: hold the last speed
    assert f.command(1.8) == (False, p["FOLLOW_LOST_SCALE"])            # longer: the cautious scale
    f.update(pose(0.30), 2.0)                                           # seen again
    assert f.command(2.0) == (False, 1.0)


def test_back_off_after_stop_until_gap_is_big_enough():
    p, f = make_follow(FOLLOW_ALPHA=1.0, FOLLOW_BACK_ON=1)
    f.update(pose(0.10), 1.0)
    assert f.command(1.0) == (True, 0.0) and f.backing                  # too close: stop, and reverse
    assert f.back_speed() == -p["FOLLOW_BACK_SPEED"]
    f.update(pose(0.15), 1.1)                                           # gap grows, still under FOLLOW_BACK_M (and over STOP_M)
    assert f.command(1.1) == (True, 0.0) and f.backing                  # keeps reversing instead of driving forward
    f.update(pose(0.21), 1.2)
    stop, _ = f.command(1.2)
    assert not stop and not f.backing and f.back_speed() == 0.0         # far enough: reverse over, drive normally


def test_back_off_is_limited_and_cools_down():
    p, f = make_follow(FOLLOW_ALPHA=1.0, FOLLOW_BACK_ON=1)
    f.update(pose(0.10), 1.0)
    f.command(1.0)
    f.update(pose(0.10), 2.05)                                          # the gap did not grow (wall?): FOLLOW_BACK_MAX_S is up
    stop, _ = f.command(2.05)
    assert stop and not f.backing and f.back_speed() == 0.0             # stands still instead
    f.update(pose(0.10), 2.5)
    f.command(2.5)
    assert not f.backing                                                # cooling down: no second go yet
    f.update(pose(0.10), 4.0)
    f.command(4.0)
    assert f.backing                                                    # after FOLLOW_BACK_COOL_S it may try again


def test_back_off_never_blind_and_off_by_default():
    p, f = make_follow(FOLLOW_ALPHA=1.0)                                # FOLLOW_BACK_ON defaults to 0
    f.update(pose(0.10), 1.0)
    assert f.command(1.0) == (True, 0.0) and not f.backing and f.back_speed() == 0.0
    p["FOLLOW_BACK_ON"] = 1
    f.update(pose(0.10), 5.0)
    f.command(5.0)
    assert f.backing
    f.update(None, 5.2)                                                 # tag out of sight for longer than FOLLOW_LOST_S
    stop, scale = f.command(5.8)
    assert not stop and not f.backing and f.back_speed() == 0.0 and scale == p["FOLLOW_LOST_SCALE"]
    p["FOLLOW_BACK_ON"] = 0
    f.update(pose(0.10), 9.0)
    f.command(9.0)
    assert not f.backing                                                # switched off


def test_stop_tag_beats_reversing():
    sysm = G.TagSystem()
    try:
        sysm.logic.set_params(dict(ID_LEAD=10, FOLLOW_ON=1, FOLLOW_BACK_ON=1, FOLLOW_ALPHA=1.0))
        sysm.set_enabled(True)
        sysm.follow.update(pose(0.08), 1.0)
        assert sysm.command(1.0)[0] and sysm.back(1.0) < 0
        near = G.Tag(0, 100, 100, 80.0, ((60, 60), (140, 60), (140, 140), (60, 140)))
        sysm.logic.on_detections([near], 1.0)
        sysm.logic.on_detections([near], 1.1)
        sysm.follow.update(pose(0.08), 1.2)
        assert sysm.command(1.2)[0] and sysm.back(1.2) == 0.0           # a stop tag holds the car, no reversing
    finally:
        sysm.close()


def test_system_combines_commands_and_pose():
    sysm = G.TagSystem()
    try:
        sysm.logic.set_params(dict(ID_LEAD=10, FOLLOW_ON=1, FOLLOW_ALPHA=1.0))
        sysm.set_enabled(True)
        yuv = np.vstack([render(10, 0.0, 0.20, 0.0), np.full((240, 640), 128, np.uint8)])      # Y plane on top, then U/V
        sysm.tick(lambda: yuv)
        for _ in range(100):
            if sysm.pose is not None:
                break
            time.sleep(0.02)
        assert sysm.pose is not None and abs(sysm.pose.z - 0.20) < 0.02, sysm.pose
        stop, scale = sysm.command(time.monotonic())
        assert not stop and 0.6 < scale < 0.8, scale
        st = sysm.status()
        assert st["pose"]["id"] == 10 and st["follow"]["on"], st
    finally:
        sysm.close()


def test_other_tags_still_work_as_commands():
    lg = G.TagLogic()
    near = G.Tag(0, 100, 100, 80.0, ((60, 60), (140, 60), (140, 140), (60, 140)))
    lg.on_detections([near], 1.0)
    lg.on_detections([near], 1.1)
    assert lg.command(1.2)[0], "stop tag (id 0) must still stop the car"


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
    print(f"{len(tests) - failed} passed" + (f", {failed} failed" if failed else ""))
    sys.exit(1 if failed else 0)
