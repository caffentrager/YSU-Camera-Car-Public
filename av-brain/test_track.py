"""Tests + closed-loop simulation for the line tracker (tracer.find_line / control_step).

    python test_track.py          # unit checks, then old-vs-new driving comparison on 4 tracks

The simulation is top-down (no lens perspective): a world bitmap with the line drawn on it is
rotated/cropped into the 320x240 camera view at the car's pose, run through find_line + PID, and the
wheel commands drive a differential-drive model with the L298N dead zone and 2 frames of latency.
"""
import math
import sys
import time
import types

import cv2
import numpy as np

import tracer as T

LINE_W = 14                     # line width in view pixels
VMAX = 220.0                    # px/s at full wheel duty
TRACK = 70.0                    # wheel spacing in px
SIM_HZ = 40
LATENCY = 2                     # frames between seeing and acting


# --- synthetic frames ---------------------------------------------------------------------------
def frame(draw):
    """320x240 white image with dark things drawn by draw(img)."""
    img = np.full((T.H, T.W), 200, np.uint8)
    draw(img)
    return cv2.GaussianBlur(img, (3, 3), 0)


def line(img, pts, w=LINE_W):
    cv2.polylines(img, [np.array(pts, np.int32)], False, 20, w, cv2.LINE_AA)


def run_frames(img, n=1):
    T.reset_tracking()
    out = None
    for _ in range(n):
        out = T.find_line(img)
    return out


# --- unit checks --------------------------------------------------------------------------------
def test_straight_offset_and_heading():
    err, _, near, far, info = run_frames(frame(lambda i: line(i, [(220, 239), (220, 0)])))
    assert 0.3 < err < 0.45, err                      # 220 px = +0.375 of half width
    assert abs(info["heading"]) < 0.05 and abs(info["curv"]) < 0.1, info
    # leaning line: x grows 0.5 px per px going up
    err2, *_, info2 = run_frames(frame(lambda i: line(i, [(160, 239), (160 + 120, 0)])))
    assert info2["heading"] > 0.4, info2              # heading toward +x
    assert err2 > 0.1, err2                           # lookahead sees the line to the right


def test_curve_gives_curvature_and_slows():
    pts = [(160 + 90 * (1 - math.cos(t / 60 * math.pi / 2)) * 1.0, 239 - t * 2) for t in range(0, 120)]
    err, *_, info = run_frames(frame(lambda i: line(i, pts)))
    assert info["curv"] > 0.05 and info["corner"] > 0.2, info
    assert err > 0.03, err


def test_wide_dark_areas_ignored():
    def draw(i):
        i[:70, :] = 25                                # dark wall / horizon band above the ROI
        i[150:190, 0:120] = 30                        # big dark patch at the side (wider than TOPHAT_K)
        line(i, [(170, 239), (170, 100)])
    err, _, _, _, info = run_frames(frame(draw))
    assert err is not None and abs(err - 0.0625) < 0.1, err


def test_shadow_gradient():
    img = frame(lambda i: line(i, [(150, 239), (150, 90)]))
    ramp = np.linspace(1.0, 0.45, T.W, dtype=np.float32)[None, :]
    img = (img.astype(np.float32) * ramp).astype(np.uint8)       # one side of the room is in shadow
    err, *_ = run_frames(img)
    assert err is not None and abs(err + 0.0625) < 0.1, err


def test_picks_line_over_decoy():
    def draw(i):
        line(i, [(150, 239), (150, 110)])
        line(i, [(260, 239), (270, 110)], 8)          # a second, thinner stripe
    T.reset_tracking()
    T._trk.update(ok=True, seen=time.monotonic(), a=-0.06, b=0.0)
    err, *_ = T.find_line(frame(draw))
    assert err is not None and abs(err + 0.06) < 0.12, err        # stays on the tracked one


def test_sideways_bar_pins_error():
    img = frame(lambda i: (line(i, [(160, 239), (160, 205)]), line(i, [(160, 205), (319, 205)])))
    err, _, _, _, info = run_frames(img)
    assert err is not None and err > 0.5 or info["edge"] == 1, (err, info)
    img = frame(lambda i: line(i, [(160, 239), (160, 205), (20, 205)]))
    err, _, _, _, info = run_frames(img)
    assert info["corner"] > 0.2 or info["edge"] == -1, info


def test_gap_is_coasted_then_lost():
    t0 = [100.0]
    T.time = types.SimpleNamespace(monotonic=lambda: t0[0], sleep=time.sleep)
    try:
        T.reset_tracking()
        ok = frame(lambda i: line(i, [(165, 239), (165, 0)]))
        e0, *_ = T.find_line(ok)
        t0[0] += 0.05
        e1, _, _, _, info = T.find_line(frame(lambda i: None))      # blank picture = gap
        assert e1 is not None and info["coast"], (e1, info)
        t0[0] += 1.0
        e2, *_ = T.find_line(frame(lambda i: None))
        assert e2 is None
    finally:
        T.time = time



# --- junctions ----------------------------------------------------------------------------------
def junction_of(draw, n=1):
    T.JX_ON = True
    try:
        return run_frames(frame(draw), n)[4]["junction"]
    finally:
        T.JX_ON = False


def test_junction_cross_t_and_branches():
    cross = junction_of(lambda i: (line(i, [(160, 239), (160, 0)]), line(i, [(0, 190), (319, 190)])))
    assert cross and cross["left"] and cross["right"] and cross["straight"], cross
    t = junction_of(lambda i: (line(i, [(160, 239), (160, 190)]), line(i, [(0, 190), (319, 190)])))
    assert t and t["left"] and t["right"] and not t["straight"], t
    lb = junction_of(lambda i: (line(i, [(160, 239), (160, 0)]), line(i, [(0, 190), (160, 190)])))
    assert lb and lb["left"] and not lb["right"] and lb["straight"], lb
    rb = junction_of(lambda i: (line(i, [(160, 239), (160, 0)]), line(i, [(160, 190), (319, 190)])))
    assert rb and rb["right"] and not rb["left"] and rb["straight"], rb


def test_plain_corner_is_not_a_junction():
    jn = junction_of(lambda i: line(i, [(160, 239), (160, 190), (319, 190)]))
    assert jn is None, jn
    jn = junction_of(lambda i: line(i, [(160, 239), (160, 200), (30, 200)]))
    assert jn is None, jn


def test_short_thin_line_is_not_lost():
    # under 1% of the picture: a percentile reference would sit on the background and call this "no line"
    for w, n in ((5, 45), (4, 30), (4, 20)):
        err, *_ = run_frames(frame(lambda i: line(i, [(170, 239), (170, 239 - n)], w)))
        assert err is not None and abs(err - 0.0625) < 0.1, (w, n, err)
    assert run_frames(frame(lambda i: None))[0] is None                 # a blank picture is still "no line"


def test_junction_distance_and_standing_on_bar():
    far = junction_of(lambda i: (line(i, [(160, 239), (160, 0)]), line(i, [(0, 140), (319, 140)])))
    near = junction_of(lambda i: (line(i, [(160, 239), (160, 0)]), line(i, [(0, 220), (319, 220)])))
    assert far and near and far["s"] > near["s"] + 0.3, (far, near)
    on = junction_of(lambda i: (line(i, [(160, 239), (160, 0)]), line(i, [(0, 232), (319, 232)])))
    assert on and on["s"] < 0.15 and on["left"] and on["right"], on


def test_junction_does_not_move_the_error():
    err, *_ = run_frames(frame(lambda i: (line(i, [(190, 239), (190, 0)]), line(i, [(0, 190), (319, 190)]))))
    assert err is not None and abs(err - 0.19) < 0.08, err           # still follows the stem through the bar


def test_red_marker_bar_is_a_junction_and_not_the_line():
    uv_u = np.full((T.H // 2, T.W // 2), 128, np.uint8)
    uv_v = np.full((T.H // 2, T.W // 2), 128, np.uint8)
    uv_u[100:107, :], uv_v[100:107, :] = 100, 200            # red band across the whole width, y = 200..213
    img = frame(lambda i: (line(i, [(160, 239), (160, 0)]), cv2.rectangle(i, (0, 200), (319, 213), 20, -1)))
    T.JX_ON, T.JX_COLOR = True, True
    try:
        T.reset_tracking()
        err, _, _, _, info = T.find_line(img, (uv_u, uv_v))
        jn = info["junction"]
        assert jn and jn["red"] and 0.1 < jn["s"] < 0.4, jn
        assert err is not None and abs(err) < 0.1 and info["edge"] == 0, (err, info["edge"])
        assert T.find_line(img)[4]["junction"] is not None            # without colour planes the dark bar still shows geometrically
    finally:
        T.JX_ON = False


def test_junction_machine_follows_arms_and_falls_back():
    T.JX_ON, T.JX_DEFAULT, T.JX_FWD_S = True, 2, 0.0
    try:
        j = T.Junction()
        arms = dict(left=True, straight=False, right=True)
        assert j.choose(arms, 1) == 1 and j.choose(arms, 0) == -1          # T: straight missing -> left (JX_T_DIR)
        assert j.choose(dict(left=False, straight=False, right=True), -1) == 1
        assert j.choose(dict(left=True, straight=True, right=False), 1) == 0
        info = dict(junction=dict(s=0.1, **arms, red=False), s_max=0.5, heading=0.0, corner=0.0)
        now = 10.0
        assert [j.update(info, 0.0, now + k * 0.02) for k in range(2)] == [None, None]   # not confirmed yet
        out = j.update(info, 0.0, now + 0.06)
        assert j.state == "go" and j.dir == -1 and j.scale < 1.0 and out is None, (j.state, j.dir)
        info["junction"]["s"] = 0.02                                       # bar reached the wheels
        out = j.update(info, 0.0, now + 0.1)
        assert out is not None and out[0] < 0 < out[1], out                # pivot left: left wheel back
        info = dict(junction=None, s_max=0.6, heading=0.1, corner=0.0)
        t = now + 0.12
        for _ in range(4):                                                  # the old picture is still centred: not done
            assert j.update(info, 0.02, t) is not None and j.state == "turn", j.state
            t += 0.02
        assert j.update(info, 0.7, t) is not None and j.moved               # the old line swept away
        t += 0.02
        assert j.update(info, 0.05, t) is not None                          # one centred frame is not enough
        t += 0.02
        out = j.update(info, 0.05, t)                                       # two: the new line has arrived
        assert out is None and j.state == "idle", j.state
        assert j.update(dict(junction=dict(s=0.1, **arms, red=False), s_max=0.5, heading=0, corner=0), 0, now + 1.0) is None
        assert j.state == "idle"                                           # cooldown
    finally:
        T.JX_ON, T.JX_FWD_S = False, 0.15


# --- closed loop --------------------------------------------------------------------------------
def make_track(name):
    """Returns (world bitmap, start pose (x, y, psi), polyline for the progress / deviation metrics)."""
    S = 900
    world = np.full((S, S), 200, np.uint8)
    if name == "s_curve":
        ys = np.arange(850, 50, -4)
        pts = np.array([[450 + 120 * math.sin((850 - y) / 130), y] for y in ys])
    elif name == "right_angle":
        pts = np.array([[450, 850], [450, 450], [750, 450]], float)
        pts = np.concatenate([np.linspace(pts[0], pts[1], 120), np.linspace(pts[1], pts[2], 80)])
    elif name == "hairpin":
        R = 70
        t = np.linspace(0, math.pi, 90)
        pts = np.concatenate([np.stack([np.full(100, 450.0), np.linspace(850, 450, 100)], 1),
                              np.stack([450 + R - R * np.cos(t), 450 - R * np.sin(t)], 1)[1:],
                              np.stack([np.full(100, 450.0 + 2 * R), np.linspace(450, 800, 100)], 1)[1:]])
    elif name == "gap":
        pts = np.stack([np.full(300, 450.0), np.linspace(850, 100, 300)], 1)
    else:
        raise ValueError(name)
    poly = pts.astype(np.int32).reshape(-1, 1, 2)
    if name == "gap":
        cv2.polylines(world, [poly[:120]], False, 20, LINE_W, cv2.LINE_AA)
        cv2.polylines(world, [poly[165:]], False, 20, LINE_W, cv2.LINE_AA)     # ~90 px missing
    else:
        cv2.polylines(world, [poly], False, 20, LINE_W, cv2.LINE_AA)
    return world, (pts[0][0] + 12, pts[0][1] + 20, 0.0), pts


def view(world, x, y, psi):
    c, s = math.cos(psi), math.sin(psi)
    # view_x = W/2 + right.(p-c), view_y = H-1 - fwd.(p-c), right = (c, s), fwd = (s, -c)
    M = np.array([[c, s, T.W / 2 - (c * x + s * y)],
                  [-s, c, T.H - 1 + (s * x - c * y)]], np.float32)
    return cv2.warpAffine(world, M, (T.W, T.H), flags=cv2.INTER_LINEAR, borderValue=200)


def duty_speed(cmd):
    cmd = max(-1.0, min(1.0, cmd))
    return 0.0 if abs(cmd) < 0.02 else math.copysign(T.MIN_DRIVE + (1 - T.MIN_DRIVE) * abs(cmd), cmd)


def drive(name, advanced, seconds=40.0, base=None, harsh=False):
    world, (x, y, psi), path = make_track(name)
    T.ADVANCED = advanced
    clock = [1000.0]
    T.time = types.SimpleNamespace(monotonic=lambda: clock[0], sleep=time.sleep)
    T.reset_tracking()
    pid = T.PID(T.KP, T.KI, T.KD)
    saved_speed = T.BASE_SPEED
    if base:
        T.BASE_SPEED = base
    dt = 1.0 / SIM_HZ
    queue = [(0.0, 0.0)] * LATENCY
    last_err, lost, dev, best = 0.0, 0, [], 0
    n = int(seconds * SIM_HZ)
    cpu = 0.0
    try:
        for k in range(n):
            clock[0] += dt
            img = view(world, x, y, psi)
            if harsh:                                    # one side of the room in shadow + a dark patch the line passes near
                img = (img.astype(np.float32) * np.linspace(1.0, 0.5, T.W, dtype=np.float32)[None]).astype(np.uint8)
                img[130:175, 0:90] = 30
            t0 = time.perf_counter()
            err, _, _, _, info = T.find_line(img)
            l, r, last_err = T.control_step(err, last_err, pid, dt, 1.0, info["corner"])
            cpu += time.perf_counter() - t0
            lost += err is None
            queue.append((l, r))
            cl, cr = queue.pop(0)
            sl, sr = duty_speed(cl), duty_speed(cr)
            v, om = VMAX * (sl + sr) / 2, VMAX * (sr - sl) / TRACK
            psi -= om * dt                              # right wheel faster = turn left (psi counter-clockwise < 0)
            x += math.sin(psi) * v * dt
            y -= math.cos(psi) * v * dt
            dd = np.hypot(path[:, 0] - x, path[:, 1] - y)
            j = int(dd.argmin())
            best = max(best, j)
            dev.append(dd[j])
            if best >= 0.97 * (len(path) - 1):     # reached the end: after it there is nothing to follow, don't count the run-off
                break
            if x < 5 or y < 5 or x > 895 or y > 895 or dd[j] > 150:
                break
    finally:
        T.time = time
        T.BASE_SPEED = saved_speed
    progress = best / (len(path) - 1)
    return dict(progress=progress, mean_dev=float(np.mean(dev)), max_dev=float(np.max(dev)),
                lost=lost / max(1, k + 1), ms=1000 * cpu / max(1, k + 1), steps=k + 1)



class FakeSigns:
    def __init__(self, want):
        self.want = want

    def direction(self, now):
        return self.want

    def consume_direction(self):
        self.want = None


def drive_junction(want, kind="cross", seconds=14.0, base=0.45, turn_s=0.5):
    """Stem from the bottom, a bar at y=500. kind: cross (all arms), t (no straight), lbranch / rbranch.
    Returns where the car ended: 'left' / 'right' / 'straight' / 'lost' (and the minimum distance to any line)."""
    S = 900
    world = np.full((S, S), 200, np.uint8)
    top = 100 if kind != "t" else 500
    x0, x1 = {"cross": (100, 800), "t": (100, 800), "lbranch": (100, 450), "rbranch": (450, 800)}[kind]
    cv2.polylines(world, [np.array([[450, 850], [450, top]], np.int32)], False, 20, LINE_W, cv2.LINE_AA)
    cv2.polylines(world, [np.array([[x0, 500], [x1, 500]], np.int32)], False, 20, LINE_W, cv2.LINE_AA)
    x, y, psi = 462.0, 850.0, 0.0
    T.ADVANCED, T.JX_ON, T.JX_FWD_S, T.JX_COLOR, T.JX_TURN_S = True, True, 0.0, False, turn_s
    clock = [1000.0]
    T.time = types.SimpleNamespace(monotonic=lambda: clock[0], sleep=time.sleep)
    T.reset_tracking()
    pid, jx, signs = T.PID(T.KP, T.KI, T.KD), T.Junction(), FakeSigns(want)
    saved = T.BASE_SPEED
    T.BASE_SPEED = base
    dt, queue, last_err, trail = 1.0 / SIM_HZ, [(0.0, 0.0)] * LATENCY, 0.0, []
    try:
        for k in range(int(seconds * SIM_HZ)):
            clock[0] += dt
            err, _, _, _, info = T.find_line(view(world, x, y, psi))
            cmd = jx.update(info, err, clock[0], signs)
            l, r, last_err = T.control_step(err, last_err, pid, dt, jx.scale, info["corner"])
            if cmd:
                l, r = cmd
                pid.prev = None
            queue.append((l, r))
            cl, cr = queue.pop(0)
            sl, sr = duty_speed(cl), duty_speed(cr)
            psi -= VMAX * (sr - sl) / TRACK * dt
            v = VMAX * (sl + sr) / 2
            x += math.sin(psi) * v * dt
            y -= math.cos(psi) * v * dt
            trail.append((x, y))
            if min(x, y) < 5 or max(x, y) > 895:
                break
    finally:
        T.time, T.BASE_SPEED, T.JX_ON, T.JX_FWD_S, T.JX_TURN_S = time, saved, False, 0.15, 1.2
    # which way did it leave the junction: the first position well away from the crossing point (450, 500)
    for x, y in trail:
        if y < 650 and math.hypot(x - 450, y - 500) > 170:
            break
    else:
        return f"stuck({x:.0f},{y:.0f})"
    if abs(x - 450) < 90 and y < 500:
        return "straight"
    if x < 450 and abs(y - 500) < 100:
        return "left"
    if x > 450 and abs(y - 500) < 100:
        return "right"
    return f"other({x:.0f},{y:.0f})"


def test_junction_sim_takes_requested_arm():
    for kind, wants, ts in (("cross", (-1, 0, 1), 1.2), ("cross", (-1, 1), 0.5), ("t", (-1, 1), 1.2),
                            ("lbranch", (-1, 0, 1), 1.2), ("rbranch", (-1, 0, 1), 1.2)):
        for want in wants:
            got = drive_junction(want, kind, turn_s=ts)
            arms = dict(cross={-1: "left", 0: "straight", 1: "right"},
                        t={-1: "left", 1: "right"},
                        lbranch={-1: "left", 0: "straight", 1: "straight"},
                        rbranch={-1: "straight", 0: "straight", 1: "right"})[kind]
            assert got == arms[want], (kind, want, got, arms[want])


def compare():
    print(f"{'track':12s} {'case':14s} {'mode':9s} {'progress':>8s} {'mean dev':>9s} {'max dev':>8s} {'lost%':>6s} {'ms/frame':>9s}")
    for name in ("s_curve", "right_angle", "hairpin", "gap"):
        for case, kw in (("speed 0.45", {}), ("speed 0.8", dict(base=0.8)), ("shadow", dict(harsh=True))):
            for adv in (False, True):
                r = drive(name, adv, **kw)
                print(f"{name:12s} {case:14s} {'advanced' if adv else 'basic':9s} {r['progress']*100:7.0f}% "
                      f"{r['mean_dev']:8.1f}p {r['max_dev']:7.1f}p {r['lost']*100:5.1f}% {r['ms']:9.2f}")
    T.ADVANCED = True


if __name__ == "__main__":
    fails = 0
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    for n, f in tests:
        try:
            f()
            print("ok  ", n)
        except Exception as e:
            fails += 1
            print("FAIL", n, repr(e))
    print(f"{len(tests) - fails} passed" + (f", {fails} FAILED" if fails else ""))
    if "--no-sim" not in sys.argv:
        compare()
    sys.exit(1 if fails else 0)
