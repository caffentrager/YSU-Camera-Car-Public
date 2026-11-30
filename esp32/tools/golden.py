"""Golden test: the C++ tracker (esp32/lib/tracker) against the Python one (cars/tracer.py find_line_adv).

    python esp32/tools/golden.py [--cxx "python -m ziglang c++"]

Builds esp32/tools/golden_main.cpp with the first C++ compiler it finds (or --cxx), feeds both trackers the same
synthetic pictures (the ones of cars/test_track.py plus drives along its tracks) and compares err, heading, curvature,
corner and edge frame by frame. Tracking state (prediction, coasting) is part of the test: each scenario is a sequence.
"""
import argparse
import math
import os
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import types

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CARS = os.path.abspath(os.path.join(HERE, "..", "..", "cars"))
sys.path.insert(0, CARS)
import test_track as TT   # noqa: E402  (synthetic frames and tracks)
import tracer as T        # noqa: E402

W, H = 320, 240
FIELDS = ["has_err", "err", "has_near", "near", "has_far", "far", "corner", "edge", "heading", "curv", "coast",
          "s_max", "target_x", "target_s", "npts"]


def find_cxx(arg):
    if arg:
        return shlex.split(arg)
    for c in ("g++", "clang++", "c++"):
        if shutil.which(c):
            return [c]
    try:
        import ziglang  # noqa: F401
        return [sys.executable, "-m", "ziglang", "c++"]
    except ImportError:
        sys.exit("no C++ compiler found: install g++/clang++ or `pip install ziglang`, or pass --cxx")


def build(cxx, out):
    srcs = [os.path.join(HERE, "golden_main.cpp"), os.path.join(HERE, "..", "lib", "tracker", "tracker.cpp")]
    cmd = cxx + ["-std=c++17", "-O2", "-Wall", "-Wextra", "-o", out] + srcs
    subprocess.run(cmd, check=True)


# --- scenarios: name -> (frames, params, dt) ------------------------------------------------------------------
def still(img, n=1):
    return [img] * n


def scenarios():
    S = {}
    fr = TT.frame
    ln = TT.line
    S["straight_offset"] = ([fr(lambda i: ln(i, [(220, 239), (220, 0)]))] * 3, {})
    S["leaning"] = ([fr(lambda i: ln(i, [(160, 239), (280, 0)]))] * 3, {})
    pts = [(160 + 90 * (1 - math.cos(t / 60 * math.pi / 2)), 239 - t * 2) for t in range(0, 120)]
    S["curve"] = ([fr(lambda i: ln(i, pts))] * 3, {})

    def wide(i):
        i[:70, :] = 25
        i[150:190, 0:120] = 30
        ln(i, [(170, 239), (170, 100)])
    S["wide_dark_areas"] = ([fr(wide)] * 2, {})

    def shadow(i):
        i[:] = (np.linspace(200, 70, W)[None, :]).astype(np.uint8)
        ln(i, [(150, 239), (150, 20)])
    S["shadow_gradient"] = ([fr(shadow)] * 2, {})

    def decoy(i):
        ln(i, [(120, 239), (120, 120)])
        ln(i, [(260, 150), (260, 100)], 10)
    S["decoy"] = ([fr(decoy)] * 2, {})
    S["sideways_bar"] = ([fr(lambda i: ln(i, [(300, 200), (0, 200)], 18))] * 2, {})
    S["right_corner"] = ([fr(lambda i: (ln(i, [(160, 239), (160, 190)]), ln(i, [(160, 190), (319, 190)], 16)))] * 2, {})

    def cross(i):
        ln(i, [(160, 239), (160, 0)])
        ln(i, [(0, 130), (319, 130)], 16)
    S["crossing_bar"] = ([fr(cross)] * 3, {})

    def short(i):
        ln(i, [(160, 239), (160, 200)])
    S["short_line"] = ([fr(short)] * 2, {})
    S["empty"] = ([fr(lambda i: None)] * 2, {})

    # gap: a line, then nothing (coast, then lost), then the line again
    good = fr(lambda i: ln(i, [(170, 239), (170, 0)]))
    blank = fr(lambda i: None)
    S["gap_coast_lost"] = ([good] * 3 + [blank] * 25 + [good] * 3, {}, 1 / 40)

    # noisy pictures (the camera has noise): the same line with gaussian noise and a vignette
    rng = np.random.default_rng(1)
    noisy = []
    for k in range(8):
        base = fr(lambda i: ln(i, [(150 + 3 * k, 239), (170 + 3 * k, 0)])).astype(np.float32)
        base += rng.normal(0, 6, base.shape)
        noisy.append(np.clip(base, 0, 255).astype(np.uint8))
    S["noisy_line"] = (noisy, {}, 1 / 40)

    # bright line on a dark floor, mode 2
    def bright(i):
        i[:] = 25
        cv2.polylines(i, [np.array([(190, 239), (170, 0)], np.int32)], False, 210, 14, cv2.LINE_AA)
    S["mode2_bright_line"] = ([cv2.GaussianBlur(fr_dark(bright), (3, 3), 0)] * 3, {"LINE_MODE": 2})

    S["roi_small"] = ([fr(lambda i: ln(i, [(200, 239), (200, 0)]))] * 2, {"ROI_TOP": 140, "ROI_BOTTOM": 230, "ROI_LEFT": 20,
                                                                            "ROI_RIGHT": 20})
    S["thin_tophat"] = ([fr(lambda i: ln(i, [(180, 239), (180, 0)], 6))] * 2, {"TOPHAT_K": 24})

    # drives: pictures along the tracks of test_track.py, with a lateral offset and noise, as a sequence
    for name in ("s_curve", "right_angle", "hairpin"):
        world, _, path = TT.make_track(name)
        frames = []
        step = 5
        for j in range(0, len(path) - 2 * step, step):
            x, y = path[j]
            dx, dy = path[j + step] - path[j]
            psi = math.atan2(dx, -dy)                  # heading of the segment
            off = 14 * math.sin(j / 9.0)               # wobble
            c, s = math.cos(psi), math.sin(psi)
            frames.append(TT.view(world, x + off * c, y + off * s, psi))
        S["drive_" + name] = (frames, {}, 1 / 30)
    return S


def fr_dark(draw):
    img = np.full((H, W), 25, np.uint8)
    draw(img)
    return img


# --- running ---------------------------------------------------------------------------------------------------------
PY_PARAM = {"LINE_MODE": "LINE_MODE", "ROI_TOP": "ROI_TOP", "ROI_BOTTOM": "ROI_BOTTOM", "ROI_LEFT": "ROI_LEFT",
            "ROI_RIGHT": "ROI_RIGHT", "TOPHAT_K": "TOPHAT_K", "MIN_AREA": "MIN_AREA", "MIN_CONTRAST": "MIN_CONTRAST",
            "THRESH_FRAC": "THRESH_FRAC", "LOOKAHEAD": "LOOKAHEAD", "COAST_S": "COAST_S", "BANDS": "BANDS"}


def run_python(frames, params, dt):
    saved = {k: getattr(T, v) for k, v in PY_PARAM.items()}
    clock = [1000.0]
    old_time = T.time
    T.time = types.SimpleNamespace(monotonic=lambda: clock[0], sleep=old_time.sleep)
    T.ADVANCED = True
    for k, v in params.items():
        setattr(T, PY_PARAM[k], v)
    T.reset_tracking()
    rows = []
    try:
        for img in frames:
            clock[0] += dt
            if T.LINE_MODE:                            # the camera code converts the picture first (line_image)
                img = T.line_image(np.vstack([img, np.full((H // 2, W), 128, np.uint8)]))
            err, _, near, far, info = T.find_line_adv(img)
            t = info["target"]
            rows.append(dict(has_err=err is not None, err=err or 0.0, has_near=near is not None, near=near or 0.0,
                             has_far=far is not None, far=far or 0.0, corner=info["corner"], edge=info["edge"],
                             heading=info["heading"], curv=info["curv"], coast=int(info["coast"]), s_max=info["s_max"],
                             target_x=t[0] if t else 0.0, target_s=t[1] if t else 0.0, npts=0))
    finally:
        T.time = old_time
        for k, v in saved.items():
            setattr(T, k, v)
    return rows


def run_cpp(exe, frames, params, dt):
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
        now = 1000.0
        for img in frames:
            now += dt
            f.write(struct.pack("<f", now))
            f.write(np.ascontiguousarray(img, np.uint8).tobytes())
        path = f.name
    try:
        out = subprocess.run([exe, path] + [f"{k}={v}" for k, v in params.items()], check=True,
                             capture_output=True, text=True).stdout
    finally:
        os.unlink(path)
    rows = []
    for line in out.strip().splitlines():
        v = line.split()
        rows.append({k: float(x) for k, x in zip(FIELDS, v)})
    return rows


TOL = dict(err=0.02, near=0.03, far=0.03, corner=0.05, heading=0.05, curv=0.1, s_max=0.03, target_x=0.03, target_s=0.03)


def compare(name, py, cc):
    bad = []
    worst = {k: 0.0 for k in TOL}
    for n, (a, b) in enumerate(zip(py, cc)):
        for k in ("has_err", "has_near", "has_far", "edge", "coast"):
            if int(a[k]) != int(b[k]):
                bad.append((n, k, a[k], b[k]))
        if a["has_err"] and b["has_err"]:
            for k, tol in TOL.items():
                if k in ("near", "far") and not (a["has_" + k] and b["has_" + k]):
                    continue
                d = abs(a[k] - b[k])
                worst[k] = max(worst[k], d)
                if d > tol:
                    bad.append((n, k, round(a[k], 4), round(b[k], 4)))
    ok = not bad and len(py) == len(cc)
    print(f"{'ok  ' if ok else 'FAIL'} {name:20s} frames={len(py):3d}  worst " +
          " ".join(f"{k}={worst[k]:.3f}" for k in ("err", "heading", "curv", "corner")))
    for b in bad[:6]:
        print("       frame %d %s: python %s  c++ %s" % b)
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cxx", help='C++ compiler command, e.g. "python -m ziglang c++"')
    args = ap.parse_args()
    exe = os.path.join(tempfile.mkdtemp(), "golden.exe" if os.name == "nt" else "golden")
    build(find_cxx(args.cxx), exe)
    ok = True
    for name, spec in scenarios().items():
        frames, params = spec[0], spec[1]
        dt = spec[2] if len(spec) > 2 else 1 / 40
        ok &= compare(name, run_python(frames, params, dt), run_cpp(exe, frames, params, dt))
    print("ALL OK" if ok else "MISMATCHES")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
