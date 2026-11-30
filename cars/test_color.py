#!/usr/bin/env python3
"""Tests for the coloured-line-on-black mode (tracer.line_image) and AprilTags on a black floor. Run: python test_color.py"""
import sys

import cv2
import numpy as np

import tags as G
import tracer as T

BGR = {"red": (0, 0, 255), "orange": (0, 128, 255), "yellow": (0, 255, 255), "green": (0, 255, 0),
       "cyan": (255, 255, 0), "blue": (255, 0, 0), "magenta": (255, 0, 255), "white": (255, 255, 255)}


def frame(lines, noise=0.0, gain=1.0):
    """320x240 YUV420 (I420, like the camera's lores stream) of a black floor with vertical lines [(x, colour)]."""
    img = np.zeros((T.H, T.W, 3), np.float32)
    for x, name in lines:
        cv2.line(img, (x, T.H - 1), (x, 0), BGR[name], 14, cv2.LINE_AA)
    img *= gain
    if noise:
        img += np.random.default_rng(1).normal(0, noise, img.shape)
    return cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_BGR2YUV_I420)


def err_of(yuv):
    T.reset_tracking()
    err = None
    for _ in range(4):
        err = T.find_line(T.line_image(yuv))[0]
    return err


def setup(mode, hue=0.0):
    T.LINE_MODE, T.LINE_HUE_DEG = mode, float(hue)
    T.LINE_HUE_TOL, T.LINE_MIN_CHROMA, T.LINE_MIN_Y = 40.0, 20.0, 15.0


def test_mode0_is_the_y_plane():
    setup(0)
    yuv = frame([(170, "red")])
    assert np.array_equal(T.line_image(yuv), yuv[:T.H])


def test_every_preset_colour_is_followed():
    for name, ang in T.LINE_PRESETS.items():
        setup(1, ang)
        err = err_of(frame([(170, name)]))
        assert err is not None and abs(err - 0.0625) < 0.1, (name, err)


def test_other_cars_colour_is_ignored():
    setup(1, T.LINE_PRESETS["red"])
    assert err_of(frame([(170, "blue")])) is None, "a blue line must not be followed by the red car"
    err = err_of(frame([(170, "red"), (60, "blue")]))
    assert err is not None and abs(err - 0.0625) < 0.1, err
    setup(1, T.LINE_PRESETS["blue"])
    err = err_of(frame([(170, "red"), (60, "blue")]))
    assert err is not None and abs(err - (-0.625)) < 0.12, err


def test_dim_and_noisy_lines():
    for name in ("red", "green", "blue"):
        setup(1, T.LINE_PRESETS[name])
        err = err_of(frame([(170, name)], noise=6.0, gain=0.6))
        assert err is not None and abs(err - 0.0625) < 0.12, (name, err)


def test_black_floor_alone_is_no_line():
    setup(1, T.LINE_PRESETS["red"])
    assert err_of(frame([], noise=6.0)) is None


def test_white_line_mode():
    setup(2)
    err = err_of(frame([(170, "white")]))
    assert err is not None and abs(err - 0.0625) < 0.1, err
    assert err_of(frame([])) is None


def test_tag_with_white_margin_on_black_floor():
    """The printed tags keep a white margin (make_tags.py): a tag lying on or standing in front of a black floor reads."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, G.FAMILY))
    img = np.zeros((480, 640), np.uint8)
    m, pad = 150, 38                                    # tag side and white quiet zone (a quarter of the side, like make_tags.py)
    x0, y0 = 300, 200
    img[y0 - pad:y0 + m + pad, x0 - pad:x0 + m + pad] = 255
    img[y0:y0 + m, x0:x0 + m] = cv2.aruco.generateImageMarker(d, 10, m)
    found = G.TagDetector().detect(img)
    assert [t.id for t in found] == [10], found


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
