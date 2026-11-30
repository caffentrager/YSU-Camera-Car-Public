#!/usr/bin/env python3
"""Line tracer for car1..3: Pi 4 + CSI camera (picamera2) + L298N, two drive wheels, AprilTag commands (tags.py).

    python3 tracer.py --dry-run      # camera + vision only, motors untouched
    python3 tracer.py --test-motors  # spin each wheel forward/back, lifted off the ground
    python3 tracer.py                # drive
    python3 tracer.py --tags         # drive and obey AprilTags (stop / slow down)
"""
import argparse
import json
import os
import signal
import time
from pathlib import Path

import cv2
import numpy as np

# --- wiring (BCM numbers) ---------------------------------------------------
# Direction pins: IN1/IN2 = right wheel (rev/fwd), IN3/IN4 = left wheel (fwd/rev).
LEFT = dict(fwd=22, rev=23)             # IN3 = fwd, IN4 = rev
RIGHT = dict(fwd=27, rev=17)            # IN2 = fwd, IN1 = rev
LEFT_INVERT = True                      # flip if a wheel spins the wrong way
RIGHT_INVERT = True
# EN_PWM = True : ENA/ENB jumpers removed, speed = hardware PWM on ENA/ENB,
#                 IN pins are plain GPIO. Needs in /boot/firmware/config.txt:
#                 dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
#                 pwm0 = GPIO12 = ENA (right wheel), pwm1 = GPIO13 = ENB (left wheel).
# EN_PWM = False: ENA/ENB jumpers fitted, PWM applied directly on IN1..IN4
#                 (the wiring the ks5023-pi service uses).
EN_PWM = True
EN_CHANNEL = dict(left=1, right=0)
PWM_HZ = 1500
MIN_DRIVE = 0.25                        # L298N + DC motor stalls below this duty
# Status LED + buzzer (indicator.py): RGB LED with its resistors on the module (common cathode -> active_high 1),
# passive buzzer. Pins: 36 / 38 / 40 / 37 on the header; GND for the LED on pin 34, for the buzzer on pin 39.
INDICATOR = dict(r=16, g=20, b=21, buzzer=26, active_high=1)


def load_hw():
    """Per-car wiring overrides from hw.json next to this file (LEFT, RIGHT, EN_CHANNEL), for a car whose
    motors are wired differently from the defaults above. Wheel *direction* stays in params.json (LEFT_INVERT ...)."""
    f = Path(__file__).with_name("hw.json")
    if not f.exists():
        return
    try:
        d = json.loads(f.read_text())
    except ValueError:
        print("ignoring unreadable hw.json, using the default wiring")
        return
    for k in ("LEFT", "RIGHT", "EN_CHANNEL", "INDICATOR"):
        if k in d:
            globals()[k].update({n: int(v) for n, v in d[k].items()})


load_hw()

# --- camera / vision --------------------------------------------------------
W, H = 320, 240                         # lores stream the line tracker reads
CAP_W, CAP_H = 640, 480                 # main stream: AprilTag detection
FPS = 60
EXPOSURE_US = 5000                      # fixed exposure -> less blur, stable threshold
GAIN = 4.0
VFLIP = True                            # camera is mounted upside down (180 deg = both flips)
HFLIP = True
ROI_TOP = H // 2                        # line-search window in lores pixels (320x240), editable live
ROI_BOTTOM = H                          # from the bench page; see roi_rect()
ROI_LEFT = 0
ROI_RIGHT = 0                           # columns ignored at the right edge
NEAR_W, FAR_W = 0.7, 0.3                # near band / far band weight
MIN_AREA = 150                          # min black pixels in a band to trust it
MIN_CONTRAST = 40                       # ROI max-min below this = no line in view

# --- control ----------------------------------------------------------------
BASE_SPEED = 0.45
SLOW_ON_ERROR = 0.5                     # speed *= 1 - SLOW_ON_ERROR*|err|
KP, KI, KD = 0.9, 0.0, 0.12
EDGE_W = 0.4                            # near-band line this wide (fraction of the window) and touching a side edge = sharp corner
CORNER_SLOW = 0.5                       # speed *= 1 - CORNER_SLOW*corner  (corner = 0 straight .. 1 sideways line)
EDGE_HOLD_S = 0.3                       # the pinned side may not flip within this time
_edge = [0, 0.0]                        # [side, hold-until] of the last pinned error
D_FILTER_S = 0.06                       # time constant of the derivative low-pass

# --- advanced tracking (find_line_adv) ----------------------------------------
ADVANCED = True                         # False = the old two-band centroid tracker (find_line_basic)

# --- what the line looks like -----------------------------------------------------------------------------------
# 0 = dark line on a light floor (the old course), 1 = coloured line on a dark / black floor, 2 = bright (white) line
# on a dark floor. Modes 1 and 2 turn the picture into "dark line on white" first (line_image), so everything below
# (tracking, PID, corners, tags) works unchanged.
LINE_MODE = 0
LINE_HUE_DEG = 0.0                      # mode 1: the line's colour as an angle in the camera's U/V plane (LINE_PRESETS)
LINE_HUE_TOL = 40.0                     # degrees either side that still count (softly)
LINE_MIN_CHROMA = 20.0                  # mode 1: colour strength below this is the floor / grey (0..127)
LINE_MIN_Y = 15.0                       # brightness below this is the dark floor (0..255)
LINE_PRESETS = {'red': 106, 'orange': 129, 'yellow': 167, 'green': 240, 'cyan': 286, 'blue': 347, 'magenta': 60}
TOPHAT_K = 48                           # dark things wider than this many px (walls, shadows, horizon) are ignored; keep > line width
LOOKAHEAD = 0.7                         # steer toward the traced path at this fraction of its visible length
INDICATOR_ON = 1                         # status LED and beeps on/off (bench page)
BUZZER_ON = 1                            # 0 = LED only, no sound
VIDEO_FPS = 25                          # bench page only: most pictures per second sent to the page, 0 = no limit (control loop is not affected)
COAST_S = 0.35                          # line vanishes while ahead and centred (a gap): drive on this long before searching
BANDS = 12                              # horizontal slices the line is traced through
SIDE_BANDS = 4                          # a sideways run only counts as "the corner is here" in the nearest slices
THRESH_FRAC = 0.5                        # a pixel is line when its black-hat response is this fraction of the line strength
TRACK_GATE = 0.2                        # next slice's line must lie within this fraction of the width of where it is expected

# --- lost line ---------------------------------------------------------------
LOST_SPIN = 0.5                         # pivot speed when the line is lost
BALANCE = 0.0                           # wheel balance: + speeds up the right wheel, - the left one


class HwPwm:
    """One channel of the SoC PWM block through sysfs (/sys/class/pwm/pwmchip0)."""
    CHIP = Path("/sys/class/pwm/pwmchip0")

    def __init__(self, channel, hz):
        self.channel = channel
        self.dir = self.CHIP / f"pwm{channel}"
        if not self.dir.exists():
            (self.CHIP / "export").write_text(str(channel))
            for _ in range(50):                 # udev may need a moment to fix permissions
                try:
                    (self.dir / "enable").write_text("0")
                    break
                except (FileNotFoundError, PermissionError):
                    time.sleep(0.02)
        self.period = int(1e9 / hz)
        self._write("duty_cycle", 0)
        self._write("period", self.period)
        self._write("duty_cycle", 0)
        self._write("enable", 1)

    def _write(self, name, value):
        (self.dir / name).write_text(str(int(value)))

    def set(self, duty):
        self._write("duty_cycle", max(0.0, min(1.0, duty)) * self.period)

    def close(self):
        self.set(0)
        self._write("enable", 0)
        (self.CHIP / "unexport").write_text(str(self.channel))


class EnMotor:
    """Speed on the EN pin (hardware PWM), direction on two plain IN pins."""

    def __init__(self, pwm, fwd, rev, invert=False):
        from gpiozero import DigitalOutputDevice
        self.fwd = DigitalOutputDevice(fwd)
        self.rev = DigitalOutputDevice(rev)
        self.pwm = HwPwm(pwm, PWM_HZ)
        self.invert = invert

    def set(self, speed):
        speed = max(-1.0, min(1.0, speed))
        if self.invert:
            speed = -speed
        if abs(speed) < 0.02:
            self.pwm.set(0)                     # EN low cuts the output at once
            self.fwd.off()
            self.rev.off()
            return
        on, off = (self.fwd, self.rev) if speed > 0 else (self.rev, self.fwd)
        off.off()
        on.on()
        self.pwm.set(MIN_DRIVE + (1 - MIN_DRIVE) * abs(speed))

    def close(self):
        self.set(0)
        self.pwm.close()
        self.fwd.close()
        self.rev.close()


class InMotor:
    """EN fixed high by its jumper, PWM applied on the two IN pins."""

    def __init__(self, fwd, rev, invert=False):
        from gpiozero import PWMOutputDevice
        self.fwd = PWMOutputDevice(fwd, frequency=PWM_HZ)
        self.rev = PWMOutputDevice(rev, frequency=PWM_HZ)
        self.invert = invert

    def set(self, speed):
        speed = max(-1.0, min(1.0, speed))
        if self.invert:
            speed = -speed
        if abs(speed) < 0.02:
            self.fwd.value = self.rev.value = 0
            return
        duty = MIN_DRIVE + (1 - MIN_DRIVE) * abs(speed)
        # zero the pin that is turning off first so both inputs are never high together
        on, off = (self.fwd, self.rev) if speed > 0 else (self.rev, self.fwd)
        off.value = 0
        on.value = duty

    def close(self):
        self.set(0)
        self.fwd.close()
        self.rev.close()


class Drive:
    def __init__(self):
        if EN_PWM:
            self.left = EnMotor(EN_CHANNEL["left"], **LEFT, invert=LEFT_INVERT)
            self.right = EnMotor(EN_CHANNEL["right"], **RIGHT, invert=RIGHT_INVERT)
        else:
            self.left = InMotor(**LEFT, invert=LEFT_INVERT)
            self.right = InMotor(**RIGHT, invert=RIGHT_INVERT)

    def refresh_invert(self):
        self.left.invert = LEFT_INVERT
        self.right.invert = RIGHT_INVERT

    def set(self, left, right):
        self.left.set(left * (1 - BALANCE))
        self.right.set(right * (1 + BALANCE))

    def stop(self):
        self.set(0, 0)

    def close(self):
        self.left.close()
        self.right.close()


class PID:
    def __init__(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i = 0.0
        self.prev = None
        self.d = 0.0

    def update(self, err, dt):
        self.i = max(-1.0, min(1.0, self.i + err * dt))
        if self.prev is None or dt <= 0:
            self.d = 0.0
        else:                                   # low-pass the derivative: a one-frame err jump of 0.08 at 60 fps
            raw = (err - self.prev) / dt        # is a 5/s spike that used to swing the wheels by +-0.5
            if abs(err - self.prev) > 0.6:      # not motion: the error was pinned/unpinned or the line re-found
                raw = self.d
            self.d += (dt / (D_FILTER_S + dt)) * (raw - self.d)
        self.prev = err
        return self.kp * err + self.ki * self.i + self.kd * self.d


def roi_rect():
    """(y0, y1, x0, x1) of the search window, clamped so it is always at least 20 x 40 px."""
    y0 = max(0, min(H - 20, int(ROI_TOP)))
    y1 = max(y0 + 20, min(H, int(ROI_BOTTOM)))
    x0 = max(0, min(W - 40, int(ROI_LEFT)))
    x1 = max(x0 + 40, min(W, W - int(ROI_RIGHT)))
    return y0, y1, x0, x1


def band_center(binary, y0, y1, x0=0):
    """Normalized x (0 = image centre) of the black-pixel centroid in rows [y0, y1), or None.
    x0 is the column where `binary` starts inside the full image."""
    m = cv2.moments(binary[y0:y1], binaryImage=True)
    if m["m00"] < MIN_AREA:
        return None
    return (m["m10"] / m["m00"] + x0 - W / 2) / (W / 2)


def pick_line(binary):
    """Keep only the blob that is the line. Walls / the horizon are dark too and pull the centroid
    off, so: take the blob with the most pixels in the near (bottom) half, the part right in front
    of the car. With nothing there, take the biggest blob that is not as wide as the whole picture."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    if n <= 2:                                              # background plus at most one blob
        return binary
    h = binary.shape[0]
    near = np.bincount(labels[h // 2:].ravel(), minlength=n)
    near[0] = 0
    if near.max() >= MIN_AREA:
        best = int(near.argmax())
    else:
        area = stats[:, cv2.CC_STAT_AREA].copy()
        area[0] = 0
        area[stats[:, cv2.CC_STAT_WIDTH] > 0.9 * binary.shape[1]] = 0
        if area.max() < MIN_AREA:
            return np.zeros_like(binary)
        best = int(area.argmax())
    return np.where(labels == best, 255, 0).astype(np.uint8)


def band_extent(binary, y0, y1):
    """(first, last) column holding line pixels in rows [y0, y1), or None."""
    cols = np.flatnonzero(binary[y0:y1].any(axis=0))
    return (int(cols[0]), int(cols[-1])) if cols.size else None


def find_line_basic(gray, masks=()):
    """Return (error in [-1, 1] or None, binary ROI, near, far, info). + means line is to the right.

    info = dict(corner=0..1, edge=-1/0/1): corner says how sideways the line lies (slow down for it);
    edge != 0 means the line runs off the picture on that side, so err is pinned to +-1."""
    ry0, ry1, rx0, rx1 = roi_rect()
    roi = cv2.GaussianBlur(gray[ry0:ry1, rx0:rx1], (5, 5), 0)
    if int(roi.max()) - int(roi.min()) < MIN_CONTRAST:
        return None, np.zeros_like(roi), None, None, dict(corner=0.0, edge=0)
    _, binary = cv2.threshold(roi, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, k)
    binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, k)
    for x0, y0, x1, y1 in masks:
        binary[max(0, int(y0) - ry0):max(0, int(y1) + 1 - ry0), max(0, int(x0) - rx0):max(0, int(x1) + 1 - rx0)] = 0
    binary = pick_line(binary)

    h = binary.shape[0]
    near = band_center(binary, h // 2, h, rx0)
    far = band_center(binary, 0, h // 2, rx0)
    if near is None and far is None:
        err = None
    elif near is None:
        err = far
    elif far is None:
        err = near
    else:
        err = NEAR_W * near + FAR_W * far

    info = dict(corner=0.0, edge=0)
    if err is not None:
        # only the near band counts: a sideways line far ahead must not start the turn early
        # (that is exactly how a corner gets cut); it counts once the corner is at the car
        ext = band_extent(binary, h // 2, h) if near is not None else None
        if ext:
            bw = binary.shape[1]
            frac = (ext[1] - ext[0] + 1) / bw
            info["corner"] = min(1.0, max(0.0, (frac - 0.25) / 0.5))
            hit_l, hit_r = ext[0] <= 1, ext[1] >= bw - 2
            want = 0
            if frac >= EDGE_W and hit_l != hit_r:       # wide and leaving the picture on one side
                want = 1 if hit_r else -1
                if want * near <= 0:                    # the blob's centre must lie on that side too
                    want = 0
            now = time.monotonic()
            if want:
                if _edge[0] and want != _edge[0] and now < _edge[1]:
                    want = _edge[0]                     # opposite call inside the hold time: keep turning the same way
                else:
                    _edge[0], _edge[1] = want, now + EDGE_HOLD_S
            if want:
                err = float(want)
                info["edge"] = want
        if near is not None and far is not None:
            info["corner"] = max(info["corner"], min(1.0, abs(far - near) / 0.6))
    return err, binary, near, far, info


# ============================================================================
# Advanced tracker. The basic one averages two blob centroids; this one
#   1. flattens the lighting with a black top-hat, so only dark things *narrower* than TOPHAT_K
#      survive (a wall, a shadow edge or the horizon is wider and vanishes) -- no global threshold;
#   2. walks up the picture slice by slice, following the line from the car outward and, in every
#      slice, taking the dark run nearest to where the line was expected (so a second dark stripe,
#      a sign's black area or a gap never steals the track);
#   3. fits x(s) = a + b s + c s^2 through the points: lateral offset a, heading b, curvature c;
#   4. steers at the point of that curve LOOKAHEAD of the way up the visible line, and slows for the
#      bend (c) and the heading before the corner arrives instead of after;
#   5. keeps driving straight through a short gap and only searches when the line really left.
# x and s share one unit (half the picture width), so b is a true tangent in the image plane.
# ============================================================================
_trk = dict(ok=False, seen=0.0, err=0.0, a=0.0, b=0.0, side=0, w=None)
_kernels = {}


def reset_tracking():
    _edge[0], _edge[1] = 0, 0.0
    _trk.update(ok=False, seen=0.0, err=0.0, a=0.0, b=0.0, side=0, w=None)


def _hold_side(want, now):
    """Edge side with hysteresis: the pinned side may not flip inside EDGE_HOLD_S."""
    if _edge[0] and want != _edge[0] and now < _edge[1]:
        return _edge[0]
    _edge[0], _edge[1] = want, now + EDGE_HOLD_S
    return want


def _runs(on):
    """[(start, end)) of the True stretches of a 1-D bool array, 2 px or wider."""
    e = np.diff(np.concatenate(([0], on.astype(np.int8), [0])))
    return [(int(s), int(t)) for s, t in zip(np.flatnonzero(e == 1), np.flatnonzero(e == -1)) if t - s >= 2]


def dark_map(roi):
    """Half-resolution black top-hat of the ROI: bright where something dark and thin sits on light."""
    small = cv2.GaussianBlur(cv2.resize(roi, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA), (3, 3), 0)
    k = max(3, int(TOPHAT_K) // 2 | 1)
    if k not in _kernels:
        _kernels[k] = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
    return cv2.morphologyEx(small, cv2.MORPH_BLACKHAT, _kernels[k])


def _probe_straight(mask, rows, i, xp, wmax):
    """Does a line-width run lie above band i near column xp (within the next 3 bands)? True = the line carries on past the bar."""
    ww = mask.shape[1]
    for j in range(i + 1, min(BANDS, i + 4)):
        y0, y1 = rows[j + 1], rows[j]
        if y1 <= y0:
            continue
        cnt = mask[y0:y1].sum(0, dtype=np.int32)
        for s, t in _runs(cnt >= max(1, (y1 - y0) // 2)):
            if t - s <= wmax and s - 0.12 * ww <= xp <= t + 0.12 * ww:
                return True
    return False


def trace_line(d, mask, pred=None, width=None):
    """Follow the line up through `mask` (half-res). Returns (points, sideways, cut, junction) or None.

    points   [(x, y, width)] bottom to top, pixel coordinates in `mask`
    sideways -1/+1: a run lying across the picture in the nearest slices (corner at the car), end
             point = the far end of that run; 0 otherwise
    cut      row (in mask) where the trace was cut short by a wide run *far* ahead, else None
    junction dict(row, left, right, straight) of a bar with arms (a crossing: the tracer just follows the line straight through), or None; points may be empty if only a bar is seen
    pred     (x at the bottom edge, dx/dy going up) of the previous frame, or None
    width    line width (mask px) from earlier frames, or None: before the first point a run much wider
             than the line is a patch or shadow, not the line (unless it is the crossing bar of a corner)"""
    hh, ww = mask.shape
    rows = np.linspace(hh, 0, BANDS + 1).astype(int)
    pts, sideways, cut, skipped, slope, w_ref = [], 0, None, 0, 0.0, None
    jn, bar_row = None, None
    wmax = 2.2 * width + 8 if width else 0.3 * ww
    if pred:
        slope = pred[1]
    for i in range(BANDS):
        y0, y1 = rows[i + 1], rows[i]
        if y1 <= y0:
            continue
        ym = 0.5 * (y0 + y1)
        cnt = mask[y0:y1].sum(0, dtype=np.int32)
        runs = _runs(cnt >= max(1, (y1 - y0) // 2))
        if not runs:
            if pts:
                skipped += 1
                if skipped > 1:
                    break
            continue
        if pts:
            xp = pts[-1][0] + slope * (pts[-1][1] - ym)
        elif pred:
            xp = pred[0] + pred[1] * (hh - ym)
        else:
            xp = ww / 2
        if not pts:                                        # only runs that can be the line may start the trace
            if bar_row is None and i < SIDE_BANDS and any(t - s > wmax and s <= 1 and t >= ww - 1 for s, t in runs):
                bar_row = ym                               # the car already stands on a bar that spans the whole picture
            runs = [(s, t) for s, t in runs if t - s <= wmax
                    or (i < SIDE_BANDS and t - s >= EDGE_W * ww and (s <= 1) != (t >= ww - 1))]
            if not runs:
                continue
        dist = [0.0 if s <= xp < t else min(abs(xp - s), abs(xp - t)) for s, t in runs]
        j = int(np.argmin(dist))
        gate = TRACK_GATE * ww if pts else (0.35 * ww if pred else ww)
        if dist[j] > gate:
            if pts:
                skipped += 1
                if skipped > 1:
                    break
            continue
        skipped = 0
        s, t = runs[j]
        width = t - s
        if w_ref is None:
            if i < SIDE_BANDS and width >= EDGE_W * ww and (s <= 1) != (t >= ww - 1):
                side = 1 if t >= ww - 1 else -1            # first thing seen is already a bar leaving on one side
                if jn is None and _probe_straight(mask, rows, i, xp, wmax):
                    jn = dict(row=ym, left=side < 0, right=side > 0, straight=True)   # ... with the line carrying on: a branch
                    continue
                if jn is not None:
                    continue
                sideways = side                            # ... with nothing beyond: a corner, pinned
                lw = 0.06 * ww                             # line width unknown yet: assume a typical one
                pts.append(((t - lw / 2) if sideways > 0 else (s + lw / 2), ym, lw))
                break
        elif width > max(2.2 * w_ref, w_ref + 8):          # a run much wider than the line so far
            px = pts[-1][0]
            ext_l, ext_r = px - s, t - px
            need = 1.5 * w_ref
            arm_l, arm_r = ext_l > need, ext_r > need
            if jn is not None:                             # second slice of a bar already recorded
                pts.append((xp, ym, w_ref))
                continue
            if arm_l or arm_r:
                straight = _probe_straight(mask, rows, i, xp, 2.2 * w_ref + 8)
                if (arm_l and arm_r) or straight:          # a junction: keep tracing straight through the bar
                    jn = dict(row=ym, left=arm_l, right=arm_r, straight=straight)
                    pts.append((xp, ym, w_ref))
                    continue
                if i < SIDE_BANDS:                         # one arm and nothing beyond: the line turns here
                    sideways = 1 if ext_r > ext_l else -1
                    pts.append(((t - w_ref / 2) if sideways > 0 else (s + w_ref / 2), ym, w_ref))
                else:
                    cut = ym
                break
        xs = np.arange(s, t)
        w = d[y0:y1, s:t].sum(0, dtype=np.float64)
        cx = float((xs * w).sum() / w.sum() + 0.5) if w.sum() > 0 else 0.5 * (s + t)
        pts.append((cx, ym, float(width)))
        w_ref = width if w_ref is None else 0.7 * w_ref + 0.3 * width
        if len(pts) >= 3:
            slope = (pts[-1][0] - pts[-3][0]) / (pts[-3][1] - pts[-1][1])
        elif len(pts) == 2:
            slope = (pts[-1][0] - pts[-2][0]) / (pts[-2][1] - pts[-1][1])
    if bar_row is not None and jn is None:
        jn = dict(row=bar_row, left=True, right=True, straight=bool(pts))
    return (pts, sideways, cut, jn) if (pts or jn) else None


def fit_path(s, x):
    """Weighted least squares x(s) = a + b s + c s^2 (nearer points weigh more, one outlier pass).
    Returns (a, b, c). Falls back to a line, then to a constant, when the points can't carry more."""
    s, x = np.asarray(s, float), np.asarray(x, float)
    keep = np.ones(len(s), bool)
    coef = np.zeros(3)
    for _ in range(2):
        ss, xx = s[keep], x[keep]
        span = ss.max() - ss.min() if len(ss) else 0.0
        deg = 2 if len(ss) >= 5 and span >= 0.3 else (1 if len(ss) >= 2 and span > 0.05 else 0)
        sw = np.sqrt(1.0 - 0.5 * ss / max(ss.max(), 1e-6)) if len(ss) else ss
        sol = np.linalg.lstsq(np.vander(ss, deg + 1, increasing=True) * sw[:, None], xx * sw, rcond=None)[0]
        coef = np.zeros(3)
        coef[:deg + 1] = sol
        res = np.abs(x - (coef[0] + coef[1] * s + coef[2] * s * s))
        bad = res > 0.12
        if not bad.any() or keep.sum() - (bad & keep).sum() < 4:
            break
        keep &= ~bad
    return float(coef[0]), float(coef[1]), float(coef[2])


def find_line_adv(gray, masks=()):
    """Same contract as find_line_basic. info adds: heading (b), curv (c), coast, path [(x, s)], target (x, s),
    s_max (visible line length). masks = (x0, y0, x1, y1) boxes in picture (lores) pixels that are ignored,
    e.g. AprilTags: their black squares must not be mistaken for the line."""
    now = time.monotonic()
    ry0, ry1, rx0, rx1 = roi_rect()
    roi = gray[ry0:ry1, rx0:rx1]
    rh, rw = roi.shape
    info = dict(corner=0.0, edge=0, heading=0.0, curv=0.0, coast=False, path=[], target=None,
                s_max=0.0)
    d = dark_map(roi)
    hh, ww = d.shape
    sx, sy = rw / ww, rh / hh
    half = W / 2
    for x0, y0, x1, y1 in masks:                           # blank the masked boxes in the half-res map
        d[max(0, int((y0 - ry0) / sy)):max(0, int((y1 - ry0) / sy) + 1),
          max(0, int((x0 - rx0) / sx)):max(0, int((x1 - rx0) / sx) + 1)] = 0

    result = None
    mask = np.zeros_like(d)
    # Reference "line strength": the response that at least MIN_AREA/4 px (half-res) reach, i.e. the k-th largest value.
    # A percentile would miss a short or thin line (a line under 1% of the picture would leave it on the background).
    k = max(8, int(MIN_AREA / 4))
    peak = float(np.partition(d.ravel(), -k)[-k]) if d.size > k else float(d.max())
    if peak >= MIN_CONTRAST:
        mask = (d > max(0.5 * MIN_CONTRAST, THRESH_FRAC * peak)).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        if mask.sum() >= MIN_AREA / 4:
            pred = None
            if _trk["ok"] and now - _trk["seen"] < 0.5:
                pred = (((_trk["a"] * half + half) - rx0) / sx, _trk["b"])
            result = trace_line(d, mask, pred, _trk["w"])
            if result is None and pred:                    # nothing near the prediction: look anywhere
                result = trace_line(d, mask, None, _trk["w"])
    binary = cv2.resize(mask * 255, (rw, rh), interpolation=cv2.INTER_NEAREST)

    # trace_line also reports crossing bars with arms (result[3]); here they only matter in that the line is
    # followed straight through them. No junction manoeuvres in the cars' code.
    if result is not None and not result[0]:               # only a bar, no line to follow
        result = None

    if result is None:                                     # --- no line this frame
        if _trk["ok"] and now - _trk["seen"] < COAST_S and abs(_trk["err"]) < 0.5 and not _trk["side"]:
            info["coast"], info["corner"] = True, 0.3      # a gap: keep going, fading the last steering out
            fade = 1.0 - (now - _trk["seen"]) / COAST_S
            return _trk["err"] * fade, binary, None, None, info
        _trk["ok"] = False
        return None, binary, None, None, info

    pts, sideways, cut, _ = result
    px = np.array([[p[0] * sx + rx0 for p in pts], [p[1] * sy for p in pts]])
    xn = (px[0] - half) / half                             # lateral position, 0 = picture centre
    sn = (ry1 - (px[1] + ry0)) / half                      # distance ahead of the ROI's bottom edge
    sn = np.maximum(sn, 0.0)
    a, b, c = fit_path(sn, xn)
    s_max = float(sn.max())

    bend = abs(c) * s_max ** 2
    corner = max(min(1.0, bend / 0.35), min(1.0, abs(b) / 1.5))
    if cut is not None:                                    # a crossing bar ahead: slow before it, steer only when it's here
        s_cut = (ry1 - (cut * sy + ry0)) / half
        corner = max(corner, 0.7 * max(0.0, 1.0 - s_cut / 0.6))
    xs = lambda s: a + b * s + c * s * s

    if sideways:
        want = _hold_side(sideways, now)
        err, corner = float(want), 1.0
        info["edge"] = want
        s_t = s_max
    else:
        s_t = max(min(0.08, s_max), min(s_max, LOOKAHEAD * s_max * (1.0 - 0.4 * corner)))
        err = float(np.clip(xs(s_t), -1.0, 1.0))
    near = float(np.clip(xs(min(0.15, s_max)), -1, 1))
    far = float(np.clip(xs(s_max), -1, 1)) if s_max > 0.4 else None
    info.update(corner=corner, s_max=s_max, heading=b, curv=c, target=(err if sideways else xs(s_t), s_t),
                path=[(float(xs(s)), float(s)) for s in np.linspace(0, s_max, 14)])
    if not sideways:                                        # remember how wide the line looks (mask px)
        lw = float(np.median([p[2] for p in pts]))
        _trk["w"] = lw if _trk["w"] is None else 0.9 * _trk["w"] + 0.1 * lw
    _trk.update(ok=True, seen=now, err=err, a=float(np.clip(a, -2, 2)), b=float(np.clip(b, -6, 6)), side=sideways)
    return err, binary, near, far, info


def find_line(gray, masks=()):
    """Tracker entry point: advanced (curve fit + lookahead + gap recovery) or the old two-band one.
    masks = boxes (x0, y0, x1, y1) in picture pixels to ignore (AprilTags)."""
    if ADVANCED:
        return find_line_adv(gray, masks)
    err, binary, near, far, info = find_line_basic(gray, masks)
    info.update(s_max=0.0, heading=0.0, curv=0.0)
    return err, binary, near, far, info


def control_step(err, last_err, pid, dt, speed_scale=1.0, corner=0.0):
    """One control tick -> (left, right, last_err). err None means line lost.

    speed_scale scales the forward speed only (steering keeps its full authority)."""
    pid.kp, pid.ki, pid.kd = KP, KI, KD
    if err is None:
        # line lost: keep turning toward where it was last seen
        pid.prev = None
        spin = LOST_SPIN if last_err >= 0 else -LOST_SPIN
        return spin, -spin, last_err
    u = pid.update(err, dt)
    speed = BASE_SPEED * speed_scale * (1 - SLOW_ON_ERROR * min(1.0, abs(err))) * (1 - CORNER_SLOW * corner)
    return speed + u, speed - u, err


TUNABLE = ["LINE_MODE", "LINE_HUE_DEG", "LINE_HUE_TOL", "LINE_MIN_CHROMA", "LINE_MIN_Y",
           "KP", "KI", "KD", "BASE_SPEED", "SLOW_ON_ERROR", "LOST_SPIN",
           "NEAR_W", "MIN_AREA", "MIN_CONTRAST", "EXPOSURE_US", "GAIN",
           "BALANCE", "LEFT_INVERT", "RIGHT_INVERT", "VFLIP", "HFLIP",
           "ROI_TOP", "ROI_BOTTOM", "ROI_LEFT", "ROI_RIGHT", "EDGE_W", "CORNER_SLOW",
           "ADVANCED", "TOPHAT_K", "LOOKAHEAD", "COAST_S", "VIDEO_FPS", "INDICATOR_ON", "BUZZER_ON"]
PARAMS_FILE = Path(__file__).with_name("params.json")


def get_params():
    return {k: globals()[k] for k in TUNABLE}


def apply_params(d):
    global FAR_W
    for k in TUNABLE:
        if k in d:
            globals()[k] = type(globals()[k])(d[k])
    FAR_W = 1.0 - NEAR_W


def load_params():
    if PARAMS_FILE.exists():
        try:
            apply_params(json.loads(PARAMS_FILE.read_text()))
        except ValueError:      # e.g. power was cut while the file was being written
            print(f"ignoring unreadable {PARAMS_FILE.name}, using defaults")


def save_params():
    tmp = PARAMS_FILE.with_suffix(".tmp")
    with open(tmp, "w") as f:
        json.dump(get_params(), f, indent=2)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, PARAMS_FILE)    # all-or-nothing, a power cut can't leave a half-written file


def open_camera():
    from libcamera import Transform
    from picamera2 import Picamera2
    cam = Picamera2()
    cfg = cam.create_video_configuration(
        main={"size": (CAP_W, CAP_H), "format": "YUV420"},
        lores={"size": (W, H), "format": "YUV420"},
        raw={"size": (640, 480)},
        transform=Transform(vflip=VFLIP, hflip=HFLIP),
        controls={
            "FrameDurationLimits": (int(1e6 / FPS), int(1e6 / FPS)),
            "AeEnable": False,
            "ExposureTime": EXPOSURE_US,
            "AnalogueGain": GAIN,
        },
        buffer_count=4,
    )
    cam.configure(cfg)
    cam.start()
    return cam


def line_image(yuv):
    """lores YUV420 array (H*3/2 rows) -> the picture the tracker reads, 8 bit, dark line on a light floor.
    LINE_MODE 0 returns the Y plane as it is. Modes 1 / 2 score every pixel by how much it looks like the line and
    return 255 - score, so a coloured (or white) line on a black floor comes out as a dark line on white."""
    y = yuv[:H]
    if LINE_MODE == 0:
        return y
    yf = y.astype(np.float32)
    lo = max(LINE_MIN_Y, 1.0)
    if LINE_MODE == 2:                                          # bright line: brighter than the floor
        score = np.clip((yf - lo) / max(255.0 - lo, 1.0) * 2.0, 0, 1)
    else:                                                       # coloured line: right colour, strong enough, not black
        u = yuv[H:H + H // 4].reshape(H // 2, W // 2).astype(np.float32) - 128.0
        v = yuv[H + H // 4:H + H // 2].reshape(H // 2, W // 2).astype(np.float32) - 128.0
        chroma = np.hypot(u, v)
        d = np.abs((np.degrees(np.arctan2(v, u)) - LINE_HUE_DEG + 180.0) % 360.0 - 180.0)
        w_hue = np.clip(1.0 - d / max(LINE_HUE_TOL, 1.0), 0, 1)
        w_col = np.clip((chroma - LINE_MIN_CHROMA) / max(LINE_MIN_CHROMA, 1.0), 0, 1)
        score = cv2.resize(w_hue * w_col, (W, H), interpolation=cv2.INTER_LINEAR)
        score *= np.clip((yf - lo) / lo, 0, 1)
    return (255.0 * (1.0 - score)).astype(np.uint8)


def grab_gray(cam):
    return line_image(cam.capture_array("lores"))


def grab_main(cam):
    """Raw YUV420 array of the full-size main stream; its top two thirds are the Y plane (tags.py reads that)."""
    return cam.capture_array("main")


def test_motors():
    drive = Drive()
    try:
        for name, m in (("left", drive.left), ("right", drive.right)):
            for s in (0.6, -0.6):
                print(f"{name} {'fwd' if s > 0 else 'rev'}")
                m.set(s)
                time.sleep(1.5)
                m.set(0)
                time.sleep(0.5)
    finally:
        drive.close()


def run(dry_run, debug_path, use_tags=False):
    cam = open_camera()
    drive = None if dry_run else Drive()
    tags = None
    if use_tags:
        from tags import TagSystem
        tags = TagSystem()
        tags.set_enabled(True)
    pid = PID(KP, KI, KD)
    running = True

    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    last_err = 0.0
    prev_t = time.monotonic()
    n, fps_t, last_dbg = 0, prev_t, 0.0
    try:
        while running:
            gray = grab_gray(cam)
            now = time.monotonic()
            dt, prev_t = now - prev_t, now

            err, binary, _, _, info = find_line(gray, tags.masks(now) if tags else ())
            stop_now, speed_scale = False, 1.0
            if tags:
                tags.tick(lambda: grab_main(cam))
                stop_now, speed_scale = tags.command(now)
            left, right, last_err = control_step(err, last_err, pid, dt, speed_scale, info["corner"])
            if stop_now:
                left = right = 0.0
                pid.prev = None

            if drive:
                drive.set(left, right)

            n += 1
            if now - fps_t >= 1.0:
                e = "lost" if err is None else f"{err:+.2f}"
                s = f"  tag={tags.logic.state(now)} {tags.ms:.0f}ms" if tags else ""
                print(f"{n / (now - fps_t):5.1f} fps  err={e}  L={left:+.2f} R={right:+.2f}{s}")
                n, fps_t = 0, now

            if debug_path and now - last_dbg > 1.0:
                last_dbg = now
                vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                ry0, ry1, rx0, rx1 = roi_rect()
                vis[ry0:ry1, rx0:rx1][binary > 0] = (0, 0, 255)
                cv2.rectangle(vis, (rx0, ry0), (rx1 - 1, ry1 - 1), (255, 255, 0), 1)
                cv2.line(vis, (W // 2, ry0), (W // 2, ry1), (0, 255, 0), 1)
                if err is not None:
                    x = int(W / 2 + err * W / 2)
                    cv2.line(vis, (x, ry0), (x, ry1), (255, 0, 0), 2)
                cv2.imwrite(debug_path, vis)
    finally:
        if tags:
            tags.close()
        if drive:
            drive.stop()
            drive.close()
        cam.stop()
        cam.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true", help="vision only, no motor output")
    ap.add_argument("--test-motors", action="store_true")
    ap.add_argument("--debug", metavar="PATH", help="write an annotated frame here once a second")
    ap.add_argument("--tags", action="store_true", help="stop / slow down for AprilTags (tags.py)")
    args = ap.parse_args()
    load_params()   # values tuned and saved from tracer_web.py
    if args.test_motors:
        test_motors()
    else:
        run(args.dry_run, args.debug, args.tags)
