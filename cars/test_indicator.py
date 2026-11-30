"""Tests for the status LED / buzzer logic with fake pins (no hardware). Run: python test_indicator.py"""
import indicator as I


class Fake:
    def __init__(self):
        self.rgb, self.hz, self.log = (0, 0, 0), 0, []

    def led(self, rgb):
        self.rgb = tuple(rgb)

    def tone(self, hz):
        if hz != self.hz:
            self.log.append(hz)
        self.hz = hz

    def close(self):
        pass


def status(**kw):
    st = dict(drive_ok=True, armed=False, lost=False, tags=None, sys={})
    st.update(kw)
    return st


def tg(state="idle", enabled=True, **follow):
    f = dict(on=False, scale=1.0, backing=False, gap=None)
    f.update(follow)
    return dict(enabled=enabled, state=state, follow=f)


def test_mode_priorities():
    assert I.mode_for(status()) == "preview"
    assert I.mode_for(status(armed=True)) == "run"
    assert I.mode_for(status(armed=True, lost=True)) == "lost"
    assert I.mode_for(status(drive_ok=False, armed=True)) == "fault"
    assert I.mode_for(status(armed=True, tags=tg("STOP 1.2s"))) == "stop"
    assert I.mode_for(status(armed=True, tags=tg("HALT"))) == "stop"
    assert I.mode_for(status(armed=True, tags=tg("SLOW"))) == "slow"
    assert I.mode_for(status(armed=True, tags=tg(on=True, scale=0.7, gap=0.2))) == "slow"
    assert I.mode_for(status(armed=True, tags=tg(on=True, scale=0.0, gap=0.1))) == "stop"
    assert I.mode_for(status(armed=True, tags=tg(backing=True, on=True, scale=0.0, gap=0.1))) == "backing"
    assert I.mode_for(status(armed=True, tags=tg("STOP 1s", enabled=False))) == "run"       # tags switched off: ignored
    assert I.mode_for(status(sys={"undervolt": True})) == "lowpower"
    assert I.mode_for(status(armed=True, sys={"undervolt": True})) == "run"                  # driving: colour says what the car does


def make():
    fk = Fake()
    return I.Indicator({}, backend=fk, clock=lambda: 0.0), fk


def run(ind, t0, t1, step=0.01):
    t = t0
    while t < t1:
        ind.tick(t)
        t += step


def test_led_colours_and_blink():
    ind, fk = make()
    ind.update(status(), now=0.0)
    ind.tick(0.0)
    assert fk.rgb == I.COLORS["blue"]
    ind.update(status(armed=True), now=1.0)
    ind.tick(1.0)
    assert fk.rgb == I.COLORS["green"]
    ind.update(status(armed=True, lost=True), now=2.0)
    seen = set()
    for k in range(100):                                         # magenta blinks at 2 Hz: both on and off appear in one second
        ind.tick(2.0 + k * 0.01)
        seen.add(fk.rgb)
    assert seen == {I.COLORS["magenta"], I.COLORS["off"]}, seen


def test_beeps_on_arm_and_disarm():
    ind, fk = make()
    ind.update(status(), now=0.0)
    ind.update(status(armed=True), now=1.0)
    run(ind, 1.0, 1.5)
    assert fk.log[:1] == [1500] and 2200 in fk.log and fk.hz == 0
    fk.log.clear()
    ind.update(status(armed=False), now=2.0)
    run(ind, 2.0, 2.5)
    assert fk.log[:1] == [2200] and 1500 in fk.log


def test_entry_beep_is_rate_limited():
    ind, fk = make()
    ind.update(status(armed=True), now=0.0)
    ind.update(status(armed=True, lost=True), now=1.0)           # first time: beep
    run(ind, 1.0, 1.5)
    assert 600 in fk.log
    fk.log.clear()
    ind.update(status(armed=True), now=2.0)
    ind.update(status(armed=True, lost=True), now=2.2)           # flicker 1.2 s later: no second beep
    run(ind, 2.2, 2.8)
    assert 600 not in fk.log
    ind.update(status(armed=True), now=5.0)
    ind.update(status(armed=True, lost=True), now=5.2)           # later again: beep
    run(ind, 5.2, 5.6)
    assert 600 in fk.log


def test_backing_repeats_and_stops():
    ind, fk = make()
    ind.update(status(armed=True), now=0.0)
    run(ind, 0.0, 0.1)
    fk.log.clear()
    for k in range(200):                                          # 2 s of reversing: the beep repeats every 0.5 s
        t = 1.0 + k * 0.01
        ind.update(status(armed=True, tags=tg(backing=True, on=True, scale=0.0, gap=0.1)), now=t)
        ind.tick(t)
    assert fk.log.count(1800) >= 3, fk.log
    ind.update(status(armed=True), now=3.5)
    run(ind, 3.5, 4.5)
    n = fk.log.count(1800)
    run(ind, 4.5, 5.5)
    assert fk.log.count(1800) == n                                # silent again after the reverse is over
    assert fk.hz == 0


def test_mute_and_disable():
    ind, fk = make()
    ind.update(status(), now=0.0, sound_on=False)
    ind.update(status(armed=True), now=1.0, sound_on=False)
    run(ind, 1.0, 1.5)
    assert fk.log == [] and fk.rgb == I.COLORS["green"]           # LED stays, no sound
    ind.update(status(armed=True), now=2.0, enabled=False)
    ind.tick(2.0)
    assert fk.rgb == I.COLORS["off"]


def test_self_test_runs_through_and_ends():
    ind, fk = make()
    ind.update(status(), now=0.0)
    ind.self_test()
    colors, notes = [], []
    t = 0.0
    while t < 4.0:
        ind.tick(t)
        if fk.rgb not in colors:
            colors.append(fk.rgb)
        t += 0.01
    assert colors[:4] == [I.COLORS[c] for c in ("red", "green", "blue", "white")], colors
    assert [h for h in fk.log if h] == [523, 659, 784, 1047], fk.log
    assert not ind.info()["testing"]
    ind.tick(4.1)
    assert fk.rgb == I.COLORS["blue"] and fk.hz == 0               # back to the status colour (preview)


def test_a_broken_pin_never_raises():
    class Bad(Fake):
        def led(self, rgb):
            raise OSError("pin busy")
    ind = I.Indicator({}, backend=Bad(), clock=lambda: 0.0)
    ind.update(status(armed=True), now=0.0)
    ind.tick(0.1)
    assert "pin busy" in (ind.error or "")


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
