#!/usr/bin/env python3
"""Logic tests for signs.SignLogic (no camera, no model):  python3 test_signs.py"""
from signs import Detection, SignLogic


def det(name, h=60, conf=0.9):
    return Detection(name, conf, 100.0, 100.0, h * 0.9, float(h))


def feed(logic, dets, t, n=1, dt=0.1):
    for _ in range(n):
        logic.on_detections(dets, t)
        t += dt
    return t


def test_stop_needs_confirmation():
    lg = SignLogic()
    t = feed(lg, [det("stop")], 0.0, n=2)
    assert lg.command(t) == (False, 1.0)
    t = feed(lg, [det("stop")], t, n=1)
    assert lg.command(t - 0.1)[0] is True


def test_stop_ignores_far_sign():
    lg = SignLogic()
    t = feed(lg, [det("stop", h=20)], 0.0, n=10)
    assert lg.command(t) == (False, 1.0)


def test_stop_hold_then_release_then_cooldown():
    lg = SignLogic()
    feed(lg, [det("stop")], 0.0, n=3, dt=0.1)          # confirmed at t = 0.2
    assert lg.command(1.0)[0] is True
    assert lg.command(2.5)[0] is False                  # 0.2 + 2.0 hold is over
    t = feed(lg, [det("stop")], 2.5, n=5)               # still in view during cooldown
    assert lg.command(t)[0] is False


def test_stop_rearms_only_after_sign_left_view():
    lg = SignLogic()
    feed(lg, [det("stop")], 0.0, n=3)
    t = 10.0                                            # hold and cooldown are long over
    t = feed(lg, [det("stop")], t, n=5)
    assert lg.command(t)[0] is False                    # sign never left -> no second stop
    t = feed(lg, [], t, n=1)
    t = feed(lg, [det("stop")], t, n=3)
    assert lg.command(t - 0.1)[0] is True


def test_single_flicker_does_not_count():
    lg = SignLogic()
    t = 0.0
    for _ in range(6):
        t = feed(lg, [det("stop")], t, n=2)
        t = feed(lg, [], t, n=1)
    assert lg.command(t) == (False, 1.0)


def test_slow_scales_while_in_view_and_holds():
    lg = SignLogic()
    t = feed(lg, [det("speedLimit25")], 0.0, n=3)
    assert lg.command(t) == (False, lg.p["SLOW_SCALE"])
    assert lg.command(t + 0.5)[1] == lg.p["SLOW_SCALE"]  # held for SLOW_HOLD_S after the last sighting
    assert lg.command(t + 2.0)[1] == 1.0


def test_every_speed_limit_class_means_slow():
    for name in ("speedLimit15", "speedLimit30", "speedLimit65"):
        lg = SignLogic()
        t = feed(lg, [det(name)], 0.0, n=3)
        assert lg.command(t)[1] < 1.0, name


def test_other_signs_do_nothing():
    lg = SignLogic()
    t = feed(lg, [det("yield"), det("doNotEnter"), det("pedestrianCrossing")], 0.0, n=10)
    assert lg.command(t) == (False, 1.0)


def test_params_are_typed_and_unknown_ignored():
    lg = SignLogic()
    lg.set_params({"CONFIRM": 2.0, "SLOW_SCALE": "0.3", "NOPE": 1})
    assert lg.p["CONFIRM"] == 2 and isinstance(lg.p["CONFIRM"], int)
    assert lg.p["SLOW_SCALE"] == 0.3 and "NOPE" not in lg.p


def dsign(name, h=60, conf=0.9):
    return Detection(name, conf, 100.0, 100.0, h * 0.9, float(h))


def test_direction_needs_confirmation_and_is_remembered():
    lg = SignLogic()
    t = feed(lg, [dsign("yield")], 0.0, n=2)
    assert lg.direction(t) is None                      # 2 sightings are not enough
    t = feed(lg, [dsign("yield")], t, n=1)
    assert lg.direction(t) == -1                        # yield = left by default
    t = feed(lg, [], t, n=5)                            # sign left the view: still remembered
    assert lg.direction(t) == -1
    assert lg.direction(t + 11.0) is None               # DIR_HOLD_S ran out
    lg.consume_direction()
    assert lg.direction(t) is None


def test_direction_mapping_and_small_signs():
    lg = SignLogic({"DIR_NOENTRY": 3, "DIR_PEDESTRIAN": 0})
    t = feed(lg, [dsign("doNotEnter")], 0.0, n=3)
    assert lg.direction(t) == 1                         # right
    lg2 = SignLogic({"DIR_PEDESTRIAN": 0})
    t = feed(lg2, [dsign("pedestrianCrossing")], 0.0, n=5)
    assert lg2.direction(t) is None                     # mapped to "ignore"
    lg3 = SignLogic()
    t = feed(lg3, [dsign("yield", h=10)], 0.0, n=5)
    assert lg3.direction(t) is None                     # too small = too far away
    lg4 = SignLogic()
    t = feed(lg4, [dsign("yield")], 0.0, n=2)
    t = feed(lg4, [dsign("doNotEnter")], t, n=2)        # meaning changed mid-way: count restarts
    assert lg4.direction(t) is None


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in tests:
        fn()
        print("ok ", fn.__name__)
    print(f"{len(tests)} passed")
