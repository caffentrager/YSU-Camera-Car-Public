"""Tests for wifi.py with a fake nmcli (no network is touched). Run: python test_wifi.py"""
import time

import wifi as W


def test_split_handles_escaped_colons():
    assert W.split_t(r"*:PiCar:64\:E5\:99:1:135 Mbit/s:75:WPA2") == ["*", "PiCar", "64:E5:99", "1", "135 Mbit/s", "75", "WPA2"]
    assert W.split_t(r"a\\b:c") == ["a\\b", "c"]
    assert W.split_t("::") == ["", "", ""]


def test_scan_parsing_merges_and_orders():
    text = "\n".join(["*:PiCar:75:WPA2", " :PiCar:40:WPA2", " :HomeAP:90:WPA2", " :Cafe:55:", " ::30:WPA2", " :Lab:60:WPA2 WPA3"])
    got = W.parse_scan(text, known_ssids={"PiCar", "HomeAP"})
    assert [g["ssid"] for g in got] == ["PiCar", "HomeAP", "Lab", "Cafe"], got           # the active one first, then by signal
    assert got[0]["active"] and got[0]["signal"] == 75 and got[0]["known"]
    assert not got[3]["known"] and got[3]["security"] == "open"
    assert all(g["ssid"] for g in got)                                               # hidden (empty) names are left out


def test_profile_parsing_keeps_only_wifi():
    text = "netplan-wlan0-PiCar:802-11-wireless:yes:70:wlan0\ntailscale0:tun:no:0:tailscale0\nHomeAP:802-11-wireless:yes:100:\nlo:loopback:no:0:lo"
    p = W.parse_profiles(text)
    assert [x["name"] for x in p] == ["netplan-wlan0-PiCar", "HomeAP"]
    assert p[0]["active"] and not p[1]["active"] and p[1]["priority"] == 100


class FakeNm:
    """Just enough of nmcli: remembers which profile is active and what was asked of it."""

    def __init__(self, fail_on=None):
        self.active = "netplan-wlan0-PiCar"
        self.calls = []
        self.stdin = []
        self.fail_on = fail_on
        self.prio = {"netplan-wlan0-PiCar": 70, "HomeAP": 100, "MyLab": 99}
        self.ssid = {"netplan-wlan0-PiCar": "PiCar", "HomeAP": "HomeAP", "MyLab": "MyLab"}

    def __call__(self, cmd, input_text=None, timeout=25):
        self.calls.append(cmd)
        self.stdin.append(input_text)
        c = " ".join(cmd)
        if "con show id" in c:
            return 0, self.ssid[cmd[-1]]
        if cmd[:3] == ["nmcli", "-t", "-f"] and "con" in cmd and "show" in cmd:
            return 0, "\n".join(f"{n}:802-11-wireless:yes:{p}:{'wlan0' if n == self.active else ''}" for n, p in self.prio.items())
        if "dev wifi list" in c:
            return 0, "yes:PiCar:75:135 Mbit/s" if "ACTIVE" in c else "*:PiCar:75:WPA2\n :HomeAP:90:WPA2"
        if "IP4.ADDRESS" in c:
            return 0, "192.168.137.108/24"
        if "con up id" in c:
            if self.fail_on == cmd[-1]:
                return 4, "Error: Connection activation failed"
            self.active = cmd[-1]
            return 0, "ok"
        if "dev wifi connect" in c:
            if self.fail_on == "new":
                return 4, "Error: Secrets were required"
            self.active = cmd[-1]
            self.prio[cmd[-1]] = 0
            self.ssid[cmd[-1]] = cmd[-1]
            return 0, "ok"
        if "con modify" in c:
            self.prio[cmd[cmd.index("id") + 1]] = int(cmd[-1])
            return 0, ""
        return 1, "unknown " + c


def wait(cond, secs=3.0):
    t0 = time.time()
    while time.time() - t0 < secs:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_status_reports_current_network_and_profiles():
    w = W.Wifi(FakeNm(), confirm_s=1, sleep=lambda s: None)
    st = w.status(scan=True)
    assert st["current"]["ssid"] == "PiCar" and st["current"]["signal"] == 75 and st["current"]["ip"] == "192.168.137.108"
    assert [p["name"] for p in st["profiles"]][0] == "HomeAP"                           # highest priority first
    assert any(p["active"] for p in st["profiles"]) and st["scan"][0]["ssid"] == "PiCar"


def test_never_switches_a_driving_car():
    nm = FakeNm()
    w = W.Wifi(nm, confirm_s=1, sleep=lambda s: None)
    ok, text = w.connect(armed=True, profile="HomeAP")
    assert not ok and "ARM" in text
    assert not any("con up" in " ".join(c) for c in nm.calls)


def test_switch_then_confirm_keeps_the_new_network():
    nm = FakeNm()
    w = W.Wifi(nm, confirm_s=2, sleep=lambda s: time.sleep(min(s, 0.05)))
    ok, text = w.connect(profile="HomeAP")
    assert ok and "자동으로 돌아갑니다" in text
    assert wait(lambda: w.pending is not None)
    assert nm.active == "HomeAP" and w.pending["previous"] == "netplan-wlan0-PiCar"
    assert w.connect(profile="MyLab")[0] is False                           # one change at a time
    ok, _ = w.confirm()
    assert ok and w.pending is None
    time.sleep(0.3)
    assert nm.active == "HomeAP"                                                        # stays, the watchdog has nothing to roll back


def test_no_confirmation_rolls_back():
    nm = FakeNm()
    w = W.Wifi(nm, confirm_s=0.4, sleep=lambda s: time.sleep(min(s, 0.05)))
    assert w.connect(profile="HomeAP")[0]
    assert wait(lambda: nm.active == "HomeAP")
    assert wait(lambda: nm.active == "netplan-wlan0-PiCar", 3.0), nm.active          # back by itself
    assert w.pending is None and "돌아왔습니다" in w.message


def test_failed_connect_returns_to_the_old_network():
    nm = FakeNm(fail_on="HomeAP")
    w = W.Wifi(nm, confirm_s=1, sleep=lambda s: None)
    assert w.connect(profile="HomeAP")[0]
    assert wait(lambda: "연결 실패" in w.message)
    assert nm.active == "netplan-wlan0-PiCar" and w.pending is None and not w.busy


def test_new_network_password_goes_on_stdin_not_in_the_command():
    nm = FakeNm()
    w = W.Wifi(nm, confirm_s=2, sleep=lambda s: None)
    assert w.connect(ssid="Expo-5G", password="s3cret-pw")[0]
    assert wait(lambda: w.pending is not None)
    sent = [c for c in nm.calls if "connect" in c][0]
    assert "s3cret-pw" not in " ".join(sent) and "--ask" in sent
    assert "s3cret-pw\n" in nm.stdin
    w.confirm()


def test_unknown_profile_and_prefer():
    nm = FakeNm()
    w = W.Wifi(nm, confirm_s=1, sleep=lambda s: None)
    assert not w.connect(profile="does-not-exist")[0]
    ok, text = w.prefer("netplan-wlan0-PiCar")
    assert ok and nm.prio["netplan-wlan0-PiCar"] == 101                              # one above the highest of the others (HomeAP 100)
    assert not w.prefer("nope")[0]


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
