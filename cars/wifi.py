#!/usr/bin/env python3
"""Wi-Fi of the car: which network it is on, the saved networks, a scan, and a safe way to change the connection.

NetworkManager (nmcli) is what Raspberry Pi OS uses. Reading needs no rights; changing goes through `sudo -n` (the cars' user
may sudo without a password). Changing the network of a car you cannot touch is risky, so every change has a safety net:

    connect()  starts the switch in the background and returns at once (the page's own connection may drop meanwhile);
               the car goes back to the previous network by itself unless confirm() arrives within CONFIRM_S seconds
               (the page calls it once it can reach the car on the new network).
    A car that is driving (armed) is never switched.

Passwords are read from the request body, handed to nmcli on stdin (never on a command line, never written to a file by us).
"""
import re
import subprocess
import threading
import time

CONFIRM_S = 60.0
PREFER_STEP = 1


def split_t(line):
    """One line of `nmcli -t` output -> fields. ':' separates, '\\:' is a literal colon, '\\\\' a backslash."""
    out, cur, i = [], [], 0
    while i < len(line):
        ch = line[i]
        if ch == "\\" and i + 1 < len(line):
            cur.append(line[i + 1])
            i += 2
            continue
        if ch == ":":
            out.append("".join(cur))
            cur = []
        else:
            cur.append(ch)
        i += 1
    out.append("".join(cur))
    return out


def parse_scan(text, known_ssids=()):
    """`nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY,RATE dev wifi list` -> [{ssid, signal, security, active, known}], strongest first."""
    best = {}
    for line in text.splitlines():
        f = split_t(line)
        if len(f) < 4 or not f[1]:
            continue
        item = dict(ssid=f[1], signal=int(f[2] or 0), security=f[3] or "open", active=f[0] == "*", known=f[1] in known_ssids)
        old = best.get(f[1])
        if old is None or item["signal"] > old["signal"] or item["active"]:
            if old and old["active"]:
                item["active"] = True
            best[f[1]] = item
    return sorted(best.values(), key=lambda x: (not x["active"], -x["signal"]))


def parse_profiles(text):
    """`nmcli -t -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,DEVICE con show` -> wifi profiles only."""
    out = []
    for line in text.splitlines():
        f = split_t(line)
        if len(f) >= 5 and f[1] in ("802-11-wireless", "wifi"):
            out.append(dict(name=f[0], autoconnect=f[2] == "yes", priority=int(f[3] or 0), active=bool(f[4])))
    return out


def run(cmd, input_text=None, timeout=25):
    """(returncode, stdout+stderr). Never raises."""
    try:
        p = subprocess.run(cmd, input=input_text, capture_output=True, text=True, timeout=timeout)
        return p.returncode, (p.stdout + p.stderr).strip()
    except Exception as e:
        return 1, f"{type(e).__name__}: {e}"


class Wifi:
    def __init__(self, runner=run, confirm_s=CONFIRM_S, sleep=time.sleep):
        self.run = runner
        self.confirm_s = confirm_s
        self.sleep = sleep
        self.lock = threading.Lock()
        self.pending = None            # {previous, target, deadline} while a change waits for confirm()
        self.message = ""              # what the last change did (shown on the page)
        self.busy = False

    # ---- read ------------------------------------------------------------------
    def summary(self):
        """Cheap: current SSID, signal %, ip. Used for the 10 s status line."""
        rc, out = self.run(["nmcli", "-t", "-f", "ACTIVE,SSID,SIGNAL,RATE", "dev", "wifi", "list", "--rescan", "no"], timeout=6)
        ssid = sig = rate = None
        if rc == 0:
            for line in out.splitlines():
                f = split_t(line)
                if len(f) >= 3 and f[0] == "yes":
                    ssid, sig, rate = f[1], int(f[2] or 0), (f[3] if len(f) > 3 else None)
                    break
        rc, ip = self.run(["nmcli", "-g", "IP4.ADDRESS", "dev", "show", "wlan0"], timeout=6)
        ip = ip.split("|")[0].split("/")[0] if rc == 0 and ip else None
        return dict(ssid=ssid, signal=sig, rate=rate, ip=ip)

    def profiles(self):
        rc, out = self.run(["nmcli", "-t", "-f", "NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,DEVICE", "con", "show"], timeout=8)
        profs = parse_profiles(out) if rc == 0 else []
        for p in profs:
            rc, ssid = self.run(["nmcli", "-g", "802-11-wireless.ssid", "con", "show", "id", p["name"]], timeout=6)
            p["ssid"] = ssid if rc == 0 else None
        return sorted(profs, key=lambda p: (-p["priority"], p["name"]))

    def scan(self, rescan=False):
        profs = self.profiles()
        known = {p["ssid"] for p in profs if p.get("ssid")}
        cmd = ["nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY", "dev", "wifi", "list", "--rescan", "yes" if rescan else "no"]
        rc, out = self.run(cmd, timeout=20 if rescan else 8)
        return parse_scan(out, known) if rc == 0 else []

    def status(self, scan=False, rescan=False):
        s = self.summary()
        profs = self.profiles()
        with self.lock:
            pend = None if not self.pending else dict(self.pending, left=max(0.0, self.pending["deadline"] - time.time()))
        return dict(current=s, profiles=profs, scan=self.scan(rescan) if scan else None, pending=pend, message=self.message, busy=self.busy)

    # ---- change ----------------------------------------------------------------
    def connect(self, armed=False, profile=None, ssid=None, password=None):
        """Start a switch. profile = a saved profile name; or ssid (+ password) for a new network. Returns (ok, text)."""
        if armed:
            return False, "주행(ARM) 중에는 Wi-Fi를 바꿀 수 없습니다. STOP 후에 하세요."
        if self.busy or self.pending:
            return False, "이전 변경이 아직 끝나지 않았습니다. 확인하거나 잠시 기다리세요."
        if not profile and not ssid:
            return False, "연결할 저장된 네트워크나 SSID를 지정하세요."
        cur = self.summary()
        profs = self.profiles()
        previous = next((p["name"] for p in profs if p["active"]), None)
        if profile and profile not in {p["name"] for p in profs}:
            return False, f"저장된 네트워크가 아닙니다: {profile}"
        if previous is None:
            return False, "지금 어떤 Wi-Fi에도 연결돼 있지 않아 안전하게 되돌릴 곳이 없습니다. 먼저 저장된 네트워크로 연결하세요."
        self.busy = True
        self.message = "연결 변경 중…"
        threading.Thread(target=self._switch, args=(previous, profile, ssid, password, cur), daemon=True).start()
        return True, f"{profile or ssid}(으)로 바꾸는 중입니다. {int(self.confirm_s)}초 안에 확인하지 않으면 '{previous}'로 자동으로 돌아갑니다."

    def _switch(self, previous, profile, ssid, password, cur):
        try:
            self.sleep(1.0)                    # let the HTTP answer leave before the radio changes network
            if profile:
                rc, out = self.run(["sudo", "-n", "nmcli", "con", "up", "id", profile], timeout=45)
                target = profile
            else:
                cmd = ["sudo", "-n", "nmcli", "--ask", "dev", "wifi", "connect", ssid]
                rc, out = self.run(cmd, input_text=(password or "") + "\n", timeout=60)
                target = ssid
            if rc != 0:
                self.message = "연결 실패: " + re.sub(r"\s+", " ", out)[:160] + f" → '{previous}' 유지"
                self.run(["sudo", "-n", "nmcli", "con", "up", "id", previous], timeout=45)
                return
            with self.lock:
                self.pending = dict(previous=previous, target=target, deadline=time.time() + self.confirm_s)
            self.message = f"'{target}'에 연결됨. 이 화면에서 '확인'을 누르세요 (아니면 {int(self.confirm_s)}초 뒤 '{previous}'로 복귀)."
        finally:
            self.busy = False
        threading.Thread(target=self._watchdog, daemon=True).start()

    def _watchdog(self):
        while True:
            with self.lock:
                p = self.pending
            if not p:
                return
            if time.time() >= p["deadline"]:
                break
            self.sleep(min(1.0, max(0.05, p["deadline"] - time.time())))
        with self.lock:
            p, self.pending = self.pending, None
        if p:
            self.run(["sudo", "-n", "nmcli", "con", "up", "id", p["previous"]], timeout=45)
            self.message = f"확인이 없어서 '{p['previous']}'로 돌아왔습니다."

    def confirm(self):
        with self.lock:
            p, self.pending = self.pending, None
        if not p:
            return False, "확인할 변경이 없습니다."
        self.message = f"'{p['target']}'(으)로 변경을 확정했습니다."
        return True, self.message

    def prefer(self, profile):
        """Make a saved network the one chosen first when the car boots / loses its network (highest autoconnect priority)."""
        profs = self.profiles()
        if profile not in {p["name"] for p in profs}:
            return False, f"저장된 네트워크가 아닙니다: {profile}"
        top = max((p["priority"] for p in profs if p["name"] != profile), default=0) + PREFER_STEP
        rc, out = self.run(["sudo", "-n", "nmcli", "con", "modify", "id", profile, "connection.autoconnect", "yes",
                            "connection.autoconnect-priority", str(top)], timeout=15)
        if rc != 0:
            return False, "우선순위 변경 실패: " + out[:160]
        self.message = f"'{profile}'이(가) 부팅 때 가장 먼저 선택됩니다 (우선순위 {top})."
        return True, self.message
