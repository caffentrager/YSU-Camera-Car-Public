#!/usr/bin/env python3
"""Status LED (RGB, one resistor per colour already on the module) and a passive buzzer for the cars.

    mode_for(status)  pure: the bench status -> one mode (fault / backing / stop / lost / slow / run / lowpower / preview)
    MODES, SOUNDS     what each mode looks like (colour + blink rate) and which beeps go with events
    Indicator         a small thread that drives the pins; the control loop only calls update() (never blocks, never raises)

Wiring (BCM numbers, see tracer.INDICATOR / hw.json): R = GPIO16, G = GPIO20, B = GPIO21, buzzer = GPIO26.
The LED is common cathode by default (common pin to GND); set "active_high": 0 in hw.json for a common-anode one.
A passive buzzer needs a tone, so it is driven with PWM at the note's frequency (an active buzzer would just buzz).
"""
import threading
import time

COLORS = {"off": (0, 0, 0), "red": (1, 0, 0), "green": (0, 1, 0), "blue": (0, 0, 1), "yellow": (1, 1, 0),
          "magenta": (1, 0, 1), "cyan": (0, 1, 1), "white": (1, 1, 1)}

# mode -> (colour, blinks per second; 0 = solid)
MODES = {
    "fault":    ("red", 6.0),       # motor driver missing / GPIO error
    "backing":  ("red", 3.0),       # reversing away from the lead car
    "stop":     ("red", 0.0),       # a stop / halt tag, or the follow logic holds the car
    "lost":     ("magenta", 2.0),   # armed, but no line
    "slow":     ("yellow", 0.0),    # slow tag, or slowing down for the car ahead
    "run":      ("green", 0.0),     # armed and following the line
    "lowpower": ("cyan", 2.0),      # the Pi reports under-voltage (check the power supply)
    "preview":  ("blue", 0.0),      # not armed
}

# beeps: list of (frequency Hz, milliseconds); frequency 0 = pause
SOUNDS = {
    "boot":    [(1000, 80), (0, 40), (1500, 80), (0, 40), (2000, 120)],
    "arm":     [(1500, 70), (0, 30), (2200, 110)],
    "disarm":  [(2200, 70), (0, 30), (1500, 110)],
    "stop":    [(800, 300)],
    "lost":    [(600, 150)],
    "fault":   [(400, 150), (0, 100), (400, 150)],
    "backing": [(1800, 200), (0, 300)],        # repeated while reversing
}
ENTER_SOUND = {"stop": "stop", "lost": "lost", "fault": "fault"}        # mode entered -> beep (rate limited)
LOOP_SOUND = {"backing": "backing"}                                      # mode active -> beep over and over
MIN_REPEAT_S = 2.0                                                       # the same entry beep at most this often

# self test from the page: each step lights one colour and plays one note
SELF_TEST = [("red", 523, 0.5), ("green", 659, 0.5), ("blue", 784, 0.5), ("white", 1047, 0.5), ("off", 0, 0.2)]


def mode_for(st):
    """One mode from the bench status dict (keys used: drive_ok, armed, lost, tags{enabled,state,follow}, sys{undervolt})."""
    tg = st.get("tags") or {}
    fl = tg.get("follow") or {}
    state = str(tg.get("state") or "")
    if not st.get("drive_ok", True):
        return "fault"
    if fl.get("backing"):
        return "backing"
    if tg.get("enabled") and (state.startswith("STOP") or state == "HALT"):
        return "stop"
    if tg.get("enabled") and fl.get("on") and fl.get("scale") == 0 and fl.get("gap") is not None:
        return "stop"                                                    # the follow logic is holding the car
    if st.get("armed") and st.get("lost"):
        return "lost"
    if tg.get("enabled") and (state == "SLOW" or (fl.get("on") and (fl.get("scale") or 1.0) < 1.0)):
        return "slow"
    if st.get("armed"):
        return "run"
    if (st.get("sys") or {}).get("undervolt"):
        return "lowpower"
    return "preview"


class GpioBackend:
    """gpiozero pins: three digital outputs for the LED, one PWM output for the buzzer."""

    def __init__(self, pins):
        from gpiozero import DigitalOutputDevice, PWMOutputDevice
        hi = bool(pins.get("active_high", 1))
        self.leds = [DigitalOutputDevice(int(pins[k]), active_high=hi, initial_value=False) for k in ("r", "g", "b")]
        self.buzzer = PWMOutputDevice(int(pins["buzzer"]), frequency=1000, initial_value=0)
        self._hz = 0

    def led(self, rgb):
        for dev, v in zip(self.leds, rgb):
            dev.value = 1 if v else 0

    def tone(self, hz):
        if hz <= 0:
            self.buzzer.value = 0
            self._hz = 0
            return
        if hz != self._hz:
            self.buzzer.frequency = hz
            self._hz = hz
        self.buzzer.value = 0.5                                          # 50 % duty = loudest square wave

    def close(self):
        self.led((0, 0, 0))
        self.tone(0)
        for d in (*self.leds, self.buzzer):
            d.close()


class Indicator:
    def __init__(self, pins, backend=None, clock=time.monotonic):
        self.clock = clock
        self.backend = backend or GpioBackend(pins)
        self.lock = threading.Lock()
        self.mode = "preview"
        self.enabled, self.sound_on = True, True
        self._seq = []                       # [(hz, until)] pending notes, oldest first (until filled in when it starts)
        self._seq_end = 0.0
        self._cur_hz = 0
        self._test = []                      # self test steps left
        self._test_until = 0.0
        self._test_cur = None
        self._last_entry = {}                # sound name -> time it last played
        self._loop_next = 0.0
        self._prev_armed = None
        self.running = False
        self._thread = None
        self.error = None

    # --- called from the control loop --------------------------------------------------
    def update(self, st, enabled=True, sound_on=True, now=None):
        """Feed the bench status; picks the mode and queues the beeps. Never raises."""
        try:
            now = self.clock() if now is None else now
            mode = mode_for(st)
            armed = bool(st.get("armed"))
            with self.lock:
                self.enabled, self.sound_on = bool(enabled), bool(sound_on)
                if mode != self.mode:
                    name = ENTER_SOUND.get(mode)
                    if name:
                        self._play_locked(name, now, rate_limited=True)
                    self.mode = mode
                if self._prev_armed is not None and armed != self._prev_armed:
                    self._play_locked("arm" if armed else "disarm", now)
                self._prev_armed = armed
                name = LOOP_SOUND.get(mode)
                if name and now >= self._loop_next and not self._seq:
                    self._play_locked(name, now)
                    self._loop_next = now + sum(ms for _, ms in SOUNDS[name]) / 1000.0
        except Exception as e:
            self.error = f"{type(e).__name__}: {e}"

    def play(self, name, now=None):
        with self.lock:
            self._play_locked(name, self.clock() if now is None else now)

    def self_test(self):
        """LED red/green/blue/white and four rising notes, one second or two in all (page button)."""
        with self.lock:
            self._test = list(SELF_TEST)
            self._test_until = 0.0
            self._test_cur = None

    def info(self):
        return dict(mode=self.mode, error=self.error, testing=bool(self._test or self._test_cur))

    # --- the thread -------------------------------------------------------------------
    def _play_locked(self, name, now, rate_limited=False):
        if not (self.enabled and self.sound_on):
            return
        if rate_limited and now - self._last_entry.get(name, -1e9) < MIN_REPEAT_S:
            return
        self._last_entry[name] = now
        self._seq = [(hz, ms / 1000.0) for hz, ms in SOUNDS[name]]
        self._seq_end = 0.0

    def tick(self, now=None):
        """One step of the pin driver (the thread calls this every 10 ms; tests call it with a fake clock)."""
        now = self.clock() if now is None else now
        with self.lock:
            testing = bool(self._test) or (self._test_cur is not None and now < self._test_until)
            if testing:
                if self._test_cur is None or now >= self._test_until:
                    if self._test:
                        color, hz, dur = self._test.pop(0)
                        self._test_cur, self._test_until = (color, hz), now + dur
                    else:
                        self._test_cur = None
                if self._test_cur:
                    color, hz = self._test_cur
                    self._drive(COLORS[color], hz)
                    return
            self._test_cur = None
            color, hz_blink = MODES[self.mode]
            rgb = COLORS[color] if (self.enabled and (hz_blink <= 0 or int(now * hz_blink * 2) % 2 == 0)) else COLORS["off"]
            note = 0
            if self.enabled and self.sound_on:
                if self._seq and now >= self._seq_end:
                    note_hz, dur = self._seq.pop(0)
                    self._cur_hz, self._seq_end = note_hz, now + dur
                if not self._seq and now >= self._seq_end:
                    self._cur_hz = 0
                note = self._cur_hz
            else:
                self._seq, self._cur_hz = [], 0
            self._drive(rgb, note)

    def _drive(self, rgb, hz):
        try:
            self.backend.led(rgb)
            self.backend.tone(hz)
        except Exception as e:                                              # a broken pin never reaches the control loop
            self.error = f"{type(e).__name__}: {e}"

    def start(self):
        self.running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self.play("boot")

    def _run(self):
        while self.running:
            self.tick()
            time.sleep(0.01)

    def close(self):
        self.running = False
        if self._thread:
            self._thread.join(timeout=1)
        try:
            self.backend.close()
        except Exception:
            pass
