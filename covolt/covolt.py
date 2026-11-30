"""Driver for the ICbanQ COVOLT car board (STM32 behind I2C address 0x11), used from a Raspberry Pi.

Register map taken from the maker's MakeCode extension (github.com/LLY16888/Microbit_Car, main.ts).
Verified on car3's Pi (2026-11-20): version read, IR line sensor read, motor reg 0x05 (wheels lifted).
Not verified: CAR_STATE (0x04), servos, RGB, buzzer - so they are not exposed here.

Same call shape as tracer.Drive: set(left, right) with -1..1, stop(), close().
CLI:  python3 covolt.py --info        read version + IR sensor (no motion)
      python3 covolt.py --test        spin each wheel ~1 s at low speed (LIFT THE WHEELS first)
"""
import argparse
import time

ADDR = 0x11
REG_MOTOR = 0x05
REG_IR = 0x0A
REG_VERSION = 0xFE
MAX_RAW = 1000            # board speed range 0..1000 per wheel


def motor_frame(left, right, min_raw=0):
    """Bytes after the register byte for REG_MOTOR: [L_hi, L_lo, L_rev, R_hi, R_lo, R_rev].
    left/right are -1..1; min_raw lifts any non-zero command to at least that raw speed (wheel deadband)."""
    out = []
    for v in (left, right):
        v = max(-1.0, min(1.0, float(v)))
        raw = int(round(abs(v) * MAX_RAW))
        if raw and raw < min_raw:
            raw = min_raw
        out += [(raw >> 8) & 0xFF, raw & 0xFF, 1 if v < 0 else 0]
    return out


def ir_bits(value):
    """IR byte -> (leftmost, left, right, rightmost) raw bits. On this board a black line reads 0."""
    return tuple((value >> s) & 1 for s in (3, 2, 1, 0))


class CovoltDrive:
    def __init__(self, bus=1, min_raw=0, i2c=None):
        if i2c is None:
            from smbus2 import SMBus
            i2c = SMBus(bus)
        self.i2c = i2c
        self.min_raw = min_raw
        self.stop()

    def refresh_invert(self):         # tracer.Drive compatibility: direction is fixed by the board wiring
        pass

    def set(self, left, right):
        self.i2c.write_i2c_block_data(ADDR, REG_MOTOR, motor_frame(left, right, self.min_raw))

    def stop(self):
        self.set(0, 0)

    def version(self):
        return self.i2c.read_byte_data(ADDR, REG_VERSION) / 10

    def ir(self):
        return ir_bits(self.i2c.read_byte_data(ADDR, REG_IR))

    def close(self):
        try:
            self.stop()
        finally:
            self.i2c.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--info", action="store_true")
    ap.add_argument("--test", action="store_true")
    ap.add_argument("--speed", type=float, default=0.2)
    a = ap.parse_args()
    d = CovoltDrive()
    try:
        print("version", d.version(), "ir", d.ir())
        if a.test:
            for name, l, r in (("left fwd", a.speed, 0), ("right fwd", 0, a.speed), ("both back", -a.speed, -a.speed)):
                print(name)
                d.set(l, r)
                time.sleep(1)
                d.stop()
                time.sleep(1)
    finally:
        d.close()


if __name__ == "__main__":
    main()
