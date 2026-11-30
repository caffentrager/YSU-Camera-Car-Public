"""Does the COVOLT STM32 listen on the AI-lens UART? Send bytes from the Pi's UART and watch the STM over I2C.

Wiring (power OFF, micro:bit removed): Pi pin 8 (GPIO14, TX) -> lens-port signal pin, Pi pin 6 (GND) -> lens-port GND.
Optional: Pi pin 10 (GPIO15, RX) <- the other lens-port signal pin, to hear any reply. Never connect 5 V / VCC.
Measure the signal pins with a multimeter first: they must be 3.3 V logic.

  python3 uart_probe.py --loopback          # jumper pin 8 to pin 10: proves the Pi side works
  python3 uart_probe.py                     # probe at 115200 (the AI-lens speed); --baud 9600 115200 ... for more
WHEELS UP: an unknown byte could be taken as a command. The script sends a motor stop over I2C when it ends.

A "reaction" means: a register that differs from its quiet baseline while bytes are sent, or bytes coming back.
No reaction does not prove the STM ignores UART (wrong pin, wrong baud, other framing); it only fails to show it.
"""
import argparse
import sys
import time

DEV = "/dev/serial0"
ADDR = 0x11
REGS = list(range(0x00, 0x0D)) + [0xFE]
PATTERNS = {
    "0x55 x64": b"\x55" * 64,
    "text": b"hello covolt\r\n" * 4,
    "all bytes": bytes(range(256)),
    "0xAA 0x55 hdr": b"\xAA\x55\x01\x00\x00\x00" * 8,
}


def snapshot(bus):
    out = {}
    for r in REGS:
        try:
            out[r] = bus.read_byte_data(ADDR, r)
        except OSError:
            out[r] = None
    return out


def baseline(bus, n=12):
    seen = {r: set() for r in REGS}
    for _ in range(n):
        for r, v in snapshot(bus).items():
            seen[r].add(v)
        time.sleep(0.05)
    return seen


def stop_motors(bus):
    try:
        bus.write_i2c_block_data(ADDR, 0x05, [0] * 6)
    except OSError:
        pass


def loopback(baud):
    import serial
    s = serial.Serial(DEV, baud, timeout=0.5)
    s.reset_input_buffer()
    msg = b"loop-test-123"
    s.write(msg)
    got = s.read(len(msg))
    print("sent", msg, "got", got)
    print("LOOPBACK OK: Pi UART works" if got == msg else "LOOPBACK FAILED: check the jumper pin 8 - pin 10, UART config")
    return got == msg


def probe(bauds):
    import serial
    from smbus2 import SMBus
    bus = SMBus(1)
    quiet = baseline(bus)
    print("quiet baseline:", {hex(r): sorted(v, key=lambda x: -1 if x is None else x) for r, v in quiet.items() if len(v) > 1} or "all registers stable")
    hits = 0
    try:
        for baud in bauds:
            s = serial.Serial(DEV, baud, timeout=0.05)
            for name, data in PATTERNS.items():
                s.reset_input_buffer()
                changed, rx = {}, b""
                t_end = time.time() + 1.0
                while time.time() < t_end:
                    s.write(data)
                    s.flush()
                    rx += s.read(256)
                    for r, v in snapshot(bus).items():
                        if v not in quiet[r]:
                            changed[r] = v
                tag = "REACTION" if (changed or rx) else "no reaction"
                hits += bool(changed or rx)
                print(f"{baud:>6} baud  {name:<14} {tag}", {hex(r): hex(v) for r, v in changed.items() if v is not None} or "", ("rx=%r" % rx[:24]) if rx else "")
            s.close()
    finally:
        stop_motors(bus)
        bus.close()
    print("summary:", "REACTION seen - the UART pin reaches something that answers" if hits else "no reaction at any setting")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--loopback", action="store_true")
    ap.add_argument("--baud", type=int, nargs="+", default=[115200])
    a = ap.parse_args()
    if a.loopback:
        sys.exit(0 if loopback(a.baud[0]) else 1)
    probe(a.baud)


if __name__ == "__main__":
    main()
