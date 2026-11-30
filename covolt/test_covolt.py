"""Tests for the COVOLT I2C driver with a fake bus (no hardware). Run: python test_covolt.py"""
import covolt as C


class FakeBus:
    def __init__(self, regs=None):
        self.regs, self.writes, self.closed = regs or {}, [], False

    def write_i2c_block_data(self, addr, reg, data):
        self.writes.append((addr, reg, list(data)))

    def read_byte_data(self, addr, reg):
        assert addr == 0x11
        return self.regs[reg]

    def close(self):
        self.closed = True


def test_frame_matches_hardware_test():
    # the exact bytes verified on the car: left fwd 200 / both back 200
    assert C.motor_frame(0.2, 0) == [0x00, 0xC8, 0, 0, 0, 0]
    assert C.motor_frame(-0.2, -0.2) == [0x00, 0xC8, 1, 0x00, 0xC8, 1]


def test_frame_clamps_and_splits_high_byte():
    assert C.motor_frame(5, -5) == [0x03, 0xE8, 0, 0x03, 0xE8, 1]


def test_min_raw_lifts_small_commands_but_not_zero():
    assert C.motor_frame(0.05, 0, min_raw=300) == [0x01, 0x2C, 0, 0, 0, 0]


def test_ir_bits_order():
    assert C.ir_bits(0x08) == (1, 0, 0, 0)
    assert C.ir_bits(0x01) == (0, 0, 0, 1)


def test_drive_stops_on_init_and_close():
    b = FakeBus({0xFE: 0x10, 0x0A: 0x08})
    d = C.CovoltDrive(i2c=b)
    assert b.writes[-1] == (0x11, 0x05, [0] * 6)
    d.set(0.5, -0.5)
    assert b.writes[-1] == (0x11, 0x05, [0x01, 0xF4, 0, 0x01, 0xF4, 1])
    assert d.version() == 1.6 and d.ir() == (1, 0, 0, 0)
    d.close()
    assert b.writes[-1][2] == [0] * 6 and b.closed


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f()
            print("ok", n)
