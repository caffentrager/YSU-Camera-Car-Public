# covolt

Raspberry Pi driver for the ICbanQ COVOLT car board (STM32, I2C address `0x11`, side `I2C` header: GND / SDA / SCL, micro:bit removed, Pi and board on separate power).

- `covolt.py` - `CovoltDrive` (`set(left, right)` in -1..1, `stop()`, `version()`, `ir()`, `close()`). `python3 covolt.py --info` reads version + IR sensor; `--test` spins each wheel ~1 s (lift the wheels first).
- `test_covolt.py` - tests with a fake bus, run `python test_covolt.py` (no hardware).

Needs I2C on the Pi (`dtparam=i2c_arm=on`, `i2c-dev`) and `smbus2`.

## Register map

Source: the maker's MakeCode extension, github.com/LLY16888/Microbit_Car (`main.ts`). Writes are `[reg, data...]` to `0x11`; reads write the register byte, then read one byte.

| Reg | Function | Format | Status |
|---|---|---|---|
| 0x05 | motor speed | `[L_hi, L_lo, L_rev, R_hi, R_lo, R_rev]`, 0..1000 per wheel, rev=1 backwards | verified on car3 |
| 0x0A | IR line sensor x4 (read) | 1 byte, bit3 = leftmost, black line reads 0 | verified |
| 0xFE | version (read) | byte / 10 (0x10 = 1.6) | verified |
| 0x04 | car state | `[state, speed_hi & 0x0F, speed_lo]`, state 0 stop,1 run,2 back,3 left,4 right,5 left spin,6 right spin | untested |
| 0x06 | servo S1-S4 | `[id 0-3, angle 0-180]` | untested |
| 0x07 / 0x08 | bottom WS2812 all / one | `[on/off, color]` / `[index 0-3, on/off, color]` | untested |
| 0x01, 0x0B, 0x0C | RGB headlights | see extension | untested |
| 0x02, 0x03 | buzzer | see extension | untested |

## Sensors

Only the 4 IR line sensors (and the version) are readable over I2C. A read-only scan of registers 0x00-0x1F and 0xF0-0xFF found no other data; every register just returns the IR byte (0xFE returns the version).

The other sensors in the extension are wired to the micro:bit edge pins, not to the STM32, so the Pi cannot reach them over this header:

- ultrasonic: trigger P15, echo P16 (would need Trig/Echo wired to Pi GPIO, 5 V echo needs level shifting)
- K210 vision module: serial on P13/P14
- GPIO blocks: P0, P1, P2, P12
