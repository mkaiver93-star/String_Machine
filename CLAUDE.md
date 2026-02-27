# StringMachine — Teensy 4.0 Revolution Counter Motor Controller

## Project Overview
StringMachine is Arduino C/C++ firmware for a **Teensy 4.0** microcontroller that controls a 12V DC gearmotor with encoder feedback. It lets users dial in a precise number of revolutions via a capacitive keypad and 20×4 LCD display, then runs the motor until the target is reached.

## Hardware
| Component | Details |
|-----------|---------|
| MCU | Teensy 4.0 |
| Motor driver | TB67H420FTG (dual H-bridge) |
| Encoder | Quadrature, 64 CPR |
| User input | I2C capacitive keypad |
| Display | 20×4 character LCD (I2C via `hd44780`) |
| Power | 12V DC gearmotor |

## Source Layout
```
StringMachine/
├── CLAUDE.md                              ← this file
├── .gitignore
├── String_machine_master/
│   └── String machine master.ino         ← main firmware (≈1,383 lines)
└── Ai slop code for teensy 4.1.txt       ← placeholder / scratch
```

## Firmware Architecture
- **State machine** — 7 states govern the run cycle (idle, entry, accelerate, run, decelerate, brake, done)
- **Closed-loop control** — PID-style algorithm uses encoder pulse count to modulate PWM and hit the exact revolution target
- **Soft PWM ramping** — acceleration and deceleration ramps protect the motor and reduce overshoot
- **EEPROM persistence** — user settings (last revolution count, direction, etc.) are saved across power cycles

## Key Libraries
| Library | Purpose |
|---------|---------|
| `Wire.h` | I2C bus (keypad + LCD) |
| `hd44780` | 20×4 LCD driver |
| `EEPROM.h` | Non-volatile settings storage |

## Development Notes
- Target board: **Teensy 4.0** (set in Arduino IDE or Teensyduino)
- Upload via Teensy Loader / Arduino IDE with Teensyduino add-on
- Serial monitor at **115200 baud** for debug output (if enabled in firmware)
- The `.ino` file has a space in its name — quote the path when referencing it from the shell

## Remote
`https://github.com/mkaiver93-star/String_Machine`
