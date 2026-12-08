# Gimbal motor driver

Firmware and Python control for The Toad's three-axis camera gimbal: a
Teensy 4.1 driving three brushless gimbal motors through SimpleFOC Mini v1
boards, commanded over USB by the controlling computer.

| Axis | Joint | Motor | Encoder |
|---|---|---|---|
| 1 | Base, vertical | iFlight GM5208-12 | AS5048A, PWM lead |
| 2 | First joint, tilted 45° | iFlight GM5208-12 | AS5048A, PWM lead |
| 3 | Second joint, tilted 45° the other way | DFRobot FIT1036 (4015) | AS5600, I2C |

The firmware runs field-oriented control for all three motors (SimpleFOC,
position loop over a velocity loop over voltage), with per-axis voltage
caps, a 1 s USB heartbeat, a watchdog, and encoder and fault checks.

## Where to start

| Document | For |
|---|---|
| [PYTHON_API.md](PYTHON_API.md) | **Controlling the gimbal from code**: aim at az/el, or drive the joints |
| [RUNBOOK.md](RUNBOOK.md) | Rig state, everyday commands, tools, debugging, next steps |
| [COMMANDS.md](COMMANDS.md) | Every serial board command, the setup sequence, limits and faults |
| [WIRING.md](WIRING.md) | Pins, power, grounds, motors ([diagram](docs/teensy41-wiring.html)) |
| [VALIDATION.md](VALIDATION.md) | Measurements: loads, tuning, tracking |

Upgrading a script written before 2026-12-07? Setup now reads the rest
pose as (0, 90°, 45°) instead of 0: see "Scripts written before
2026-12-07" in [PYTHON_API.md](PYTHON_API.md).

## Quick start

```powershell
python -m pip install -e .\Stm32H7Driver      # from The Toad's root
```

With the rig resting at its rest pose (base at cable-neutral, M2 on its
counterweight, M3 balanced; the camera looks straight down, elevation −90°)
and powered:

```python
import math
from gimbal_pointing import open_pointing

with open_pointing('COM5') as gimbal:
    gimbal.aim(math.radians(20), math.radians(-60))  # azimuth, elevation
```

Or with the mouse: `python point_gimbal.py --port COM5`.

## Build and flash

From this folder in PowerShell, with the Teensy on USB and no program
holding its port:

```powershell
.\build.ps1          # compile; firmware.hex and .elf go to dist\teensy41\
.\build.ps1 -Flash   # compile and upload with the Teensy loader
```

If script execution is blocked, use
`powershell -ExecutionPolicy Bypass -File .\build.ps1 -Flash`. The first
build downloads PlatformIO and the toolchain into `.tools/` (internet
needed). `-PythonExe C:\path\to\python.exe` picks the Python. If the
loader waits for the board, press the Teensy's button. Flashing keeps the
saved calibration (EEPROM); run the host tests afterwards:
`python -m unittest discover -s tests`.

`platformio.ini` pins SimpleFOC 2.3.5 and PlatformIO 6.1.18 (the build
script installs it); the Teensy platform itself is not pinned.
`-Board teensy40` builds for a Teensy 4.0 with the same pins.

## Files

| Path | What |
|---|---|
| `src/main.cpp` | Firmware: command parser, encoders, calibration, control loop, tests, telemetry |
| `include/board_config.h` | Pins, voltage caps, PWM carriers, timeouts |
| `include/*_policy.h` | Encoder, test and trial limits |
| `stm32h7_driver.py` | `GimbalDriver`, the serial API (the name is historical) |
| `gimbal_pointing.py` | Az/el pointing loop: smoothing, IK, rate limits, guards, landing |
| `pointing_ik.py` | Kinematic model and inverse kinematics |
| `motor_profiles.py` | Supply, per-motor gains and caps, rest angles |
| `usb_control.py` | Low-level serial link and interactive console |
| `point_gimbal.py` | Mouse pointing GUI |
| `demo_three_axis.py`, `buzz_jingle.py`, `two_axis_test.py` | Demo, motor tunes, three-axis tracking test |
| `control_gui.py`, `stress_test.py`, `autotune.py` | One-axis panel and bare-motor bench tools |
| `tests/` | Host tests (no hardware) |
| `logs/` | Measurement runs and scripts |
| `docs/teensy41-wiring.html` | Wiring diagram (`tools/make_teensy_wiring.py`) |
| `archive/nucleo-bench/` | Documents from the earlier two-axis bench, kept for reference |
