# Runbook

For a person or an agent taking over the gimbal. Read this before touching
the hardware, then [COMMANDS.md](COMMANDS.md) for board commands,
[WIRING.md](WIRING.md) for wiring and [PYTHON_API.md](PYTHON_API.md) for
code. State as of 2026-12-07, firmware 18.

## The rig

| Axis | Joint | Motor / encoder | Profile | Rests at |
|---|---|---|---|---|
| 1 | Base, vertical | GM5208-12 / AS5048A PWM | `gm5208_base` | 0 (cable-neutral) |
| 2 | First joint, tilted 45° | GM5208-12 / AS5048A PWM | `gm5208_joint` | 90° on its counterweight |
| 3 | Second joint, tilted 45° the other way | FIT1036 / AS5600 I2C | `fit1036_joint` | 45°, balanced |

- Teensy 4.1 on USB (`COM5`), three SimpleFOC Mini v1 drivers, 20 V
  motor supply. Wiring: [WIRING.md](WIRING.md).
- The camera is mounted on the end (2026-12-07; before that a camera
  weight), and M2 carries a counterweight.
- **At the reference pose (0, 90°, 45°) the camera looks straight down**
  (elevation −90°, top of the image toward azimuth 0). Lowering M3 raises
  it toward azimuth 0; level ahead is M3 at −45°. Before arm setup, put M2
  on its counterweight and the camera straight down. The base may settle at
  a different cable-safe yaw between runs; arm setup adopts that starting
  yaw as its new zero while keeping the reference pose at (0, 90°, 45°).
- All three axes are calibrated with the calibration saved in EEPROM, and
  retuned with the camera weight (2026-12-04, [VALIDATION.md](VALIDATION.md)).

## Everyday commands

From this folder in PowerShell:

```powershell
$py = "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
.\build.ps1 -Flash                        # build and flash the Teensy (resets the board)
& $py -m unittest discover -s tests       # host tests
& $py .\point_gimbal.py --port COM5       # point the camera with the mouse
& $py .\usb_control.py --port COM5        # console: type board commands
& $py .\two_axis_test.py --port COM5      # preview; add --run for a 3-axis tracking test
& $py .\demo_three_axis.py --dry-run      # 1-minute show, checked without hardware
& $py .\buzz_jingle.py --port COM5        # play a tune through axis 3's windings
```

If PowerShell blocks the script, run
`powershell -ExecutionPolicy Bypass -File .\build.ps1 -Flash`. Close every
program holding COM5 before flashing or connecting.

## Tools

- **`point_gimbal.py`, mouse pointing.** A map of azimuth (±180°,
  left-right) and elevation (−90 to 90°). Hold the left button and move to
  steer; release to hold.
  - Keys: Space follows without clicking, arrows nudge 2°, `[` / `]` roll
    ±5°, H home, L rest pose, Esc glides home and releases.
  - The cross is the target, the yellow ring the reachable aim and the
    green dot (with trail) where the camera points, from the encoders.
  - Panel: "reverse M1/M2/M3" flips a motor's direction if it turns the
    wrong way; test poses and aims; a roll slider; "Save geometry" writes
    `pointing_geometry.json`, loaded on every start.
  - Every run logs each tick to `logs/pointing/` (`--log ""` for none).
  - It is a window on top of `gimbal_pointing`, the same loop the
    controlling computer uses ([PYTHON_API.md](PYTHON_API.md)).
- **`demo_three_axis.py`, a 60 s show.** Moves are offsets from rest,
  rewritten 2026-12-07 for the camera looking down, within M2 ±40° and
  M3 ±30°. Run `--dry-run`, then `--slow 1.5` with a hand near the supply,
  before full speed. `--log` writes a CSV even when it stops early.
- **`buzz_jingle.py`.** Plays a tune through a motor's windings with
  `TONE`. Default axis 3, 5 V; `--dry-run` prints the notes. Axis 2 is
  refused. Ctrl+C glides back and releases.
- **`two_axis_test.py`.** Despite the name it drives all three axes by
  default: hold, ±20° sines and steps around where each axis rests, with
  tracking RMS and settling per axis.
- **`logs/teensy41-retune-20261204/retune.py`.** Load maps and gain sweeps
  at the level pose, with guards. How the current gains were found.
- **`usb_control.py --gui`.** A one-axis setup and timed-test panel with a
  dial.
- **`stress_test.py`, `autotune.py`.** For a single bare motor that can
  turn freely. Not for the assembled rig.

## Things to know

- **Gravity pulls M2 and M3 back to rest**, at about 9–10 V × sin(offset).
  So M2 has plenty of torque within about ±60° of 90°, and M3 holds only
  about **±35° from rest** under its 6 V cap: the camera stays within about
  35° of straight down unless M2 helps. Steeper aims sag,
  and the pointing loop stops when a joint falls 25° behind.
- **Base range:** cable wind-up, intentional. The drive voltage climbs from
  about ±280° of center. The kinematics limit the base to ±200°, and while
  tracking it stops at the limit instead of unwinding.
- **Releasing:** ESTOP and faults remove drive at once, and M2 and M3 then
  swing to rest. A falling M2 can spin the unpowered base. Normal exits
  glide to rest first.
- **USB stalls on Windows:** a tight loop of `TARGETS` + `POS` sometimes
  waited 100–300 ms for a reply. A running `STREAM` removed every stall
  over 50 ms, so the pointing loop keeps one going. Do the same in any
  real-time loop.
- **Old scripts:** anything sending absolute joint angles that assumed 0
  at rest now moves M2 by 90° and M3 by 45°; see "Scripts written before
  2026-12-07" in [PYTHON_API.md](PYTHON_API.md). The scripts under
  `logs/` are written that way.
- **One program per port.** A second one gets "Access is denied".
- **Every connection sends ESTOP**, and setup clears it. Don't automate
  clearing a stop a person triggered.
- **Heartbeat:** the firmware disables enabled axes 1 s after the last
  PING or target. The Python link PINGs every 250 ms.
- **Axis 3's encoder line is long and noisy.** The firmware bridges missed
  reads (see [WIRING.md](WIRING.md)); `STATUS 3` shows `enc_misses`,
  `enc_gap_max_us` and `bus_resets`. Since the 25 kHz PWM (2026-12-07)
  it sees about 35 errors/s while holding, more while moving, and tracks
  at about 1.3° RMS against 0.6° before. External 2.2–4.7 kΩ pull-ups on
  pins 18/19 and twisted, rerouted wiring are the open hardware fix.
- **Heat:** nothing measures current or temperature. Feel the motors after
  long holds away from rest.

## Debugging checklist

| Symptom | Check |
|---|---|
| `setup_rig` refuses: firmware too old | `.\build.ps1 -Flash`, then retry |
| "Access is denied" / port missing | Close other programs on COM5; check the USB cable; `usb_control.py --list` |
| Axis won't enable | `STATUS n`: `fault=`, `calibrated=`, `sensor_ok=`. ESTOP or `COMMAND_TIMEOUT`: `CLEARSTOP`, `CLEAR n`. `calibrated=0`: `LOAD_CAL n` or `CAL n` |
| `fault=SENSOR` on axis 1 or 2 | `DIAG n`: `frames` must climb, `bad_frames` stay near 0, period 900–1100 µs. Frames stuck: the white lead (14 or 15), 3.3 V or GND |
| `fault=SENSOR` on axis 3 | `ALLOWWEAK 3 ON`, `CLEAR 3`; `DIAG 3` should show `ack_0x36=1`; `SCAN 3` lists I2C addresses. `STATUS 3` counters show how noisy the line is |
| Angles off by 90° or 45° after connecting | The rig wasn't at rest at connect. Disconnect, let it rest at (0, 90, 45), reconnect |
| Motor turns the wrong way in the pointing GUI | Tick its "reverse" box and Save geometry |
| Jerky or oscillating axis | Gains in `motor_profiles.py`; check `loop_us`/`worst_us` in `STATUS`. Try changes with bounded `TEST` commands first |
| Motors whine whenever powered | `INFO` must end `pwm=center,center,center pwm_hz=25000,25000,25000`. `fast8bit` means the Teensy PWM backend wasn't linked (needs `lib_archive = no` in `platformio.ini`) and PWM runs at the core's audible 4.48 kHz |
| Motor buzzes but won't hold | Recalibrate: `setup_motor(n, profile, recalibrate=True)`. Pole pairs: 7 for the GM5208, 11 for the FIT1036 |
| Joint sags and the loop stops | Gravity beyond the voltage cap (M3 past ±35° from level), or a hot motor |
| Need a live trace | `STREAM n 50 5000` prints `DATA` lines; `POS` gives all three axes at once |

**Bounded tuning:** `TEST` commands end and disable on their own, and
`GUARD n travel_rad speed_rad_s` adds travel and speed trips. Example:
`GUARD 3 1 10`, then `TEST 3 STEP 0.17 3000` (10°).

## Next steps

1. **IMU calibration.** The controlling computer has an IMU at the camera
   mount. Fit M2 and M3's encoder offsets, the two 45° tilts and the IMU's
   mounting from gravity readings over a sweep of poses, and each joint's
   axis and sign from gyro spins. That makes elevation and roll exact;
   azimuth stays relative to the base. Needs: how the computer reads the
   IMU (chip, interface, gyro, sample rate).
2. Optionally limit M3 in `pointing_geometry.json` to about 10–80° (±35°
   from level) so high aims tilt M2 instead of stalling M3.
3. Rework `demo_three_axis.py` for the counterweighted rest pose.
4. Add 2.2–4.7 kΩ pull-ups on axis 3's I2C lines and twist them with ground.

## Repository

This folder is not a git checkout. The GitHub branch `H7-motordriver` of
`leoliao0606-creator/The-Toad` holds an older version from before the
Teensy rig. To publish, clone that branch, copy this folder over it and
commit. Documents from the earlier bench are in `archive/nucleo-bench/`.
