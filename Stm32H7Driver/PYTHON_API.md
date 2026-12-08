# Python API

How the controlling computer (laptop or Jetson) drives the three-axis
gimbal over USB. Two levels:

- **`gimbal_pointing`**: aim the camera at an azimuth/elevation. It handles
  setup, inverse kinematics, smoothing, speed limits, safety guards and
  landing. Use this for tracking.
- **`stm32h7_driver.GimbalDriver`**: the serial session itself. Setup,
  enable, raw joint targets, feedback and ESTOP. Use it when you plan joint
  motion yourself.

The module name `stm32h7_driver` is historical; it drives the Teensy 4.1
board.

## Install

From The Toad's project root, in the Python environment the controller
uses:

```powershell
python -m pip install -e .\Stm32H7Driver
```

This installs `stm32h7_driver`, `gimbal_pointing`, `pointing_ik`,
`motor_profiles` and `usb_control`, with pyserial and numpy. Python 3.9+.
The board needs firmware 18 or newer: `setup_rig()` checks and refuses
older firmware.

## The rig in one minute

| Axis | Joint | Motor | Encoder | Voltage cap |
|---|---|---|---|---|
| 1 | Base (vertical axis) | GM5208-12 | AS5048A, PWM lead | 10 V |
| 2 | First joint, tilted 45° | GM5208-12 | AS5048A, PWM lead | 11.5 V |
| 3 | Second joint, tilted 45° the other way | FIT1036 (4015) | AS5600, I2C | 6 V |

- **Angles are radians**, absolute joint angles, everywhere in the API (one
  exception: roll in `gimbal_pointing` is in degrees).
- **Rest pose = joints (0, 90°, 45°).** M2 rests on its
  counterweight at 90° and M3 balanced at 45°. Connect with the rig resting
  there. Setup tells each axis that angle, because the encoders are only
  zeroed at connect.
- **Pointing:** at the rest pose the camera looks **straight down**,
  elevation −90° (since the camera went on, 2026-12-07), with the top of
  the image toward azimuth 0. Azimuth 0 is where the camera faces once
  tilted up from rest; level ahead is azimuth 0, elevation 0. Positive
  azimuth is counterclockwise from above. With M2 at 90° the arm is a
  pan/tilt head: base = −azimuth, M3 = −45° − elevation (level ahead needs
  M3 at −45°). `Geometry(reference_el_deg=...)`, or
  `open_pointing(camera_el_deg=...)`, sets the camera's elevation at rest
  (0 = the old level-ahead mount).
- **Limits:** base ±200° (cable wind-up), M2 and M3 ±120° in the kinematics.
  Gravity pulls M2 and M3 back toward rest at about 9–10 V × sin(offset), so
  with the camera weight M3 holds only about ±35° from rest under its 6 V
  cap: the camera stays within about 35° of straight down (elevation −90°
  to about −55°) unless M2 helps. Aims beyond that sag, and the pointing
  loop stops if a joint falls 25° behind.
- **Port:** the Teensy's own USB serial, `COM5` on the bench PC,
  `/dev/ttyACM0` (better: `/dev/serial/by-id/...`) on Linux. Only one
  program may own it.

## Aim the camera (recommended)

```python
import math
from gimbal_pointing import open_pointing

with open_pointing('COM5') as gimbal:        # set up, enable, start the 50 Hz loop
    gimbal.aim(math.radians(30), math.radians(-60))  # azimuth, elevation
    ...
    snap = gimbal.snapshot()
    print(snap['measured'], snap['residual'])   # encoder joint angles; pointing error (rad)
# leaving the block glides back to rest, releases the motors and sends ESTOP
```

Call `aim()` as often as you like, for example every camera frame. The loop
smooths the aim, so a jumpy detector reaches the motors as a smooth move.

`open_pointing(port='COM5', geometry='pointing_geometry.json', start_deg=None, speed=1.0, log_path=None, dry_run=False)`
connects, sets the rig up at its rest pose, enables all three axes, starts
the loop and waits until it runs. It returns a running `Controller`.

| Argument | Meaning |
|---|---|
| `geometry` | Kinematic calibration file (motor polarity and so on), as saved by `point_gimbal.py`. Missing or `None`: built-in defaults. |
| `start_deg` | What each axis reads where it rests at connect. Default `motor_profiles.AXIS_HOME_DEG` = (0, 90, 45). |
| `speed` | Scales the joint speed and acceleration limits, 0 < speed ≤ 1.5. |
| `log_path` | Write a per-tick CSV there (aims, IK goals, setpoints, encoder angles). |
| `dry_run` | Simulated gimbal, no serial port. Good for testing your tracker. |

`Controller` methods:

| Method | Meaning |
|---|---|
| `aim(az, el)` | Point at azimuth `az`, elevation `el` (radians). |
| `set_roll(deg)` | Camera roll about its forward axis, degrees, 0 = upright (±45). How much is reachable depends on the aim; none looking straight down. |
| `hold_joints(q)` | Hold fixed joint angles (radians) until the next `aim()`. `hold_joints(ctrl.p.home())` returns to rest. |
| `snapshot()` | A dict: `measured` (encoder joint angles), `set` (commanded), `goal` (IK solution), `target` (unit vector asked for), `residual` (rad between asked and reachable aim), `roll_set`, `holding`, `state`, `message`, `rate` (loop Hz). |
| `state` | `'starting'`, `'running'`, `'landing'`, `'done'` or `'stopped'` (after a fault; `message` says why). |
| `close()` | Glide back to rest, disable, ESTOP, close the port. The `with` block calls it. |
| `wait_running(timeout=15)` | Block until setup finished (`open_pointing` already does). |

What the loop does every 20 ms:

1. Smooths the aim (critically damped, 100°/s and 300°/s² on the sky,
   scaled by `speed`).
2. Solves the inverse kinematics (`pointing_ik.solve`), keeping the camera
   upright (or at the roll you set) and close to the rest posture. It stays
   on the current wrist branch while the aim moves, and the base stops at
   its ±200° cable limit instead of unwinding.
3. Moves each joint toward its solution within its speed and acceleration
   limits (base 3 rad/s and 15 rad/s², M2 1.5 and 8, M3 4 and 30).
4. Sends all three targets with their rates in one `TARGETS`, reads `POS`
   and stops everything (ESTOP, `state='stopped'`) on any fault or a joint
   more than 25° behind its setpoint.

It also keeps a `STREAM` running, which removes 100–300 ms USB stalls seen
on Windows in tight loops.

## Drive the joints yourself

```python
import math
from stm32h7_driver import GimbalDriver, DriverError

with GimbalDriver('COM5') as g:            # connecting sends ESTOP; closing sends ESTOP
    g.setup_rig()                          # all three axes, saved calibration, no motion
    for axis in (1, 2, 3):
        g.enable(axis)                     # each holds where it is
    level = (0.0, math.radians(90), math.radians(45))
    g.targets(*level, rates=(0, 0, 0))     # absolute joint angles, radians
    # Tracking: send positions plus their rates (rad/s) every frame. The board
    # follows the rate between updates, extrapolating up to 100 ms.
    g.targets(0.2, level[1], level[2], rates=(0.6, 0, 0))
    print(g.positions())
```

You are then responsible for what `gimbal_pointing` does for you: keep
joint speed and acceleration sensible, send a target or PING at least once
a second (the driver PINGs every 250 ms on its own), watch `positions()`
for faults, and **bring the arm back to rest before disabling**. A released
joint swings to its rest angle under gravity.

### `GimbalDriver` reference

| Method | Meaning |
|---|---|
| `GimbalDriver(port)` | Open the port, send ESTOP, start the 250 ms PING heartbeat. Use as a context manager: exit sends ESTOP and closes. |
| `setup_rig(home=None, enable=False)` | Set up all three axes from `motor_profiles.AXIS_PROFILES` (pole pairs, voltage caps, tuned gains), load each saved calibration (no motion) and set each axis to its rest angle. `home=(rad, rad, rad)` overrides the rest angles. Checks firmware ≥ 18 first. |
| `setup_motor(axis, profile, **overrides)` | One axis from a named profile, e.g. `setup_motor(3, 'fit1036_joint')`. Overrides replace single values: `volts=4`, `home=0.0`, `recalibrate=True`. |
| `setup_axis(axis, **settings)` | One axis from explicit settings (see the docstring). The defaults are a bare FIT1036, not the rig's tuned profiles: prefer `setup_rig` / `setup_motor`. |
| `enable(axis)` / `disable(axis)` | Start holding the current angle / remove drive. |
| `targets(a1, a2, a3, rates=None)` | Set all three targets in one atomic command. `None` leaves an axis untouched. Rates (rad/s) feed the velocity loop and the 100 ms extrapolation. |
| `target(axis, value, rate=None)` | One axis. |
| `positions()` | Fast feedback for all axes: list of `{position, velocity, enabled, fault}`. |
| `status(axis)` | Every status field of one axis as strings (gains, caps, encoder counters, loop timing). |
| `info()` | Firmware fields, e.g. `version` (int), `board`, `continuous_voltage`. |
| `estop()` | Disable every axis and latch the stop. |
| `command(line, expected=None)` | Send any [board command](COMMANDS.md) and wait for its reply. |
| `close()` | ESTOP and close the port. |

Errors raise `DriverError`: a rejected command (`ERR ...`), a fault event,
a reply timeout (3 s) or a lost link. On an error during a command the
driver sends ESTOP before raising.

**Calibration.** `setup_*` loads the electrical calibration saved in the
Teensy's EEPROM, so nothing moves. If an axis has none it calibrates,
which sweeps that motor (needs the joint free to move), and saves the
result. Pass `recalibrate=True` after changing a motor, its phase wiring
or its magnet.

**Stops.** Every new connection starts in ESTOP, and setup clears it
(`CLEARSTOP`). Don't automate setup to clear a stop that a person
triggered.

## Kinematics (`pointing_ik`)

| Function | Meaning |
|---|---|
| `Geometry()` | The rig's kinematic model; `Geometry.load(path)` / `.save(path)` for `pointing_geometry.json`. Fields: tilts, joint signs, motor `polarity`, `limits_deg`, `reference_deg` (the rest pose), `reference_el_deg` (camera elevation there, −90 = down), `rest_deg`, weights. |
| `direction(az, el)` | Unit vector for an azimuth/elevation (radians). |
| `az_el(v)` | Back to (azimuth, elevation). |
| `forward(geom, q)` | Where joint angles `q` point the camera (unit vector). |
| `roll(geom, q)` | Camera roll at `q` (radians, 0 = upright). |
| `solve(geom, target, q0, seeds=True, roll_target=0.0)` | Joint angles pointing at `target`, starting from `q0`. Returns `(q, residual)`; `residual` is the angle (rad) to the best reachable aim. `seeds=False` searches only near `q0` (use while tracking to avoid branch jumps). |

Model angles equal motor angles while `polarity` is (1, 1, 1), which is the
rig's setting.

## Settings (`motor_profiles`)

| Name | Meaning |
|---|---|
| `SUPPLY_V` | The motor supply, 20 V. The firmware converts every voltage, caps included, with it: it must match the real supply. |
| `AXIS_PROFILES` | Profile per axis: `gm5208_base`, `gm5208_joint`, `fit1036_joint`. |
| `PROFILES` | Pole pairs, voltage cap, speed cap, calibration voltage, gains, filter, brake and `home_deg` per profile. Gains were retuned with the camera weight on 2026-12-04 ([VALIDATION.md](VALIDATION.md)). |
| `AXIS_HOME_DEG` | Rest angle per axis: {1: 0, 2: 90, 3: 45}. |
| `AXIS_VOLTAGE_CAPS` | Firmware caps per axis (continuous, timed burst). |

## Lower level (`usb_control`)

`MotorLink(port, on_line=print)` is the raw line link underneath
`GimbalDriver`: it sends ESTOP on open and close and PING every 250 ms.
`python usb_control.py --port COM5` is an interactive console for typing
[board commands](COMMANDS.md).

## Scripts written before 2026-12-07

Setup used to call wherever an axis sat at connect 0. It now reads the
rest pose as (0, 90°, 45°), so the same setup call gives different joint
angles:

- Scripts that move **relative to where they start** (read `positions()`
  first and add offsets) work unchanged.
- Scripts that send **absolute angles assuming 0 at rest**, such as
  `targets(0, 0, 0)`, now drive M2 about 90° and M3 45° away from rest.
  Either add the rest angles (`motor_profiles.AXIS_HOME_DEG`, in degrees)
  to the targets, or pass `home=0.0` to `setup_motor` for the old
  behaviour. The one-off scripts under `logs/` are written the old way:
  don't re-run them unchanged.
- `setup_axis()` without `supply=` now configures 20 V (it was 12 V, which
  let about 1.7× the intended voltage through on this rig).
- The installed package is now `toad-gimbal-driver` (module names are
  unchanged). If `toad-stm32h7-driver` is installed, uninstall it first.

## Rules that keep the rig safe

- Connect with the rig at rest (0, 90°, 45°).
- One program per serial port.
- The firmware disables every axis 1 s after the last PING or target. The
  driver's heartbeat covers this while the object is open.
- Release only at rest. ESTOP and faults remove drive immediately: M2 and
  M3 then swing to rest, and a falling M2 can spin the unpowered base.
- Nothing measures current or temperature. The voltage caps are the only
  limit. Feel the motors during long holds away from rest.
