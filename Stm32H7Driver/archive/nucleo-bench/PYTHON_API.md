# USB master interface

Install from the The Toad project root with the Python environment used by the
master controller.

```powershell
python -m pip install -e .\Stm32H7Driver
```

The gimbal is the three-axis Teensy 4.1 rig (firmware 18, 20 V): axis 1
base, axis 2 first joint, axis 3 second joint. Start with it at rest (base
at cable-neutral, M2 on its counterweight, M3 balanced): that is the
level-ahead pose, joint angles (0, 90, 45) deg.

```python
import math
from stm32h7_driver import GimbalDriver

with GimbalDriver("COM5") as gimbal:          # closes with ESTOP
    gimbal.setup_rig()                         # all 3 axes, saved calibration, no motion
    for axis in (1, 2, 3):
        gimbal.enable(axis)                    # each holds where it is
    level = (0.0, math.radians(90), math.radians(45))
    gimbal.targets(*level, rates=(0, 0, 0))    # absolute joint angles, radians
    # Tracking loop: send the joint angles and their rates each frame
    # (pointing_ik.solve turns an az/el direction into joint angles).
    gimbal.targets(0.2, level[1], level[2], rates=(0.6, 0, 0))
    print(gimbal.positions())
```

The first setup calibrates and saves electrical zero and direction in flash.
Later setups load the record for that axis and pole count without a sweep.
Saved records survive reset and ordinary ST-LINK uploads. A full chip erase
clears them. The reserved flash sector holds 4096 distinct saves across all
axes. Repeated saves of the current record use no extra slots.
Use `setup_motor(n, profile, recalibrate=True)` after changing the motor, phase
wiring, or encoder alignment. Setup tells each axis what angle it is at now:
the profile's `home_deg` (`motor_profiles.AXIS_HOME_DEG`: 0, 90, 45 on the
rig), or `home=` in radians; generic profiles read 0 where they are.
In the USB console, use `SAVE_CAL 1` after a successful `CAL 1`, or
`LOAD_CAL 1` after configuring the axis and clearing its fault.

Keep the context open for as long as the master controls the gimbal.
Use the board's serial device path on Linux. The master, bench runner and GUI
need exclusive access to that port.

| API | Use |
|---|---|
| `setup_axis(axis, ...)` | Apply the 12 V, 11-pole-pair profile, set gains and limits, calibrate, and zero. Defaults to 6 V in FULL power mode (the continuous firmware ceiling, matching DFRobot's example), 8 rad/s (about 460°/s) and disabled after calibration. Gains default to velocity PI 0.4/8 and position P 60, with feed-forward on (`ff_gain=1`) and the braking curve off (`brake=0`; the base profile uses 20 rad/s²); `i2c_hz=100000` slows a marginal encoder bus. |
| `setup_rig(home=None, enable=False)` | Set up all three rig axes with their `AXIS_PROFILES` (retuned gains, voltage caps) at the rest pose (0, 90, 45) deg; `home=(rad, rad, rad)` overrides. |
| `setup_motor(axis, profile, **overrides)` | `setup_axis` with a `motor_profiles.py` entry: `setup_motor(2, 'gm5208_joint')`. Overrides replace single values, e.g. `volts=3` or `home=0.0`. |
| `setup_axis(axis, mode="VEL")` | Prepare an axis for targets in rad/s. Position mode uses radians. |
| `enable(axis)` / `disable(axis)` | Enable or stop the selected axis. |
| `estop()` | Stop all axes and latch the board's stop state. |
| `target(axis, value, rate=None)` | Send a target and wait for acknowledgement. In POS mode, pass the tracked object's angular rate (rad/s) as `rate`: it feeds the velocity loop and the board extrapolates the target for up to 100 ms between updates. |
| `targets(a, b, c, rates=None)` | Update all three axes in one atomic command (the normal call on the rig). `None` leaves an axis untouched. |
| `positions()` | Compact feedback for all axes: list of `{position, velocity, enabled, fault}`. Much shorter than `status()`. |
| `status(axis)` | Return the board's status fields as a dictionary of strings. |
| `command(line, expected=...)` | Send a board command directly. Defaults to expecting `OK <command>`. |

Configure all connected axes before enabling any of them. For a single axis,
`setup_axis(1, enable=True)` combines setup and enable. Enable the weak-field
override only for the tested encoder configuration. An accepted command
confirms the board received it. Use status feedback to check motion. Command
faults raise `DriverError`. USB heartbeats run in the serial client, and closing
the session sends ESTOP.

See [COMMANDS.md](COMMANDS.md) for firmware commands and bench procedures.
