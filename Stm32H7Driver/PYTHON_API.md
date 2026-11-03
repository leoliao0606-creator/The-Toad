# USB master interface

Install from the The Toad project root with the Python environment used by the
master controller.

```powershell
python -m pip install -e .\Stm32H7Driver
```

```python
from stm32h7_driver import GimbalDriver

with GimbalDriver("COM4") as gimbal:
    # Leave the rotor free. This macro moves it during calibration.
    gimbal.setup_axis(1, allow_weak=True)
    gimbal.enable(1)
    gimbal.target(1, 0.10)  # radians from the calibrated zero
    # Tracking loop: send the object's angle and its angular rate each frame.
    gimbal.target(1, 0.12, rate=0.6)
    print(gimbal.positions()[0])
```

The first setup calibrates and saves electrical zero and direction in flash.
Later setups load the record for that axis and pole count without a sweep.
Saved records survive reset and ordinary ST-LINK uploads. A full chip erase
clears them. The reserved flash sector holds 4096 distinct saves across all
axes. Repeated saves of the current record use no extra slots.
Use `setup_axis(1, recalibrate=True)` after changing the motor, phase wiring,
or encoder alignment. The macro sets position zero at the current shaft angle.
In the USB console, use `SAVE_CAL 1` after a successful `CAL 1`, or
`LOAD_CAL 1` after configuring the axis and clearing its fault.

Keep the context open for as long as the master controls the gimbal.
Use the board's serial device path on Linux. The master, bench runner and GUI
need exclusive access to that port.

| API | Use |
|---|---|
| `setup_axis(axis, ...)` | Apply the 12 V, 11-pole-pair profile, set gains and limits, calibrate, and zero. Defaults to 6 V in FULL power mode (the continuous firmware ceiling, matching DFRobot's example), 8 rad/s (about 460°/s) and disabled after calibration. Gains default to velocity PI 0.4/8 and position P 60, with feed-forward on (`ff_gain=1`); `i2c_hz=100000` slows a marginal encoder bus. |
| `setup_axis(axis, mode="VEL")` | Prepare an axis for targets in rad/s. Position mode uses radians. |
| `enable(axis)` / `disable(axis)` | Enable or stop the selected axis. |
| `estop()` | Stop all axes and latch the board's stop state. |
| `target(axis, value, rate=None)` | Send a target and wait for acknowledgement. In POS mode, pass the tracked object's angular rate (rad/s) as `rate`: it feeds the velocity loop and the board extrapolates the target for up to 100 ms between updates. |
| `targets(a, b, c, rates=None)` | Update several axes in one atomic command. `None` skips an axis, e.g. `targets(pan, tilt, None)` on a two-axis rig. |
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
