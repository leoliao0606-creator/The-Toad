# Board commands

The firmware's serial command set (firmware 18, Teensy 4.1). Most work goes
through the [Python API](PYTHON_API.md). This page is for the interactive
console, `GimbalDriver.command()` and debugging.

## Talking to the board

- The Teensy's own USB port is a serial port: `COM5` on the bench PC,
  `/dev/ttyACM0` on Linux. 115200 8N1, one ASCII command per line, ending
  in a newline. Only one program may hold the port.
- Console: `python usb_control.py --port COM5`. It sends ESTOP when it
  connects and when it exits, and PING every 250 ms while you type. Type
  `QUIT` to leave. `python usb_control.py --port COM5 --gui` opens a
  one-axis setup and test panel.
- Every reply is one complete line starting `OK`, `ERR`, `STATUS`, `INFO`,
  `POS`, `DATA`, `EVENT`, `READY`, `HELP` or `PONG`. A malformed or
  out-of-range command gets `ERR ...` and does nothing.
- Axes are 1 (base), 2 (first joint), 3 (second joint). Angles are
  mechanical radians and speeds rad/s (RPM = rad/s × 9.549).
- **Heartbeat:** 1 s after the last `PING` or accepted `TARGET`/`TARGETS`/`ENABLE`,
  every enabled axis is disabled with a `COMMAND_TIMEOUT` fault. `STATUS`
  and `PID` don't count.
- **Boot:** every axis starts disabled and unconfigured. Configuration, gains and the angle origin live in RAM. Only the
  electrical calibration (`SAVE_CAL`) survives a reset, in the Teensy's
  EEPROM.

## Rig setup by hand

What `GimbalDriver.setup_rig()` sends, from `motor_profiles.py`. Start
with the rig at rest: base at cable-neutral, M2 on its counterweight at
90°, M3 balanced at 45°. The `ZERO` lines tell each axis that angle;
plain `ZERO 2` would call 90° zero.

```text
CLEARSTOP
ALLOWWEAK 1 OFF
CLEAR 1
LIMIT 1 1 0.5 1
CONFIG 1 20 7
POWER 1 FULL
LIMIT 1 10 6 2
PID 1 VEL 10 3.3 0 1000
PID 1 POS 25 0 0 0
FILTER 1 0.02
SENSOR_DT 1 0.005
FFGAIN 1 1
BRAKE 1 20
MODE 1 POS
LOAD_CAL 1
ZERO 1
ALLOWWEAK 2 OFF
CLEAR 2
LIMIT 2 1 0.5 1
CONFIG 2 20 7
POWER 2 FULL
LIMIT 2 11.5 6 6
PID 2 VEL 3 10 0 1000
PID 2 POS 25 0 0 0
FILTER 2 0.02
SENSOR_DT 2 0.005
FFGAIN 2 1
BRAKE 2 20
MODE 2 POS
LOAD_CAL 2
ZERO 2 1.570796
ALLOWWEAK 3 ON
I2CHZ 3 400000
CLEAR 3
LIMIT 3 1 0.5 1
CONFIG 3 20 11
POWER 3 FULL
LIMIT 3 6 8 1
PID 3 VEL 0.9 4 0 1000
PID 3 POS 30 0 0 0
FILTER 3 0.02
SENSOR_DT 3 0.005
FFGAIN 3 1
BRAKE 3 0
MODE 3 POS
LOAD_CAL 3
ZERO 3 0.7853982
```

Then `ENABLE 1`, `ENABLE 2`, `ENABLE 3`: each holds where it is. Move with
`TARGETS 0 1.5708 0.7854` (the rest pose) and keep a PING or target going.

- If `LOAD_CAL n` answers `ERR NO_SAVED_CAL`, run `CAL n` (the motor
  sweeps, so the joint must be free), wait for `EVENT CAL n DONE`, then
  `SAVE_CAL n`.
- The first `LIMIT n 1 0.5 1` drops to a cap that every supply and power
  setting accepts before `CONFIG`/`POWER` change. Keep that order.
- `CONFIG` must state the real supply (20 V). The firmware turns voltages
  into PWM duty with it, caps included.

## Command reference

### Session and safety

| Command | Meaning |
|---|---|
| `PING` | Refresh the heartbeat; replies `PONG` |
| `ESTOP` | Disable every axis and latch the stop |
| `CLEARSTOP` | Unlatch the stop (all axes stay disabled); a remaining sensor or driver fault comes back |
| `CLEAR n` | Recheck the encoder and clear axis n's fault, axis disabled. Also resets `worst_us` and the encoder gap counters |
| `DISABLE n` | Remove drive from axis n; also aborts a calibration or test on it |
| `INFO` | Firmware version, board, encoders, voltage caps and capabilities, e.g. `INFO THREE_AXIS_FOC version=18 ... board=TEENSY41 continuous_voltage=10,11.5,6 ... pwm=center,center,center pwm_hz=25000,25000,25000 i2c_filter=15`. `pwm=fast8bit` means the Teensy PWM backend wasn't linked (audible 4.48 kHz) |
| `HELP` | Syntax summary |

### Configuration (all axes disabled unless noted)

| Command | Meaning |
|---|---|
| `CONFIG n 20 7` | Supply volts (8–30) and pole pairs (GM5208 7, FIT1036 11). Invalidates calibration |
| `POWER n FULL` / `HALF` | PWM range: FULL uses the whole supply (needed above about 5.8 V at 20 V). Invalidates calibration; `LOAD_CAL` restores it |
| `LIMIT n V rad_s align_V` | Voltage cap (up to the axis's burst cap), position-move speed cap (up to 80 rad/s) and calibration voltage (up to the axis's align cap). The voltage must also fit the PWM headroom: supply/√3 in FULL, 11.5 V at 20 V |
| `PID n VEL P I D ramp` | Velocity loop: volts per rad/s; ramp = output slew V/s (0 = none). Can change while enabled |
| `PID n POS P I D ramp` | Position loop: rad/s per rad; ramp in rad/s² (0 = none). Can change while enabled |
| `FILTER n s` | Velocity low-pass time constant, seconds. Can change while enabled |
| `SENSOR_DT n s` | Minimum velocity-estimator interval, 0.1–10 ms |
| `FFGAIN n g` | Scale on the target-rate feed-forward, 0–1.5 (0 = off) |
| `BRAKE n a` | Braking curve for position moves, rad/s² (0–1000, 0 = off): the speed setpoint is capped at √(2·a·error) + target rate, so big steps stop without overshoot |
| `MODE n POS` / `VEL` | Position or velocity control, axis disabled |
| `ALLOWWEAK n ON` / `OFF` | Accept an AS5600 weak-field flag as a warning. Axis 3 needs ON (its magnet reads weak). Invalidates calibration |
| `I2CHZ n [100000\|400000\|1000000]` | Read or set an I2C encoder's bus clock (axis 3; boot default 400 kHz). PWM-encoder axes reply `not_applicable=1` |

### Calibration and origin

| Command | Meaning |
|---|---|
| `CAL n` | Electrical alignment: the motor sweeps about one electrical turn each way. All axes disabled; wait for `EVENT CAL n DONE` (about 4 s, 6 s maximum) |
| `SAVE_CAL n` | Store the electrical zero and encoder direction in EEPROM |
| `LOAD_CAL n` | Restore them after `CONFIG` and `CLEAR`, without moving |
| `ZERO n [angle]` | The present position reads as `angle` (rad, default 0), axis disabled. Use `ZERO 2 1.570796` and `ZERO 3 0.7853982` at rest |

Position is an unwrapped angle from the latest `ZERO`, `CAL` or `LOAD_CAL`.
It is not a homing to a stop. Multi-turn counting is lost on reset.

### Motion

| Command | Meaning |
|---|---|
| `ENABLE n` | Start holding the present angle (POS) or zero speed (VEL). Needs configuration, calibration, no fault, no ESTOP, and `LIMIT` voltage at or below the axis's continuous cap |
| `TARGET n x` | Position (rad) or speed (rad/s), by mode. Positions are bounded to ±1000 rad, a numeric guard only |
| `TARGET n x rate` | POS only: target x moving at `rate` rad/s. The rate feeds the velocity loop and the board extrapolates the target for up to 100 ms, then holds |
| `TARGETS a b c` | All three at once, checked before any is applied; `-` skips an axis |
| `TARGETS a b c ra rb rc` | With rates; a skipped axis takes `-` as its rate |

### Feedback

| Command | Meaning |
|---|---|
| `POS` | Compact: three positions, three filtered velocities, enabled flags (e.g. `111`), three fault names |
| `STATUS` / `STATUS n` | Every setting and counter of all or one axis: `fault`, `calibrated`, `enabled`, `pos`, `vel`, `target`, `vlim`, gains, `filter`, `loop_us`, `worst_us`, `tx_dropped`, `encoder`, `brake`, and for axis 3 `enc_misses`, `enc_rejects`, `enc_gap_max_us`, `bus_resets` |
| `STREAM n hz ms` | Telemetry for one axis, up to 50 Hz and 35 s, enabled or not |
| `STREAM OFF` | Stop telemetry |

`DATA` lines from `STREAM`: axis, sequence, board ms, position, raw
velocity, filtered velocity, target, commanded q voltage, enabled, magnet
status, I2C errors, loop µs, dropped messages, sensor-check pass. There is
no current measurement; q voltage is the command.

### Bounded tests (all axes disabled to start)

Timed tests end and disable on their own, even if the host stalls. Use
them before an open-ended `ENABLE` on a new or retuned axis.

| Command | Meaning |
|---|---|
| `GUARD n travel_rad speed_rad_s` | Abort envelope for the next tests: travel from test start and measured speed (persisting 20 ms). Up to 500 rad, 100 rad/s |
| `TEST n STEP a ms` | +a rad from the start, then back |
| `TEST n SNAP a ms` | +a, −a, then back |
| `TEST n SINE a ms hz` | Sine of amplitude a |
| `TEST n SPEED w ms` / `REV w ms` | Speed step / +w then −w |
| `TEST n HOLD 0 ms [NO_MOTION_GUARD]` | Hold the start angle (up to 30 s); the option drops the travel and speed trips, at or below the continuous cap |
| `TRIAL`, `HOLD`, `OPEN` | Older commissioning tests with fixed guards; `OPEN n [V [rad_s]]` turns one revolution open-loop with no encoder, 0.3–1.5 V |

A test may use a `LIMIT` voltage above the continuous cap (up to the burst
cap) for at most 2 s, then the axis needs 5 s off before another such test.

### Diagnostics (axis disabled)

| Command | Meaning |
|---|---|
| `DIAG n` | Encoder check. PWM encoders (axes 1–2): `frames` must climb, `bad_frames` stay near 0, period about 900–1100 µs. AS5600 (axis 3): use `ack_0x36` and `status`; `raw` and `angle` should match and `cross_check=1` after setup; `sda_idle`/`scl_idle` read 0 on the Teensy and mean nothing |
| `SCAN n` | I2C addresses answering on axis n's bus (axis 3 only) |
| `PWMTEST n` | 15 s passive output test, EN held low: IN1/2/3 at 25/50/75% duty. Disconnect motor power first |
| `PWMHZ 1` | Reports the PWM carrier (fixed at boot on the Teensy: 24 / 25 / 25 kHz) |

### Sound

| Command | Meaning |
|---|---|
| `TONE n hz V ms [Q\|D]` | Play a tone through an enabled axis's windings, on top of its hold: 50–2000 Hz, up to the axis's continuous cap, 10–3000 ms. `Q` (default) ripples the torque and is loudest; `D` makes no torque |
| `TONE n OFF` | Silence it now |

## Limits the firmware enforces

| Limit | Value |
|---|---|
| Continuous voltage (ENABLE, untimed holds) | Axis 1: 10 V, axis 2: 11.5 V, axis 3: 6 V |
| Timed burst (TEST only, ≤ 2 s, then 5 s off) | 11 V / 11.5 V / 8 V |
| Calibration sweep voltage | 6 V / 8 V / 3 V |
| PWM headroom | supply/√3 = 11.5 V at 20 V in FULL |
| Speed cap | 80 rad/s |
| Heartbeat | 1 s without PING or a target disables enabled axes |
| Target extrapolation | 100 ms, then hold |
| Axis 3 encoder gap | Faults after 10 ms without a good I2C sample (shorter gaps are bridged by extrapolation) |
| Watchdog | Resets the board if the main loop stalls about 1 s |

The voltage caps are the only current limit: nothing measures current or
temperature. ESTOP and faults remove drive; they are not a brake, and a
released joint falls to its rest angle.

## Faults and recovery

| `fault=` | Cause | Recovery |
|---|---|---|
| `ESTOP` | ESTOP command or a new connection | `CLEARSTOP`, then `ENABLE` (setup does this) |
| `COMMAND_TIMEOUT` | No PING or target for 1 s | `CLEARSTOP`, `CLEAR n`, `ENABLE n` |
| `SENSOR` | Encoder read failures, bad magnet or a long gap | Fix wiring or magnet, `CLEAR n` (rechecks), then `LOAD_CAL n` or `CAL n` |
| `CALIBRATION` | `CAL` failed (bad sweep: wiring, pole pairs, magnet, or the joint couldn't move) | Fix the cause, `CLEAR n`, `CAL n` |
| `TRIAL_LIMIT` | A bounded test hit its guard | `CLEAR n`; check the guard and the motion |
| `DRIVER_INIT` | Driver didn't initialize | Check the Mini's power and EN wiring, reset the board |

## Bench tools for a single bare motor

`stress_test.py` (PID search, RPM, steps, sines, hand hold) and
`autotune.py` run one axis through bounded tests and write a report to
`logs/`. They assume a bare rotor that can turn freely in both directions,
so they don't suit the assembled rig (cable wind-up on the base, gravity
on the joints). Preview first without `--run`; each run ends in ESTOP.
`two_axis_test.py --port COM5 --run` drives all three rig axes through
holds, sines and steps around where each rests and reports tracking per
axis.
