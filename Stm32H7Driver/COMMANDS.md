# Gimbal control and stress-test guide

Firmware 12 · NUCLEO-H753ZI · Mini v1 · 4015 / 11 pole pairs · AS5600.
The tested supply configuration is 12 V. All settings/calibration are volatile.

## Launch

In **PowerShell**, not at the board's `>` prompt:

```powershell
cd "C:\Users\isaia\OneDrive - Olin College of Engineering\Academics\Fall 26\PIE\The-Toad-main\Stm32H7Driver"
$py = "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
& $py .\usb_control.py --list
& $py .\usb_control.py --port COM4
```

Optional GUI:

```powershell
& $py .\usb_control.py --port COM4 --gui
```

Only one program can own COM4. Enter `QUIT` before switching. Every connection
and normal exit sends ESTOP. The host sends a heartbeat every 250 ms; the device
disables active motion after 1 second without one. GUI setup leaves the motor
disabled: apply settings, calibrate, wait for CAL DONE, then choose a test.

## One main stress-test runner

Preview a plan without opening a port or moving anything:

```powershell
& $py .\stress_test.py --port COM4 --allow-weak
```

Short suite (PID, position, snapping, sine tracking, RPM):

```powershell
& $py .\stress_test.py --port COM4 --allow-weak --quick --max-rpm 60 --run
```

Full normal suite, followed by a prompted hand holding test:

```powershell
& $py .\stress_test.py --port COM4 --allow-weak --manual-hold --run
```

Extended example, with confirmation of the range and a stopped heat-check
prompt before each voltage stage above 3 V:

```powershell
& $py .\stress_test.py --port COM4 --allow-weak --max-voltage 5 --max-rpm 300 --run
```

Run selected families:

```powershell
& $py .\stress_test.py --port COM4 --allow-weak --tests rpm --max-rpm 120 --run
& $py .\stress_test.py --port COM4 --allow-weak --tests position,snap --angle-deg 45 --repeats 5 --run
& $py .\stress_test.py --port COM4 --allow-weak --tests noise --manual-hold --run
```

For a short torque comparison on the bare rotor, use the 15-second sequence
with an 8-second 3 V reference, 5 seconds disabled, and a 2-second 5 V
burst. Both holds use travel and measured-speed trips. The stage durations
exclude calibration and command overhead.

```powershell
& $py .\stress_test.py --port COM4 --allow-weak --tests noise --manual-hold --hold-burst --max-voltage 5 --run
```

`--tests noise` alone checks the disabled encoder without calibration/motion.
`--manual-hold` adds a guided window. `--axis 2`/`--axis 3` selects another wired
axis; these axes are not yet bench validated. `--confirm-extended` explicitly
approves the stated extended range for automation, but does not bypass the
higher-voltage stopped heat checks. `--output path` must be a new directory.

Each run saves a new `logs/stress-suite-.../` directory:

- `protocol.txt`: exact commands, replies and faults.
- `telemetry.csv`: 50 Hz samples tagged by stage.
- `result.json`: settings, metrics, selected PID, failures and limitations.
- `report.html`: local report with expandable target/measured plots.

The runner ends under ESTOP, restores the accepted controller, and lowers the
operating cap to at most 3 V. Automated motions use device-timed TEST commands,
never unbounded ENABLE. A device fault stops the suite; it does not automatically
clear faults and retry harder tests.

## Measurements

| Test | Reports | Meaning |
|---|---|---|
| Encoder | Noise, bus/sequence integrity | Gate before automatic movement |
| PID search | Six-second reversals at up to 19.1 RPM, 5° position steps at 1 V, and an independent negative-step confirmation | Gains for the tested unloaded operating point |
| RPM | Both directions, plateau mean/RMS error/ripple, 90% rise, stop response | Highest tested tracking RPM at each voltage, not a certified mechanical maximum |
| Position | Bidirectional steps/returns, terminal error, overshoot, settling, error dispersion | Relative to the same AS5600; external absolute accuracy is unmeasured |
| SNAP | Positive angle, opposite angle, return | Direction-change response and settling |
| Sine | 0.25, 0.5, 1 and 2 Hz: RMS/peak error, amplitude ratio, approximate lag | Bare-rotor gimbal tracking |
| Hand HOLD | Deflection, final error, recovery after peak, voltage saturation | Subjective holding-strength comparison; applied torque is unmeasured |

Acceleration uses 100 ms finite differences. Transient timing and lag have
approximately 20 ms sample resolution; logging does not resolve high-frequency
vibration. Hand recovery is measured after peak deflection; release time is not
instrumented. Position repeatability means dispersion of terminal errors across
relative moves and returns, not repeat visits to an external absolute landmark.

The PID search records a separate 7.64 RPM reversal when the tuning target is
higher. A tracking miss there remains in the report. After a successful gain
search, the RPM sweep tests at least through the tuning speed even if both of
the lowest targets miss. Oscillation or device faults still stop the suite.

Current, actual supply voltage, temperature and the driver fault pin are not
measured. q voltage is a requested command. Weak AS5600 field remains recorded.
A healthy encoder/USB reply does not establish healthy motor power or current.

## Ranges and drive modes

- Continuous ENABLE, untimed TEST and NO_MOTION_GUARD holds: at most **6.0 V
  q-axis voltage**. This matches DFRobot's FIT1036 example (6 V on 12 V). At a
  stall, 6 V draws about 0.8–1.7 A, versus the 0.65 A rating at 12 V. Check
  motor temperature during long stalled holds.
- Extended TEST: up to **8.0 V**; above 6 V, at most **2000 ms**, then at least
  **5000 ms** before another TEST. The device enforces both. Above 6.93 V this
  needs a supply above 12 V. The pause is not temperature regulation.
- Calibration alignment voltage: at most 3 V.
- `stress_test.py` keeps its own stricter bench policy: it confirms stages
  above 3 V and tops out at 5 V.
- Reference ceiling: **80 rad/s**, about **764 RPM**. The runner accepts RPM
  targets through 700 RPM; actual tracking can fail well below this.
- TEST guard bounds: up to 500 rad travel and 100 rad/s measured-speed abort.
  Speed violations persisting 20 ms stop the test. Travel is relative to test
  start. Abort thresholds are not physical stops or guaranteed braking distances.

POWER HALF uses the proven half-supply driver ceiling; FULL permits full-supply
PWM calculations. Both use SVPWM. The pinned implementation needs approximately
`Vq <= driver_voltage_limit / sqrt(3)` to avoid phase clipping: 3.46 V in HALF
mode at 12 V, or 6.93 V in FULL. FULL is the SimpleFOC library default and is
what `setup_axis` uses. Changing POWER invalidates calibration; `LOAD_CAL`
restores it, since the electrical zero is unaffected. The runner chooses FULL for a ceiling above 3 V,
then aligns at 1 V. This changes PWM common-mode/headroom, not the Mini's
three-PWM input interface.

Above 3 V or 120 RPM requires host confirmation. Tests assume a bare rotor with
unrestricted turns in both directions. Inspect the stopped motor/driver between
higher-voltage stages: the wiring provides no temperature measurement. Voltage
mode does not implement measured current limiting; see
[SimpleFOC voltage mode](https://docs.simplefoc.com/voltage_torque_mode) and the
[DRV8313 data sheet](https://www.ti.com/lit/ds/symlink/drv8313.pdf).

## Board commands

At `>` or in the GUI command box. Angles/velocities are mechanical radians and
rad/s; `RPM = rad/s * 9.5493`.

| Command | Meaning |
|---|---|
| `ESTOP` | Disable all axes and latch stop |
| `CLEARSTOP` | Unlatch stop; does not configure/calibrate/enable |
| `CLEAR 1` | Recheck encoder and clear an axis fault while disabled |
| `STATUS 1` / `STATUS` | One/all axes: settings, faults, calibration, position/speed |
| `INFO` / `HELP` | Firmware capabilities / syntax |
| `ALLOWWEAK 1 ON` | Accept weak field; changing policy invalidates calibration |
| `CONFIG 1 12 11` | Supply V and pole pairs; invalidates calibration |
| `POWER 1 HALF` / `POWER 1 FULL` | Driver PWM range; changing it invalidates calibration |
| `LIMIT 1 3 4 1` | Operating voltage cap, reference speed cap, alignment V |
| `PID 1 VEL 0.4 8 0 1000` | Velocity P, I, D, output slew V/s (bench-tuned bare-rotor default) |
| `PID 1 POS 60 0 0 0` | Position P, I, D, output slew rad/s²; 0 disables slew limiting |
| `FILTER 1 0.01` | Velocity low-pass time constant in seconds |
| `SENSOR_DT 1 0.005` | Minimum velocity-estimator interval in seconds |
| `MODE 1 POS` / `MODE 1 VEL` | Continuous-control mode, changed while disabled |
| `CAL 1` | Energized alignment; wait for EVENT CAL 1 DONE |
| `SAVE_CAL 1` | Save the calibrated electrical zero and encoder direction to flash with all axes disabled |
| `LOAD_CAL 1` | Restore saved electrical calibration after CONFIG and CLEAR without moving the rotor |
| `ZERO 1` | Present angle becomes zero while disabled; does not calibrate |
| `ENABLE 1` | Continuous hold or zero velocity; voltage must be <=6 V |
| `TARGET 1 0.2` | Enabled target: radians in POS, rad/s in VEL |
| `TARGET 1 0.2 1.5` | POS mode only: target 0.2 rad moving at 1.5 rad/s. The rate feeds the velocity loop and the board extrapolates the target for up to 100 ms, then holds |
| `TARGETS 0.1 0.2 -` | Atomic targets; `-` skips an axis, so only the named axes must be enabled |
| `TARGETS 0.1 0.2 - 1.5 -0.3 -` | Atomic targets with rates (rad/s); a skipped axis takes `-` as its rate |
| `POS` | Compact feedback: three positions, three filtered velocities, enabled flags (e.g. `100`), three fault names |
| `FFGAIN 1 1` | Scale applied to target-rate feed-forward, 0–1.5 (0 disables it); also used by TEST SINE |
| `I2CHZ 1 [100000|400000|1000000]` | Read or change one encoder bus clock with all axes disabled; boot default is 400 kHz |
| `DISABLE 1` | Stop one axis |
| `GUARD 1 2 10` | TEST-only abort envelope: 2 rad from start, 10 rad/s measured |
| `TEST 1 SPEED 5 3000` | Timed 5 rad/s speed step and stop |
| `TEST 1 REV 5 3000` | Timed +5 / -5 rad/s reversal and stop |
| `TEST 1 STEP 0.5 4000` | +0.5 rad from test start, then return |
| `TEST 1 SNAP 0.5 4000` | +0.5, -0.5 rad, then return |
| `TEST 1 SINE 0.15 6000 1` | 0.15 rad amplitude, 6 seconds, 1 Hz |
| `TEST 1 HOLD 0 15000` | Hold starting position for 15 seconds with the configured motion guards |
| `TEST 1 HOLD 0 15000 NO_MOTION_GUARD` | Timed hand hold at up to 6 V with travel and measured-speed trips disabled |
| `STREAM 1 50 5000` | 50 Hz telemetry for 5 seconds; duration max 35 seconds |
| `STREAM OFF` | Stop telemetry |
| `DIAG 1` / `SCAN 1` | Disabled encoder/bus diagnosis / I2C scan |
| `PWMTEST 1` | Passive 25/50/75% logic test, EN low; disconnect motor power first |
| `PWMHZ 1 [24000|25000|32000]` | Read or change the axis 1 carrier with all axes disabled. A change invalidates calibration. Axis 1 boots at 24 kHz. |
| `OPEN 1 1.0 1.4` | One commanded turn, 1 V, 1.4 rad/s, no encoder/PID feedback |
| `TRIAL 1 POS 0.06 5000` | Legacy small trial with separate fixed guards |
| `HOLD 1 15000` | Legacy hold with separate fixed 30° / 5 rad/s guards |

TEST needs all axes disabled, valid configuration/calibration and cleared faults.
It disables at its deadline even if the host stalls. Settings freeze during
TEST; status, telemetry, heartbeat and stop remain available. GUARD affects TEST,
not legacy TRIAL/HOLD or continuous ENABLE. ENABLE has no TEST travel/speed/timer.

## Buzz comparison

Use the USB console. The 1 V open-loop sweep has a half-second stationary hold
at each end. Keep the supply and motor wiring fixed while comparing carriers.
Wait for `EVENT OPEN 1 DONE` after each turn.

```text
CLEARSTOP
CONFIG 1 12 11
POWER 1 HALF
LIMIT 1 1 0.5 1
PWMHZ 1 25000
OPEN 1 1.0 0.8
```

Repeat `OPEN 1 1.0 0.8` after selecting `PWMHZ 1 24000`, then
`PWMHZ 1 32000`. Compare the pitch and loudness during the last stationary
hold. The reply reports the timer clock and register settings. A frequency
measurement at the Mini's IN pins checks the physical signal. Use
`PWMHZ 1 24000` to restore the quiet axis 1 setting. Run CAL before
closed-loop motion.

## Manual setup and hand holding

Bench-tuned bare-rotor gains (firmware 12, 400 kHz encoder bus); retune with
the payload mounted. Enter this setup after reset/flash:

```text
ESTOP
CLEARSTOP
ALLOWWEAK 1 ON
CLEAR 1
LIMIT 1 1 0.5 1
CONFIG 1 12 11
POWER 1 HALF
LIMIT 1 3 2 1
PID 1 VEL 0.4 8 0 1000
PID 1 POS 60 0 0 0
FILTER 1 0.02
SENSOR_DT 1 0.005
FFGAIN 1 1
MODE 1 POS
CAL 1
```

Leave the rotor free until `EVENT CAL 1 DONE`. Then:

```text
ZERO 1
STREAM 1 50 16000
TEST 1 HOLD 0 15000 NO_MOTION_GUARD
```

Gently twist and release during the window. The test timer, voltage ceiling,
sensor fault shutdown, and USB watchdog remain active. `ESTOP` or
`DISABLE 1` stops early. The guided hand hold in the runner and GUI uses
the same option. Flash the updated firmware before using it.

## Torque and inertia

Hand twisting can compare resistance and recovery, but supplies no numeric
maximum torque: force and moment arm are unknown. Voltage saturation does not
measure torque. A future measured fixture can use a secured lever and known
perpendicular force: `torque_Nm = force_N * arm_m`. A hanging mass with a
horizontal lever gives approximately `mass_kg * 9.80665 * arm_m`. Report the
largest load meeting a stated angle tolerance, voltage and duration; a continuous
rating additionally needs thermal testing.

The suite reports acceleration/braking, not absolute inertia. Inertia needs known
applied torque or a controlled added-inertia experiment. Seller torque ratings
and hand resistance are never substituted for measurements in the reports.

## Rebuild

Close serial programs, then run in PowerShell:

```powershell
.\build.ps1 -Flash
& $py -m unittest discover -s tests -v
```

Flash resets settings/calibration. The stress runner configures and calibrates;
the manual console needs the setup above.

