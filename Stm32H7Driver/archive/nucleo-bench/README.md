# STM32H7 gimbal motor driver

Use the [Python USB master API](PYTHON_API.md) to configure, calibrate and
command the gimbal from The Toad's controller.

**Current rig (firmware 18):** a three-axis Teensy 4.1 gimbal (base,
first joint, second joint) on a 20 V supply; `GimbalDriver.setup_rig()`
sets it up and RUNBOOK.md has its state. The firmware notes below trace its
history from the two-axis NUCLEO-H753ZI bench.

**Firmware 13** adds per-axis encoders: axis 2 reads an AS5048A over its PWM
lead (GM5208-12, see WIRING.md). `two_axis_test.py` drives two or three axes
at once. `INFO` lists each axis's encoder. The same source also builds for a
Teensy 4.1 (`.uild.ps1 -Board teensy41`).

**Firmware 12:** start with [COMMANDS.md](COMMANDS.md) for the current command
guide, `stress_test.py` suite, optional `usb_control.py --gui` panel, 6 V continuous
ceiling and timed bursts up to 8 V. Firmware 12 adds target-rate
feed-forward with 100 ms extrapolation (`TARGET 1 pos rate`), partial `TARGETS`
for two-axis rigs, a compact `POS` query, per-axis `I2CHZ`, a 400 kHz encoder
bus by default and magnet validation on every sample. See VALIDATION.md for the
bench results. Older commissioning notes below describe earlier limits and
results; they are not a motor capability rating.

Firmware for NUCLEO-H753ZI driving three 4015 gimbal motors through three
SimpleFOC Mini v1 boards, using an AS5600 on a separate I2C bus for each motor.
The Jetson Nano 2GB sends commands through the Nucleo's ST-LINK USB serial port.

Start with [WIRING.md](WIRING.md) for every physical pin and the power setup.
Software is compiled against pinned dependencies: PlatformIO STM32 platform
19.5.0, STM32duino Arduino core 2.12.0 (explicit package pin), SimpleFOC 2.3.5.
The build includes an H753 sampling-time macro compatibility alias for the
library's compiled ADC3 backend; this Mini v1 project does not use current sensing.
The board definition configures the MCU at 400 MHz.
The build enables internal encoder I2C pull-ups and runs each bus at 400 kHz
(firmware 12; `I2CHZ n 100000` falls back per axis). These pulls are reapplied after CLEAR restarts a bus. Pin modes
remain alternate-function open-drain. All axis 1 signals are also available on
the top female Zio headers; see the first table in WIRING.md.

## Build and flash on Windows

From this folder in PowerShell:

```powershell
.\build.ps1          # Compile; copy firmware.bin and firmware.elf into dist/
.\build.ps1 -Flash   # Compile, then upload through the on-board ST-LINK
```

If script execution is restricted, run `powershell -ExecutionPolicy Bypass
-File .\build.ps1` (add `-Flash` to upload). This applies to that process only.
Use `-PythonExe C:\path\to\python.exe` to select Python if needed. Downloads
are cached locally. Python tools live in `.tools/`; on Windows the compiler and
framework cache is `%TEMP%\foc753-<project-hash>` to avoid Windows path-length
failures in STM32's long variant directory names. Build outputs live in `.pio/`.
The Windows helper also creates an unused temporary drive-letter alias for the
project while building and removes it when the command exits. This avoids long
relative include paths inside SimpleFOC; it does not move your project files.
Internet access is required for the first build. Close serial monitors before
flashing. If Windows does not recognize ST-LINK, install ST's ST-LINK USB driver.

OpenOCD is pinned to 3.1200.7. The project pre-build script selects
`swd` for its native ST-LINK driver. This fixes the
`Debug adapter doesn't support 'hla_swd' transport` error caused by the older
PlatformIO board settings. The correction is local to this project.

The platformio.ini is also a complete PlatformIO IDE/CLI project definition.
For direct IDE builds on Windows, place the project in a short directory such
as `C:\foc753`; use build.ps1 when building from this long coursework path.

With STM32CubeProgrammer, the compiled `dist/firmware.bin` is flashed at
**0x08000000** through ST-LINK. The ELF includes the address information.

## Connect over USB

```bash
python3 -m pip install -r requirements.txt
python3 usb_control.py --list
python3 usb_control.py --port /dev/ttyACM0
```

On Windows replace `python3` with your Python executable and the port with the
listed COM port, e.g. `COM5`. The bundled local build dependencies already
include pyserial. On Jetson, use a persistent `/dev/serial/by-id/...` path if
available. If permission is denied, add your Linux user to `dialout`, then log
out and back in. Only one application should own the serial port.

The client sends PING every 250 ms and ESTOP on connection and normal exit.
It first sends a newline so an old partial command cannot consume that ESTOP.
At the `>` prompt enter board commands only. Type QUIT to return to PowerShell
before running commands such as `& $py .\usb_control.py --port COM4`.
The USB client uses Python 3.6-compatible syntax for Jetson Nano's older Python;
the Windows build helper uses its own modern Python installation.
Wait for the board to finish booting (several seconds), then issue CLEARSTOP.
Direct serial-terminal use is possible at 115200 8N1, newline terminated, but
you must send PING or a valid target update at least once per second while
enabled. The bundled console handles PING while you type.

## First axis bring-up

Disconnect the mechanism from loads/hard stops so the axis can move during
alignment. The following example **assumes an actual 12 V motor supply** and
the listing's 11 pole pairs. Change CONFIG for your actual supply.

```text
CLEARSTOP
STATUS
CLEAR 1
CONFIG 1 12 11
LIMIT 1 1.0 2.0 0.7
PID 1 VEL 0.2 0 0 50
PID 1 POS 2 0 0 0
FILTER 1 0.02
MODE 1 POS
CAL 1
```

Wait for `EVENT CAL 1 DONE ...` (around 4 seconds). Calibration ends disabled
and defines the current position as zero. Then:

```text
ENABLE 1
TARGET 1 0.2
STATUS 1
TARGET 1 0
DISABLE 1
```

`0.2` is **0.2 radians**, about 11.5 degrees. ENABLE always starts holding the
current position in POS mode, or at zero speed in VEL mode; stale targets are
discarded. Positive position/velocity follows the calibrated motor direction.
Position uses unwrapped radians relative to the most recent CAL/ZERO, not a
shortest-path wrapped angle. The origin is a software reference, not homing to
a physical end stop. Multi-turn tracking is lost across reset and is unreliable
if a disabled axis is turned too fast to sample correctly.

Repeat for axes 2 and 3 with all motors disabled while changing CONFIG/LIMIT or
calibrating. Each CAL moves only the selected motor, and only one calibration
can run at a time. Free rotor movement is needed to infer direction and check
pole pairs. CAL's electrical sweep is one electrical revolution each way;
at 11 pole pairs this is roughly 33 mechanical degrees per direction. Allow
additional motion while the rotor initially aligns.

If alignment reports BAD_SWEEP, inspect encoder direction/magnet/wiring, phase
connections, pole count, mechanical obstruction, and alignment effort. Increase
alignment voltage only after checking current/temperature; e.g. LIMIT with a
larger alignment value no greater than the phase-voltage limit. Re-run CLEAR
and CAL. There is no guessed calibration offset baked into the firmware.

## Position/velocity and PID commands

All commands are uppercase ASCII, one line each. Axis numbers are 1, 2, 3.
Numbers must be finite. Malformed, oversized, or out-of-range commands return
ERR without executing that command. Replies are complete newline-delimited
lines starting OK, ERR, STATUS, EVENT, READY, HELP, or PONG.

| Command | Meaning |
|---|---|
| `HELP` | List commands |
| `PING` | Refresh global motion watchdog; replies PONG |
| `STATUS` / `STATUS 2` | All axes / one axis, including tuning and loop timing |
| `DIAG 1` | Read-only encoder diagnostics: idle SDA/SCL, 0x36 ACK, three status/raw-angle/AGC/field/config samples; all motors disabled |
| `SCAN 1` | Report responding I2C addresses on one encoder bus (0x06–0x77); all motors disabled |
| `PWMTEST 1` | 15 s passive logic-output test, EN held low: IN1/2/3 duties 25/50/75%; disconnect external motor power |
| `ALLOWWEAK 1 ON` / `ALLOWWEAK 1 OFF` | Accept the weak-field flag as a warning on that axis; axis disabled; default OFF after reset |
| `CONFIG 2 12 11` | Actual supply voltage and pole pairs; all motors must be disabled; invalidates calibration |
| `LIMIT 2 1 2 0.7` | Phase-voltage limit V, speed limit rad/s, alignment voltage V; all disabled |
| `PID 2 VEL 0.2 0 0 50` | Velocity P, I, D, output slew limit V/s |
| `PID 2 POS 2 0 0 0` | Position P, I, D, output slew limit rad/s² |
| `FILTER 2 0.02` | Velocity low-pass time constant, seconds |
| `MODE 2 POS` / `MODE 2 VEL` | Select position / velocity; selected axis disabled |
| `CAL 2` | Bounded nonblocking encoder/motor alignment; all axes disabled |
| `ENABLE 2` | Enable a configured, calibrated, fault-free axis |
| `DISABLE 2` | Remove motor drive; also aborts calibration |
| `ZERO 2` | Set current position as software zero; axis disabled |
| `TARGET 2 0.5` | Position in rad or velocity in rad/s, depending on mode; axis enabled |
| `TARGETS 0.1 0.2 -0.1` | Validate then set targets together; `-` skips an axis (firmware 12) |
| `CLEAR 2` | Clear an axis fault after checking its encoder; axis disabled |
| `ESTOP` | Disable all axes and latch a software stop |
| `CLEARSTOP` | Unlatch software stop; keeps all axes disabled |

The position loop feeds a velocity target to the velocity PID; velocity PID
outputs motor phase voltage. Both loops expose P/I/D independently for each
axis. Start position tuning with I=D=0, tune velocity first, then position.
The initial gains are untested bring-up values. PID/filter changes apply live
between control iterations; large live changes can cause a jolt. Disable the
axis before large tuning changes. A slew value of 0 means no slew restriction.

Voltage limit range is >0 to 8 V (6 V for ENABLE); velocity limit >0 to 80 rad/s; alignment
voltage >0 and <= phase-voltage limit. CONFIG accepts 8–30 V and 1–64 pole pairs.
Position targets are bounded to ±1000 rad; this is a numerical guard, not your
mechanism's travel limit. Velocity targets must stay within that axis's limit.
No physical joint travel limits, limit switches, trajectory planner, or current
feedback are implemented. Choose targets appropriate for the mechanism.

## Three-axis operation

After all three axes have been configured and calibrated individually:

```text
MODE 1 POS
MODE 2 POS
MODE 3 POS
ENABLE 1
ENABLE 2
ENABLE 3
TARGETS 0.1 0.2 -0.1
STATUS
```

MODE can be set independently, so TARGETS may mix position and velocity units
if modes differ. The three target values are committed together, but motor
control computations and I2C reads run sequentially, not simultaneously.

For continuous velocity, DISABLE the desired axis, issue MODE n VEL, ENABLE,
then TARGET n speed. No recalibration is needed for mode switching.

## Automatic commissioning and telemetry (firmware 8)

Firmware 8 supports `OPEN 1 [volts]` after CLEARSTOP and CONFIG. It commands one
mechanical revolution over nine seconds, with half-second holds before/after,
without encoder feedback or PID. Default excitation is 0.7 V; accepted range
is 0.3–1.5 V within the configured motor voltage limit. The 10 s timer, ESTOP and USB
heartbeat stop it. There is no encoder-based travel or speed guard in OPEN.
Actual rotor motion is not verified by this command. It invalidates calibration.
`tools/open_loop_test.py` demonstrates the complete sequence for axis 1.
`tools/record_open_loop.py --volts 1.0` logs the AS5600 as an observer during
the same test, without encoder-based commutation or PID. This explicitly accepts
the weak-field override for measurement, saves 50 Hz angle samples, and reports
start/end displacement. It does not establish independent mechanical accuracy.
Use `--volts 1.0` to select excitation and `--log path` to save protocol output.
SVPWM and the half-supply driver voltage limit match the supplied Arduino sketch.
The passive PWMTEST temporarily uses the full duty range with EN low, then
restores the half-supply driver limit on every stop path.

`CAL` aligns electrical angle and direction; it does not tune PID gains.
`autotune.py` captures motor-disabled encoder noise first and refuses motor
tests if position varies more than 0.0123 rad peak-to-peak or 0.0031 rad standard
deviation. These thresholds are commissioning gates, not accuracy guarantees.
Weak-field acceptance remains explicit, per axis and volatile.

Close other serial consoles first. Noise measurement only (no motor enable):

```powershell
& $py .\autotune.py --port COM4 --axis 1 --allow-weak
```

Calibration and small automatic motion tests with a physically clear shaft:

```powershell
& $py .\autotune.py --port COM4 --axis 1 --supply 12 --poles 11 --allow-weak --run
```

The runner tunes velocity P (0.2–0.8), velocity I (0.02–0.4), then position P
(1–12). The upper velocity-P bound avoids a region observed to oscillate on
axis 1 during commissioning; other mechanisms may require different ranges.
Position I/D and velocity D remain zero. It stops the entire search on an
oscillatory result or firmware fault. Stall results never count as success.
It requires <=0.010 rad mean error over the final ten samples of each evaluated
position plateau, then validates with a separate opposite-direction test.
This is a bounded search over commissioning candidates, not a guarantee
of optimal gains or stability at different speeds, loads or travel ranges.
The weak-field encoder can have angle-dependent errors even if stationary
noise is low. Motor current/temperature are not measured by this hardware.

Every run saves `logs/tune-*/telemetry.csv`, `protocol.txt`, and `result.json`.
`--output path` selects a new output directory. All exits issue ESTOP; successful
gains remain in RAM while disabled, and rejected candidates are reset to the
original gentle PID settings where the link is available. Reboot clears settings.
`--reuse-calibration` skips the alignment sweep only when the current RAM
calibration and supply/pole configuration match the requested values. It still
checks noise and runs motion tests; a fresh boot needs calibration again.

New commands:

| Command | Meaning |
|---|---|
| `INFO` | Firmware version and commissioning capabilities |
| `STREAM 1 50 3000` | Stream axis 1 at 50 Hz for 3000 ms; works while disabled |
| `STREAM OFF` | Stop telemetry |
| `SENSOR_DT 1 0.002` | Disabled-only velocity estimator minimum interval, 0.1–10 ms |
| `TRIAL 1 VEL 0.25 1800` | 1800 ms rest/forward/reverse/rest velocity test |
| `TRIAL 1 POS 0.06 5000` | 5000 ms hold/step/return position test, relative to trial start |
| `HOLD 1 15000` | Hold the starting position for 15 seconds; maximum 30 seconds |

`DATA` columns are: axis, sequence, board milliseconds, position, raw velocity,
filtered velocity, current target, commanded q-axis voltage, enabled flag,
magnet status (decimal), I2C errors, last loop microseconds, dropped messages,
sensor-policy-pass flag. No measured motor current is reported. Telemetry reads
cached estimator state; it does not trigger additional encoder transactions.
50 Hz is the maximum stream rate to fit 115200 baud. Records enter the existing
nonblocking TX queue. Sequence gaps/errors/dropped messages abort host assessment.

TRIAL and HOLD require all axes disabled, successful calibration, faults cleared,
phase-voltage limit <=2.5 V, velocity reference limit <=0.5 rad/s, and a starting
position within 0.15 rad of the existing ZERO. Firmware owns the profile and
always disables at the requested deadline. TRIAL accepts 500–5000 ms and, with
the current edited policy, stops for >2.0 rad displacement from trial start,
>2.0 rad from ZERO, or filtered speed >4 rad/s for 20 ms. HOLD accepts
500–30000 ms and stops for >30 degrees displacement from hold start or
filtered speed >5 rad/s for 20 ms.
These are abort thresholds, not physical travel stops or guaranteed braking
distances. Reference limits are +/-0.10 rad position or +/-0.40 rad/s velocity.
The ceiling permits `LIMIT 1 2.5 0.5 1.0`: 2.5 V operating voltage cap,
0.5 rad/s position-controller speed cap, and unchanged 1.0 V alignment.
It does not change the default operating cap or measure/limit motor current.
During a trial only status, telemetry, heartbeat and stop operations are allowed.
Lost heartbeat also aborts calibration now, in addition to normal control/trials.
The runner uses matched 0.25 rad/s velocity tests and 0.06 rad position steps
with 5 s hold-and-return trials. Scores are normalized by test amplitude. It uses a 2 ms
velocity-estimator interval to reduce amplification of encoder quantization.
`ESTOP` or `DISABLE` can interrupt immediately; hardware watchdog/reset protection
remains active. Test only one axis at a time with the mechanism clear.

Actual axis-1 results, accepted gains, verification and remaining limitations
are recorded in [BENCH_RESULTS.md](BENCH_RESULTS.md). Axis 2/3 have not been
energized or tuned by this process.

## Stop/fault behavior and limitations

### Checking the three PWM wires with a multimeter

Disconnect the Mini's external 12 V supply and leave the Nucleo on USB. With
all axes disabled, enter CLEARSTOP then PWMTEST 1. Calibration and valid
encoder readings are not required for this passive test. Measure DC volts
at the **Mini input pins** relative to **Mini GND**, with signal wires attached:

| Mini signal | Nucleo source | Expected average DC voltage during PWMTEST 1 |
|---|---|---|
| EN | D49 / PG2 | About 0 V |
| IN1 | D6 / PE9 | About 0.83 V |
| IN2 | D5 / PE11 | About 1.65 V |
| IN3 | D3 / PE13 | About 2.48 V |

These are averages of 3.3 V PWM logic, not motor-phase voltages. A multimeter
cannot establish waveform quality, but different steady averages can expose
a missing/misrouted control wire. Use DC voltage mode, not resistance mode.
Repeat PWMTEST 1 after EVENT PWMTEST 1 DONE for another 15 s, or use DISABLE 1
to finish early. At timeout, DISABLE, ESTOP, and normal client exit, the test
outputs return to zero. ENABLE/CAL/CONFIG/LIMIT/MODE are blocked while a
test is active. The firmware holds EN low, but disconnect motor power for this
test to also protect against an incorrectly wired EN signal.

Correct firmware PWM configuration alone does not prove electrical continuity
through jumpers or the Mini. If a measurement is wrong at the Mini, compare it
at the corresponding Nucleo pin to locate a wire/contact problem. If inputs
are correct, next check the power stage/motor. With all power off and the motor
disconnected from the Mini, its three phase-pair resistances should be similar
and finite. A Mini driver fault may need a 12 V power cycle or nRT reset;
CLEAR only rechecks the encoder and clears the firmware axis fault.

### Checking the encoder

For an encoder failure with the motor supply off, use `DIAG 1`, `SCAN 1`, then
repeat `DIAG 1` after turning the shaft by hand. DIAG restarts the selected bus
but does not calibrate, energize a motor, or write sensor configuration/OTP.
It does not clear an existing sensor fault; CLEAR does that after a valid probe.
The normal AS5600 status policy requires detected=1, weak=0, strong=0. Reported
`other_bits` are outside those documented flags; repeat reads and check wiring,
power, and the actual IC before interpreting them. ACK alone is not chip identity.
An unchanged i2c_errors counter only means no transport failure was counted;
it does not establish that received bytes or magnet conditions are valid.
STATUS includes `sensor_ok` independently of the latched stop/fault name.
CLEARSTOP restores a known sensor/driver fault instead of hiding it as NONE.
Invalid serial characters and oversized lines now produce distinct errors.

### Testing with the existing weak-field encoder

The user's axis 1 has stable angle data but a persistent weak-field flag.
DIAG shows AGC pinned at 128, the 3.3 V-mode maximum, with magnitude ~1050.
The chip has run out of gain, so the field really is low (magnet too far,
too small, or off-centre). It is not a wiring fault. A closer or stronger
diametric magnet is the real fix. DFRobot specifies this motor's built-in
AS5600 for 3.3 V, so the supply is correct; the weak flag comes from the
factory magnet gap. For
low-effort bring-up, `ALLOWWEAK 1 ON` makes that flag a visible warning rather
than a fault. This is independent per axis, RAM-only, OFF after each reset,
and can only be changed while that axis is disabled and no CAL is running.
Changing it invalidates calibration. CLEAR must then validate a fresh read;
the command never clears a fault or enables a motor by itself.

At the board console, for a 12 V supply and the listed 11 pole pairs:

```text
CLEARSTOP
ALLOWWEAK 1 ON
CLEAR 1
CONFIG 1 12 11
LIMIT 1 1.0 1.0 0.7
MODE 1 POS
CAL 1
```

Wait for EVENT CAL 1 DONE before ENABLE 1 and TARGET 1 0.1. STATUS reports
`weak=1 allow_weak=1 sensor_ok=1` when accepted, and EVENT WARNING 1
WEAK_FIELD_ACCEPTED is emitted once per weak-field episode. Lost magnet,
strong-field indication, and I2C read errors still cause a fault; calibration
still checks rotor movement and pole-pair consistency. Low field may reduce
accuracy or robustness; successful calibration does not establish accuracy
under load. Keep the conservative limits for this test. Use ALLOWWEAK 1 OFF
while disabled to restore the strict policy, then CLEAR and recalibrate.

- Boot/reset leaves every axis disabled and unconfigured. CONFIG, PID settings,
  limits, origin, and calibration are **RAM-only**. Reapply after each reset;
  there is deliberately no flash write on every tuning change.
- After 1 s without PING or an accepted TARGET/TARGETS/ENABLE, enabled motors
  are disabled and a COMMAND_TIMEOUT fault is latched. STATUS and PID commands
  do not refresh this timeout. CLEAR then ENABLE deliberately to resume.
- A detected I2C read failure or bad/missing magnet disables the affected axis,
  invalidates calibration, and latches SENSOR. Fix wiring/magnet, CLEAR, then
  CAL. Other axes keep operating; a Jetson application can ESTOP all on any fault.
- Failed encoder buses are not polled again until CLEAR, which restarts that
  I2C peripheral. The STM32 Wire transfer timeout is compiled to 2 ms.
- An independent hardware watchdog resets the chip if the main loop stops
  refreshing it for approximately 1 s. Reset loses configuration/calibration
  and requires setup again; EN pull-downs keep drivers off during reset.
- Calibration has a separate 6 s maximum; a disconnect during CAL may allow
  it to finish, then it disables. ESTOP/DISABLE can abort it while USB works.
- ESTOP and timeout remove drive: they do not provide a mechanical brake or
  guarantee a gravity-loaded arm holds position. A USB command is not a physical
  emergency stop. Use a hardware power/enable cutoff where needed.
- I2C is polled; separate buses avoid address conflicts but do not automatically
  run in parallel. STATUS reports loop_us/worst_us. These are measured loop
  durations, not guaranteed deadlines. Serial receive/transmit work is bounded;
  excessive outgoing traffic drops whole replies, counted in tx_dropped.
- AS5600 RAW ANGLE is used. Encoder probes select normal power mode and the
  lower-latency 2x filter in volatile CONF registers, with the encoder's automatic
  low-power watchdog off; no OTP settings are burned.
- The firmware checks driver initialization, encoder communication, and magnet
  status. It does not wire/read the Mini's nFT pin or measure actual motor
  current/temperature. Its phase-voltage cap is not a current regulator.
- EN pull-downs are required for reliable disabled behavior during reset.

## Files and validation

- `src/main.cpp`: complete firmware, command parser, checked encoder reads,
  nonblocking calibration, and three SimpleFOC controllers.
- `include/board_config.h`: pins, I2C/PWM rates, watchdog, bring-up caps.
- `usb_control.py`: interactive console and importable MotorLink client.
- `WIRING.md`: exact header pinout and source documents.
- `dist/firmware.bin` / `.elf`: outputs after a successful build.

Run software checks with `python -m unittest discover -s tests -v`.
Compilation/software tests do not establish that physical wiring, current,
alignment, PID tuning, or real-time performance has been tested on hardware.

