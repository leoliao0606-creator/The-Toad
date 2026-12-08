# Validation on the Nucleo bench (archived)

## Firmware 13: axis 2 GM5208 + AS5048A PWM, two-axis run (2026-12-01)

- **First PWM build failed on hardware.** Nearly every frame was rejected:
  STM32duino's frequency/duty mode left TIM2 free-running, with no reset on
  the rising edge.
  - Fix: derive period and high time from successive capture timestamps,
    with a full 2^32 wrap.
  - After the fix: 905.7 µs frames (1.10 kHz), 0 rejected frames, angle
    steady to ±0.1°.
- **Axis 2 calibration** succeeded (7 pole pairs) and is saved to flash.
- **Bounded tests on axis 2**, untuned profile gains (velocity 0.3/5,
  position 30, 6 V, FULL):
  - 10° step: final error 0.01°, overshoot 0.14°, settles within 1° in 80 ms.
  - 10° sine at 1 Hz: 0.58° RMS. The operator touched the motors during
    these runs.
  - No faults.
- **`two_axis_test.py --run`** (`logs/two-axis-20261201-001759/`):
  - Axis 2 passed every goal: hold peak 0.12°, sine RMS 0.87°, all steps
    within 0.02° final error and settled in ≤0.35 s.
  - Loop time with both axes was 151 µs. No I2C or encoder errors.
- **Axis 1 produced no torque.** A bounded 10° step held the drive at the
  full 6 V for 2 s while the shaft moved by less than one encoder count. Its
  encoder reads normally, so this is power or wiring on axis 1's side: Mini #1
  12 V input, EN (D49), phase wires, or the encoder on a different motor than
  the one Mini #1 drives. Re-run the two-axis test after fixing it.

## 6 V continuous ceiling, FULL power default (2026-11-03)

The continuous ceiling was raised from 3 V to DFRobot's FIT1036 example value
of 6 V. Timed TEST bursts now go up to 8 V, and alignment stays capped at 3 V.
`setup_axis` now defaults to 6 V with FULL power.

- Enforcement was checked on hardware:
  - 6 V is refused in HALF mode (PWM headroom).
  - 7 V is refused in FULL mode at 12 V.
  - Alignment above 3 V is refused.
  - At 6.5 V, ENABLE and an untimed TEST are both refused.
  - 6 V ENABLE is accepted.
  - INFO reports `continuous_voltage=6.00`.
- Calibration in FULL mode: `zero_electric` was 5.104 and 5.087, against
  5.160 in HALF mode. That is about 0.06 rad electrical (~0.3° at the shaft),
  a negligible torque loss. The FULL-mode calibration is now the one saved to
  flash, written via `setup_axis(recalibrate=True)`.
- 6 V FULL bench (`v12_6V_full.json`), same gains:
  - ±10° sine: 0.14° / 0.27° / 0.58° RMS at 1 / 2 / 3 Hz.
  - 15° steps settle in 60 ms with ≤0.12° overshoot.
  - Speed within 0.5% at ±1 and ±3 rad/s.
  - Zero I2C errors.
- 90° step at the 8 rad/s default speed cap: about 200 ms to 88°, finishing at
  90.09° with no overshoot. The acceleration burst used 3.33 V, above the old
  3 V cap.
- Motor temperature during long stalled holds at 6 V was not measured.

## Firmware 12: feed-forward, faster encoder bus, retuned gains (2026-11-03)

Axis 1, bare rotor, 12 V, HALF power, 2 V cap, weak-field override ON.
All motions were device-timed TEST profiles. Raw traces and the bench script
are in `logs/firmware12-bench-20261103/`.

| ±10° sine tracking, RMS error | 1 Hz | 2 Hz | 3 Hz |
|---|---|---|---|
| Firmware 11, old gains (vel 0.3/0.5, pos 28) | 2.59° (57 ms lag) | 3.74° | 4.35° |
| Firmware 12, vel 0.4/8, pos 60, no feed-forward, 100 kHz | 0.78° (17 ms) | 1.49° | 2.02° |
| Firmware 12, same gains, feed-forward, 400 kHz | **0.12°** (≈0 ms) | **0.25°** | **0.54°** |

- Velocity asymmetry was caused by the weak integrator, not by calibration.
  At 1 rad/s firmware 11 measured +0.80 / −0.61 rad/s. With I=8 both
  directions are within 0.5% at 1 and 3 rad/s. Three consecutive CAL runs gave
  identical `zero_electric=5.160312`.
- 15° steps: rise 60 ms, settle 80 ms, overshoot ≤0.12° (400 kHz). That is
  versus 120–160 ms settling before. Velocity P 0.5 with position P ≥60
  limit-cycled at the 100 kHz loop rate. At 400 kHz, 0.5/10/80 and 0.6/12/100
  were stable but overshot 1–2°. 0.4/8/60 is kept as the default for margin.
- Encoder bus: the loop takes 573 µs at 100 kHz, 142 µs at 400 kHz and 65 µs at
  1 MHz (one axis, 3-byte STATUS+ANGLE read). Zero I2C errors at 400 kHz and
  1 MHz across full motion benches. Three axes at 400 kHz should loop in about
  0.45 ms; at 100 kHz it would be about 1.7 ms.
- Host path, `GimbalDriver` at 30 fps tracking a 1 Hz ±10° target: 2.38° RMS
  without rate, 0.61° with `rate=`. This includes USB round-trip in the
  measurement.
- Target extrapolation: `TARGETS 0.1 - - 1.0 - -` ramped the target 0.100 →
  0.200 rad over 100 ms, then held. The motor followed within one count. The 1 s
  command watchdog still tripped COMMAND_TIMEOUT 1.0 s after the last command.
- Rejections checked: all-skipped TARGETS, a skipped axis with a numeric rate,
  disabled axis named, rate above the speed limit, rate in VEL mode,
  FFGAIN 2 and I2CHZ 123.
- Encoder: AGC is pinned at its 3.3 V maximum (128) with magnitude ~1050 and
  the weak-field flag set. The magnet field is genuinely low; see README.
- Speed sweep (3 V cap, HALF, 12 V, `speed_sweep.json`): steady drive voltage
  is Uq ≈ 0.10 V + 0.091 V per rad/s, from 2 to 25 rad/s. Tracking stayed
  within 0.5% in both directions up to 25 rad/s (240 RPM), using 2.4 V.
  Extrapolated no-load top speed: about 32 rad/s at 3 V, 37 rad/s at the
  3.46 V HALF ceiling, and 75 rad/s in FULL at 12 V. That is the speed where
  all voltage goes to back-EMF and no torque is left.
- Cold-boot MVP path: `setup_axis(1, allow_weak=True)` loaded the saved
  calibration in 48 ms with no sweep. A 30° step landed at 30.06°. A ±30°
  0.3 Hz pan at 30 fps with rates tracked at 0.49° RMS. Host round trips:
  `target()` 3.0 ms median, `positions()` 8.0 ms.
- All 56 host tests pass. Build: 103,112 bytes flash, 11,048 bytes RAM.
  ST-LINK verified. The board was left under ESTOP with axis 1 calibrated and
  the calibration saved to flash.

## Timed hand hold without motion trips

- ST-LINK verified the updated firmware. Axis 1 reported the 24 kHz boot
  carrier and the new HOLD option over USB.
- At 1 V, the option completed a 2-second hold with motion trips disabled.
  The measured speed reached 0.081 rad/s with a 0.000001 rad/s guard stored.
  ESTOP stopped a separate 5-second hold before its deadline. The parser
  rejected the option on STEP and on a HOLD configured above 3 V.
- All 50 host tests passed. The board was left under ESTOP with the previous
  gains and 3 V ceiling. The bench check used an unloaded stationary rotor.
  See `logs/hold-guard-check-20261102-231108/protocol.txt`.

## Stress runner gain search at 24 kHz

- The original 7.64 RPM gain search missed tracking tolerance, including
  after reversal legs were lengthened from 0.98 s to 2.1 s.
- The revised PID stage completed on axis 1 with velocity P=0.3, I=0.5,
  position P=28, and a 20 ms velocity filter. At a 19.10 RPM target it
  measured +18.02 and -16.63 RPM, both inside the tracking gate.
  The 1 V positive and negative 5° position tests had terminal errors
  of 0.11° and 0.42° while enabled. The separate 7.64 RPM reverse check
  still missed tolerance. See `logs/stress-suite-20261102-225737/result.json`.
- All 49 host tests pass. The physical rerun covered the PID stage only
  and ended under ESTOP.

## Axis 1 boot carrier

- The operator reported nearly silent operation at 24 kHz and successful
  closed-loop operation at that setting. Axis 1 now defaults to 24 kHz in
  source. Axes 2 and 3 default to 25 kHz pending their own bench checks.
- The updated image builds and all 48 host tests pass. ST-LINK verified the
  flash and COM4 reported 24 kHz immediately after reset. The previous 1 V
  position-test settings were restored and the motor was left in ESTOP.
  See `logs/pwm-24000-boot-20261102-225355/protocol.txt`.

## Firmware 11 PWM carrier comparison

- ST-LINK verified the update. COM4 readback confirmed the 240 MHz TIM1 clock
  and ARR values 4799, 4999 and 3749 for the 25, 24 and 32 kHz requests.
  The command rejected an unsupported frequency and axis. All outputs were
  disabled during verification. The board was returned to 25 kHz and ESTOP.
- All 48 host tests pass. Acoustic comparison requires the operator's listening
  test. See `logs/pwm-carrier-check-20261102-224552/protocol.txt`.

## Firmware 11 stress suite implementation, 2026-11-02

- Build passed: 97,944 bytes flash, 10,912 bytes static RAM. The new TEST
  profile/range policy is compiled with boundary assertions. Normal voltage
  ceiling is 3 V; extended timed TEST accepts up to 5 V with a 2-second
  deadline above 3 V and a 5-second device-side pause afterward.
- All 48 host tests pass, including bidirectional RPM analysis, stalls,
  position return/settling, incomplete captures, missing shutdown tails,
  bus/voltage errors, manual holding metrics, cancellation, declined extended
  confirmation, calibration failure cleanup, interrupted-test partial capture,
  accepted-PID restoration and report escaping.
- Tk GUI construction and field creation passed without a serial connection.
  CLI plan-only and optional --gui argument parsing passed.
- Source, host software, GUI and commands are ready. Hardware flashing and
  commissioning of this revision remain pending until COM4 is released.
  Earlier hardware measurements below do not validate this new suite.
- Current entry points and measurement limits are documented in COMMANDS.md.

## Firmware 10 voltage ceiling update, 2026-11-02

- TRIAL/HOLD now permit a configured phase-voltage cap up to 2.5 V.
  INFO and the prerequisite error print the actual policy constant.
  The existing local edits to TRIAL travel/from-zero limits (2 rad) and
  measured-speed abort threshold (4 rad/s) were preserved. HOLD remains
  limited to 30 degrees from its start and 5 rad/s measured speed.
- Build passed: 90,352 bytes flash and 10,816 bytes static RAM. All 29 host
  tests passed. ST-LINK programming reported Verified OK.
- USB readback confirmed trial_voltage_cap=2.50 and axis 1 configured with
  vlim=2.500, vellim=0.500, align=1.000, enabled=0 and calibrated=0.
  The prior PID/filter/estimator settings were restored; the connection
  ended with ESTOP. Calibration must be run before the next HOLD.
- No powered calibration or 2.5 V motion test was performed in this update.
  Readback evidence: logs/voltage-ceiling-2p5-20261102-193822/.

## Firmware 8 reference-drive comparison

- Later encoder-observer test at 1.0 V measured 6.279351 rad / 359.7803 degrees
  (0.99938975 turns) over one commanded revolution. The encoder was logged,
  not used for drive control. All 499 samples passed sequence/sensor/I2C checks.
  Fitted speed was 0.701393 rad/s versus commanded 2*pi/9 = 0.698132 rad/s.
  Weak-field status remained present; no independent accuracy claim is made.
  Data: logs/open-encoder-observer-20261102-184953/.
- Two new observer-assessment tests accept forward/reverse full turns and
  reject stalls/partial turns. Total host tests now 28, all passing.

- Built and flashed after the supplied Arduino sketch was inspected. OpenOCD
  reported Verified OK; USB INFO reported version=8, modulation=SVPWM,
  driver_limit_fraction=0.5, open_max_V=1.5, open_ms=10000.
- Flash: 89,448 bytes; static RAM: 10,808 bytes. All 26 host tests pass.
- open_test_policy.h adds nine compiled assertions for excitation bounds,
  the configured voltage cap, alignment hold and the one-turn profile endpoint.
- OPEN uses no encoder or PID feedback. It commands one turn over 9 s with
  half-second alignment/end holds. Excitation is independently capped at 1.5 V
  and the configured motor voltage limit. Timer, ESTOP and heartbeat stops apply;
  no encoder-based travel or speed stop applies to this diagnostic.
- The passive PWMTEST temporarily raises only its software driver ceiling to
  permit 25/50/75% logic duties with EN held low; all stop paths restore it.
- The initial OPEN 1 0.7 run reported DONE then ESTOP. See
  logs/firmware8-open/0.7V.txt. Physical rotation, noise, temperature and motor
  current are not inferred from that event. Operator feedback is needed.
- Earlier closed-loop gains/calibration are historical; flashing resets them.
  Closed-loop performance with the changed modulation/driver limit is untested.

## Current firmware 6 and powered axis-1 checks

- Firmware 6 built and was uploaded via ST-LINK, with OpenOCD **Verified OK**.
  USB INFO then reported version 6. Flash: 88,520 bytes (4.2%); static RAM:
  10,792 bytes (2.1%). Other dependencies remain pinned as listed below.
- All 26 host/uploader tests pass: ten serial-client tests, three upload
  transport tests, thirteen telemetry/tuning/watchdog-assessment tests. These
  reject stalled/partial motion, a failed return, oscillation, non-finite data,
  sequence gaps, I2C/output errors and failed shutdown/restart behavior.
- Trial request/profile boundaries and encoder status policy have compiled
  static assertions. Trial duration is now 500–5000 ms, while voltage/travel/speed
  abort thresholds are unchanged. Runtime guards were reviewed, but powered
  travel/speed abort thresholds were not deliberately exceeded.
- Python 3.6 syntax is compatible; host execution used Python 3.12, not a Jetson.
- The user measured about 0.8/1.7/2.5 V at Mini IN1/2/3 during passive PWMTEST,
  with external power disconnected. This checks average duty/continuity, not
  waveform quality or PWM frequency.
- Axis 1 encoder communication and alignment succeeded. Status remains weak
  (0x73), accepted explicitly by ALLOWWEAK. Disabled noise was about two counts
  (0.003068 rad peak-to-peak). A 2 ms velocity interval reduces quantization
  amplification; telemetry samples cached state without extra I2C reads.
- The first search detected oscillation at velocity P=1.2 and stopped. Later
  searches used P<=0.8. Selected velocity PI: P=0.8, I=0.4, D=0; position P=8,
  I=D=0. Filter 0.02 s, ramp 50 V/s, voltage cap 1 V, velocity reference cap
  0.5 rad/s. Gains remain in RAM with all axes stopped by ESTOP.
- +/-0.06 rad tests passed the <=0.010 rad terminal average-error gate.
  Independent +/-0.1 rad tests and a near-stationary hold also passed. See
  BENCH_RESULTS.md and the unmodified raw traces in logs/.
- Removing heartbeat emitted EVENT FAULT 1 COMMAND_TIMEOUT. Telemetry became
  disabled after 1000 ms and stayed disabled for the next 1100 ms observed.
  The verification harness initially expected TIMEOUT rather than COMMAND_TIMEOUT;
  it has been corrected. Its original summary is retained, and the offline
  verification-review.json validates the actual recorded shutdown.
- Two out-of-range trial requests were rejected before motor enable. Accepted
  traces had no I2C errors, sequence gaps or dropped messages.

Only axis 1 was energized/tuned. Motor current/temperature, physical stopping
distance, independent encoder accuracy, I2C rise time, PWM frequency, loaded
stability and three-axis operation remain unmeasured. Velocity tracking still
has substantial error/transient at 0.25 rad/s: this is an initial commissioning
profile, not precision speed tuning. The hardware provides no measured current
limit. The hardware watchdog/reset was not intentionally provoked. All settings
and calibration are volatile.

Earlier development reports had looser criteria. The accepted profile is
logs/axis1-tune-settling/result.json (evaluation revision 3), confirmed by
logs/axis1-profile-verification/verification-review.json. The initial noise-only
capture's uncalibrated filtered-velocity field was corrected later; see its NOTES.md.

## Historical preflight checks, before powered tests

The following notes describe the earlier firmware-4 preflight, and are retained
for the original dependency/pin/transport checks; current measurements above
supersede their statements about untested hardware and test counts.

- The final project built successfully for `nucleo_h753zi` using the supplied
  `build.ps1`, with no upload requested.
- Flash usage: 85,876 bytes of 2,097,152 bytes (4.1%).
- Static RAM usage: 10,740 bytes of 524,288 bytes (2.0%).
- Internal encoder I2C pull-ups are enabled after both initialization and bus
  recovery, preserving alternate-function open-drain mode. The temporary
  bring-up clock is 100 kHz. This firmware change compiled successfully;
  physical pull-up strength and I2C rise times were not measured.
- Compiler: GNU Arm 12.3.1. Platform: STM32 19.5.0; Arduino core: 2.12.0;
  SimpleFOC: 2.3.5. The Nucleo board definition runs at 400 MHz.
- All 20 assigned MCU signal pins are unique. PWM and I2C assignments were
  checked against ST's datasheet, UM2407 connector table, and the installed
  STM32duino variant's PeripheralPins.c.
- All 10 host-client tests passed: line framing/injection rejection, length and
  finite-target checks, fragmented reception, heartbeat while idle, concurrent
  writes, connect/exit stops, partial-command resynchronization before ESTOP,
  and unplug error propagation. Together with the uploader checks: 13 tests.
- Firmware version 2 adds DIAG/SCAN commands gated on all motors being disabled,
  restores known sensor faults after CLEARSTOP, and distinguishes invalid
  serial characters from overlength lines. The diagnostics were compiled;
  their hardware responses still require the connected encoder.
- Firmware version 3 adds the per-axis ALLOWWEAK command. Eight compiled
  static assertions cover healthy/weak readings, the user's 0x73 status,
  missing magnet, strong field, and unspecified status bits. Probe, ongoing
  magnet checks, and diagnostic reads use the same policy function. Read-error
  shutdown and calibration movement checks remain in place. Weak-field
  closed-loop motor operation has not been validated on hardware.
- Firmware version 4 adds PWMTEST: software EN is driven low before distinct
  25/50/75% logic duties are written. All axes must be disabled and no calibration
  or other PWMTEST may be active. ENABLE/CAL/CONFIG/LIMIT/MODE are blocked during
  the test; timeout at 15 s, DISABLE, and ESTOP stop its outputs. Compilation and
  control-flow review passed; actual logic levels await multimeter measurement.
- Three upload-configuration regression tests passed. The project corrects
  PlatformIO's legacy `hla_swd` selection to the native ST-LINK `swd` transport
  and pins OpenOCD 3.1200.7. OpenOCD accepted the interface and H7 target scripts
  with `noinit` set; this check did not connect to or program hardware.
- The USB client's syntax was checked against Python 3.6 grammar for the
  Jetson Nano. Host tests ran on Python 3.12; no Python 3.6 runtime test was run.
- A clean dependency build emits a TwoWire overload warning from SimpleFOC's
  unused MagneticSensorI2C class. This firmware uses CheckedAS5600 instead.

These build checks did not flash a Nucleo or energize motors.
Physical encoder communication, calibration correctness, actual motor current,
temperature, PID gains, and complete three-axis loop rate require bench tests.
The included gains are starting values, not measured tuning results.

