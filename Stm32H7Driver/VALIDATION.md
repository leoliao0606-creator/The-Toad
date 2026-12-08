# Validation

Measurements on the three-axis Teensy 4.1 rig, newest first. Raw data is
under `logs/`. Each section says which firmware, load and gains it used;
gains have changed since the older sections (current values:
`motor_profiles.py`).

## Quiet PWM, encoder hardening, camera on (2026-12-07, firmware 18)

The motors whined whenever powered. SimpleFOC was linked from an archive,
so the generic weak `_configure3PWM` won over the Teensy one: PWM ran at the
Teensy core default of 4.48 kHz with 8-bit duty. Now `lib_archive = no`
plus `SIMPLEFOC_TEENSY4_FORCE_CENTER_ALIGNED_3PWM`; `INFO` reports
`pwm=center,center,center pwm_hz=25000,25000,25000`.

The faster edges couple into axis 3's long AS5600 bus. Axis 3 I2C errors
in 5 s at rest (`logs/pwm-noise-20261207/`):

| Drive | Wire glitch filter (2 cycles) | Max filter (15 cycles, 625 ns) |
|---|---|---|
| All disabled | 0 | 0 |
| Axis 3 holding, 400 kHz | 2429, longest gap 2.7 ms | 181, gap 0.49 ms |
| All holding, 400 kHz | 1809 | 176, gap 0.49 ms |
| All holding, 100 kHz | 44 | 93, gap 2.1 ms |

The firmware now sets the maximum filter, and axis 3 stays at 400 kHz.
Before, at 4.48 kHz, it saw 3–12 errors per 6 s test.

The filter alone still let corrupt samples through as one-sample position
spikes on axis 3 (−40 to −56°), which stopped the demo. They all landed on
the same absolute angle, raw 4095: all-ones bytes from a line floating
high. The AS5600 reader now (`encoder_policy.h`):

- reads STATUS, RAW ANGLE and ANGLE in one transaction and skips a sample
  whose two angle copies differ by more than 8 counts (`DIAG 3` shows
  `cross_check=1` after setup);
- skips all-ones angle bytes;
- believes a jump only after 3 agreeing reads in a row (was 2);
- extrapolates missed samples at most 12 rad/s (was 100).

`two_axis_test.py --run`, ±20° around rest:

| Axis | Filter only (`two-axis-20261207-205618`) | Final (`two-axis-20261207-211632`) |
|---|---|---|
| 1 | 0.20° RMS (peak 0.49°) | 0.13° (0.35°) |
| 2 | 0.67° (1.43°) | 0.71° (1.58°) |
| 3 | 1.26° (4.91°), one step −1.76° | 1.10° (2.09°), all goals met |

Axes 1 and 2 track better than on 12-04 (0.37°, 0.91°); axis 3 is close to
its 0.59°. Its bus still sees errors, all bridged: stronger pull-ups and
twisted, rerouted wiring remain the hardware fix.

**Demo** (`demo_three_axis.py`, rewritten for the camera looking down,
`logs/demo-20261207/`): full speed completed, 0.32 / 0.57 / 0.75° RMS on
axes 1 / 2 / 3, worst 4.1° (base, panorama; M2, snap). At 1.5× slow:
0.28 / 0.43 / 0.62°.

**Camera on.** The rig now rests looking straight down (el −90°). The
pointing model gained `reference_el_deg` (default −90); see PYTHON_API.md.

## Camera weight with M2 counterweight (2026-12-04, firmware 18)

`logs/teensy41-retune-20261204/load2.json`, base 0, M3 at 45, M2 swept
90 -> 60 -> 120 -> 90 at 0.25 rad/s. M2's cap is now 11.5 V (the 20 V
supply's SVPWM ceiling).

- M2 rests at 90 on its counterweight: holding 90 takes 0.5 V (was ~11.3 V
  estimated without it). Load is about 11 V x sin(M2 - 90) toward 90:
  -6.4 V at 62, +5.4 V at 118. Roll (M2 within about 60..120) fits.
- That M3 result was a wrong start pose: M3 rests balanced at 45 (level),
  but was zeroed there as 0, so "45" was 45 deg past rest. With
  `--start 0,90,45` (load3.json): M2 holds 90 at 0.2 V, M3 holds 45 at
  ~0 V, base 0.3 V. M3 pulls back toward 45 at about 10 V x sin(M3 - 45)
  (3.4 V at 65), so its 6 V cap holds about +/-35 deg of tilt from level.

### Retune at the level pose (0, 90, 45)

`retune.py ... steps --axis N`, steps +10, -20, +10 deg, 2 s dwell, 50 Hz
telemetry (`steps_*.json`). Overshoot / settle (within 0.5 deg) / hold jitter:

| Axis | Old gains (vel P, I, pos P) | Old | New gains | New |
|---|---|---|---|---|
| Base | 2.7, 3.3, 25, brake 20 | 5.3 deg / >1.5 s | **10, 3.3, 25**, brake 20 | 0.7-0.9 deg / 0.45-0.5 s / 0.08 deg |
| M2 | 3, 10, 25, filter 0.04 | 1.5 deg / 1.1 s | 3, 10, 25, **filter 0.02** | 0.8-2 deg / 0.6-1.1 s / 0.07 deg |
| M3 | 0.6, 4, 30 | 1.8 deg / 1.0 s | **0.9, 4, 30** | 0.9-1.6 deg / 0.6-0.9 s / 0.05 deg |

- Base stays stable to velocity P 14; hum (Uq std at hold) rises 0.64 -> 0.96 V.
- M2: more velocity gain rang longer (P 8: 2 s); integral 15-20 overshot more.
  The step lands in 0.2 s, then hunts +/-0.8 deg against cogging.
- M3 hunts at velocity P 1.6 and oscillates at 2.2.

## Teensy 4.1, axis 3 (second joint, FIT1036) and firmware 16 (2026-12-03/04)

Scripts and logs: `logs/teensy41-axis3-20261203/` (`cal3.py`, `test3.py`,
`char3.py`, `point_check.py`, `three_axis/`).

**Encoder.** AS5600 answers at 0x36, status 0x73 (weak field, AGC 128,
magnitude ~1080), so it needs `ALLOWWEAK 3 ON`. Axes 1
and 2 read 0 bad frames in 230 000+.

**I2C on a ~1.5 m bus past the motors.** On firmware 15 the first failed
transaction faulted the axis:

| Firmware | I2C clock | Result |
|---|---|---|
| 15 | 400 kHz | `CAL 3` failed twice the moment the drive switched on (SENSOR fault, 1 I2C error) |
| 15 | 100 kHz | Calibrated (direction −1, zero 2.835 rad); 4 of 5 moving tests aborted on one I2C error; loop 580 µs |
| 15 | either | One error stalled the whole loop 9–19 ms (Wire's 16 ms bus-busy wait, 15 ms pin-low timeout) |
| 16 | 400 kHz | Errors bridged: 3–12 per 6 s test, all extrapolated; longest gap 0.7 ms; loop 156 µs, worst 0.86–1.0 ms |

Firmware 16 skips a failed, bad-status or implausible read (more than
0.05 rad + 10 rad/s × gap from the prediction, unless the next read agrees)
and extrapolates from the last good angle with the sensor's 5 ms velocity.
It faults only after 10 ms without a good sample. A first version
extrapolated with a per-sample velocity: one corrupted sample skewed it and
124 good reads were rejected in a row (gap 9.95 ms). The 5 ms velocity and
the agreeing-pair rule fixed that.

**Gains** (axes 1–2 disabled, 4 V, bounded TEST):

| Velocity P/I, position P | 10° step overshoot (out / back) | Settle (0.5°) | 1 Hz 20° sine RMS |
|---|---|---|---|
| 0.4 / 8, 60 (bare-rotor profile) | 5.1 / 0.9° | never / 0.32 s | 1.13° |
| 0.3 / 5, 40 | 2.7 / 2.2° | 0.38 / 0.28 s | 0.62° |
| 0.6 / 10, 40 | 3.4 / 2.8° | 1.18 / 0.82 s | 0.45° |
| 0.6 / 6, 30 | 1.0 / 0.7° | 0.28 / 0.22 s | 1.07° (one run with the old reject bug) |
| **0.6 / 4, 30** (chosen) | 0.5 / 0.8° | 0.20 / 0.28 s | 0.61–0.67° |

40° steps with 0.6/4/30: 0.2 / 0.3° overshoot, 0.30 / 0.40 s.

**With axes 1–2 holding** (`char3.py`, axis 1 at home, joint 1 lifted 0, 35
and 60°): axis 3 swept ±80° at 0.3 rad/s using at most 1.0–1.4 V of its 6 V
cap. ±10° steps overshot 0.6–1.1° and settled in 0.21–0.22 s at every lift;
20° steps overshot 1.6–1.9° and settled in 0.24–0.30 s. Axis 1 drifted at
most 0.8°, axis 2 at most 1.1°.

**Three axes together** (`two_axis_test.py --axes 1,2,3 --run`, ±20°): all
goals met.

| Axis | Hold peak | 0.5 Hz sine RMS | Step final error | Step settle |
|---|---|---|---|---|
| 1 | 0.10° | 0.37° | ≤0.12° | 0.48–0.72 s |
| 2 | 0.16° | 0.91° | ≤0.17° | 0.42–0.72 s |
| 3 | 0.09° | 0.59° | ≤0.03° | 0.24–0.32 s |

**Demo** (`demo_three_axis.py`, full speed): 1.09 / 0.69 / 0.36° RMS on
axes 1 / 2 / 3; worst 9.2° (base) during the snaps.

**Mouse pointing** (`point_gimbal.py` controller, scripted aims at 0.7× speed):
each aim settled with joints within 0.1° of the IK solution (0.01–0.12° of
pointing by the model), 49 Hz host loop, at joint 1 rest 0° and 35°.
That checks the controller following the model, not that the model matches
the arm: under the first (43°) geometry, phone readings on the red segment
disagreed with it.

**Pointing model, 2026-12-04:** pan/tilt at the level-ahead pose, motors
(0, 90, 45): forward is perpendicular to M3, so with the camera upright the
base pans and M3 tilts (M2 stays at 90); a roll setpoint moves M2 off 90.
93 host tests pass; simulated drags step the joint goals ≤ 3° per tick.

**Pointing on the rig, 2026-12-04 (previous 45° cone model, smoothed
commands):** 117 s run, 49 Hz, tick ≤ 12.5 ms. Holding error at M2 ≈ 0°:
≤ 0.1°. Held still at M2 ≈ 90°: M2 sag grew 1.5 → 11 → 15 → 26° over ~40 s
with a ~0.33 Hz sag/recover cycle (base ±4° with it) and tripped the 25°
tracking stop. Setpoints were constant throughout: M2 torque margin at 90°
(likely heating), not commands. Log: `logs/pointing/point-20261204-112309.csv`.

## Teensy 4.1, axis 1 (base GM5208, loaded) (2026-12-03)

- **Encoder** (AS5048A PWM on pin 14, timed against the 600 MHz cycle
  counter): 929 µs frames, angle steady to ±0.1°. The 46 rejected frames came
  from plugging it in.
- **Calibration** passed (7 pole pairs) and is saved in the Teensy's EEPROM.
- **Bare-rotor gains** (velocity 0.3/5, position 30) were unstable with the
  arm mounted: a 10° step overshot 18° with a growing swing, and the travel
  trip stopped it.
- **Bounded 5° step sweep** (34° travel trip):

  | Velocity P / I, position P | Result |
  |---|---|
  | 0.3 / 1, 15 | oscillates |
  | 0.8 / 1, 15 | 1.7° overshoot, 720 ms settle |
  | **1.6 / 2, 25** | **1.4° overshoot, 360 ms settle, 3.5 V peak** |
  | 2.0 / 3, 30 | 300 ms settle, but 5.2 V peak |

- **Chosen gains (1.6 / 2, 25):** hold ±0.09° with 0.25 V pp drive chatter;
  10° 1 Hz sine 0.57° RMS. Saved as the `gm5208_base` profile.
- **±360° sweep** (0 → +360 → 0 → −360 → 0, 4 s S-curve legs, through
  GimbalDriver with feed-forward):
  - Holds landed at +359.98°, −360.01° and 0.00 ± 0.02°.
  - Tracking 0.43–0.56° RMS (max 3.9°) at up to 145°/s.
  - Drive voltage peaked at +0.58 / −0.53 V in the two directions: symmetric,
    so the electrical zero is right. Its variation follows the acceleration
    profile, not the angle.
  - No faults or encoder errors.
- **Supply mismatch found afterwards.** The bench supply is 20 V, but CONFIG
  had been sent as 12 V. All the results above therefore ran at about 1.67x
  the commanded voltages, including a real ~10 V behind the "6 V" cap.
- **Fix:** `motor_profiles.SUPPLY_V = 20`, and the base velocity gains scaled
  to 2.7 / 3.3 in true volts.
- **Sweep repeated at 20 V config:** 0.38–0.52° RMS (max 3.0°), holds at
  +360.05° / −360.03° / 0.00°, drive peak 1.6 V real.
- **Max acceleration** (TEST REV, base with the arm, 20 V supply, true
  volts):
  - 3 / 6 / 10 rad/s targets at 6 V: peak 31 / 37 / 43 rad/s²; 10→90% rise
    in 100 / 200 / 340 ms; top speed 10.9 rad/s (620°/s).
  - 2 s burst at 8 V: 49 rad/s².
  - Voltage-limited: the drive sat at the cap for 55–70% of the faster runs.
- **Max hold** (25 s at 6 V, motion trips off, operator pushing by hand):
  - Firm pushes overpowered the hold, with deflections up to +67° / −28° and
    the drive at the full 6 V, pushing back the correct way, for 40% of the
    window.
  - Moderate pushes deflected 5–12°. On release it returned within 0.5° in
    0.02–0.3 s.
  - Large deflections rebounded about 50–60% past the target before settling:
    the integral had built up while saturated.
  - Holding torque was not measured (no force gauge).
- Raw data: `logs/teensy41-axis1-20261203/`.

### Firmware 14: base voltage cap, anti-windup and braking curve (2026-12-03)

- **Per-axis voltage caps:** the base and the first joint (GM5208) run 10 V
  continuous and 11 V in timed bursts. Axis 3 (FIT1036) keeps 6 V / 8 V.
  INFO reports `continuous_voltage=10,10,6 burst_voltage=11,11,8`.
- **Anti-windup:** velocity I is held at 0 while |Uq| ≥ 98% of the cap.
- **Braking curve:** `BRAKE axis a` caps the speed setpoint at
  √(2·a·|error|) plus the feed-forward rate, so the axis starts slowing early
  enough to stop at the target. `gm5208_base` uses a = 20 rad/s².
- **90° step** (TEST STEP 1.5708, speed cap 15 rad/s):

  | Firmware, cap, brake | Rise (90%) | Overshoot, then | Settle (±1°) |
  |---|---|---|---|
  | 13, 6 V, none | — | +38.2°, −19.2° | 1.46 s |
  | 14, 6 V, none (anti-windup only) | — | +31.8°, −9.6° | 1.22 s |
  | 14, 10 V, none | 0.26 s | +32.8°, −8.4° | 1.00 s |
  | 14, 10 V, 12 rad/s² | 0.38 s | +1.5°, −6.0° | 0.70 s |
  | **14, 10 V, 20 rad/s²** | **0.32 s** | **+2.7°, −4.4°** | **0.64 s** |
  | 14, 10 V, 30 rad/s² | 0.30 s | +5.0°, −2.1° | 0.60 s |
  | 14, 10 V, 80 rad/s² | 0.26 s | +24.6°, −5.7° | 0.86 s |
  | 14, 6 V, 20 rad/s² | 0.38 s | +3.0°, −3.3° | 0.70 s |

  The return step behaves the same: +2.7° at brake 20, against +28.5° with no
  brake.
- **±360° sweep with brake 20:** 0.30–0.39° RMS (max 2.9°), no faults. The
  braking curve does not slow smooth moves: the feed-forward rate is added
  to its cap.
- **Acceleration at 10 V** (TEST REV): 3 / 6 / 10 rad/s targets reach a peak
  of 44 / 50 / 56 rad/s² (43 at 6 V before), with a 10→90% rise of
  100 / 140 / 240 ms. A 13 rad/s target reached 12.9 rad/s before the
  7 rad travel guard stopped it as intended.
- **Hand-push hold at 10 V** (25 s, motion trips off, operator pushing by
  hand, brake 20; drive at the 10 V cap for 25% of the window):
  - The drive reaches the cap at about 9° of deflection (6 V before). Firm
    pushes still overpower it, up to −108°.
  - Large deflections now barely rebound. Releases from +31°, −35° and −108°
    overshot by 5.0°, 4.6° and 6.9° (16%, 13% and 6%), against 50–60% at
    6 V on firmware 13. From −108° it came back at the 6 rad/s speed cap and
    was within 1° about 0.8 s after release.
  - Small pushes of 9–15° still overshoot about 5–6.5° (40–60%) on release.
    Below about 7° the position P term, not the braking curve, sets the
    speed. If that matters, try more velocity damping.
  - Holding torque was not measured (no force gauge).
  - Log: `hold_ax1_10v_fw14.log`.

## Teensy 4.1, axis 1 limits and axis 2 (first joint, GM5208) (2026-12-03)

Axis 2 is an angled joint carried by axis 1, with a fixture that is not
centered over its axis. Axis 1 held the center of its range while axis 2 was
characterized. Raw data: `logs/teensy41-axis2-20261203/`.

- **Wiring slip:** after wiring axis 2, axis 1's encoder data lead was tied to
  3.3 V, so pin 14 sat high with no frames. The firmware marked the sensor
  lost and refused to enable. Fixed by re-landing the lead.
- **Encoders:** axis 1 930 µs frames, axis 2 901 µs frames, no new bad frames
  once seated.
- **Axis 1 range** (creep at 0.3 rad/s with a 4 V cap; stops when the
  following error passes 4° or the drive holds 75% of the cap):
  - +323.8° and −300.2° from the zero, i.e. 624° in total, center +11.8°.
  - The limit is the cables winding up (intentional), not a hard stop. The
    drive needs 0.2–0.5 V through the middle and rises from about +300° and
    −280°, so keep the base within about ±280° of center.
  - When unpowered, the cables pull the base back about 11° toward the zero.
    Letting axis 2 drop also spins the unpowered base by up to ~35°.
- **Axis 2 calibration:**
  - At the old 3 V calibration cap the sweep moved 14° of the 51° commanded
    (BAD_SWEEP), because the fixture is too heavy.
  - Firmware 15 makes the calibration cap per axis (`AXIS_ALIGN_V`, 6/8/3 V
    on this rig). At 6 V it calibrated, and a repeat landed within 0.03 rad
    electrical. Saved to EEPROM.
- **Gravity load:** holding axis 2 takes about 8 V × sin(angle from where it
  hangs), e.g. 4 V at ±30° and 8 V at ±90°. About 0.7 V of the spread is
  friction. The 10 V cap holds every angle tested, with ~2 V spare near
  horizontal.
- **Axis 1 while axis 2 moves:** it held within 1.3° during slow sweeps and
  within 3–4.6° during 10 V axis 2 steps.
- **Gain search** (±10/20° steps, axis 1 holding center):

  | Velocity P / I, position P, filter | Result |
  |---|---|
  | 1 / 3, 15, 0.02 s | 0.7–1.2 s settle, 0.5–3.5° overshoot |
  | 2 / 6, 20, 0.02 s | 0.5–0.85 s settle |
  | 3 / 10, 25, 0.02 s | 0.13–0.45 s at 45°, but chatters ±1.8° at the hanging point |
  | 4.5 / 15, 30, 0.02 s | 0.11–0.13 s settle, about 1 V of drive chatter at rest |
  | **3 / 10, 25, 0.04 s** | **0.4–0.8 s settle, 0.1–0.2° residual, no chatter** |

- **Chosen** (`gm5208_joint` profile: 3 / 10, position 25, filter 0.04 s,
  brake 20, 10 V cap, 6 V calibration):
  - 10 s hold at rest: 0.05° RMS, 0.41 V peak.
  - Steps at 0°, 45° and −80°: rise in about 0.1 s.
  - Near horizontal, where gravity takes 8 of the 10 V, steps back toward
    hanging overshoot 4–7.5°. Elsewhere overshoot is 0.1–1.6°.
- **Not tested:** axis 2 beyond ±90° and its own cable limits.
