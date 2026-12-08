# Runbook: runtime control and debugging

For a person or an agent taking over the bench. Read this first, then
COMMANDS.md for every board command and WIRING.md for wiring. State as of
2026-12-04, firmware 18 on the Teensy rig.

## Nucleo bench (previous rig, 2026-12-01)

| Axis | Motor | Encoder | State |
|---|---|---|---|
| 1 | DFRobot FIT1036 4015, 11 pole pairs | AS5600 over I2C1 (weak field: needs `ALLOWWEAK 1 ON` after every reset) | **No torque on 2026-12-01**: encoder fine, motor does not move at 6 V. Check wiring (Next steps) |
| 2 | iFlight GM5208-12, 7 pole pairs, 15.2 Ω | AS5048A **PWM lead** on D20/PA15 (TIM2 capture) | Working: calibrated and saved; passes the two-axis test with untuned starting gains |
| 3 | not wired | AS5600 over I2C3 planned | — |

- Pin graphic: `docs/h753-gimbal-pinout.html`. Tables: WIRING.md.
- Board: NUCLEO-H753ZI on **COM4** (ST-LINK virtual COM port). 12 V motor supply.

## Teensy 4.1 rig (current, 2026-12-03)

The same pin plan builds for a Teensy 4.0 (`-Board teensy40`); pins 0–23 are
in the same places on both boards. The 4.1 adds a second 3.3 V pin (left,
below 12) and a third GND (right, below 13).

Axis 1 = base and axis 2 = first joint, both GM5208-12 with AS5048A PWM leads
on pins 14 and 15. Axis 3 = second joint, the FIT1036 with its AS5600 on I2C
pins 18/19. Wiring: `docs/teensy41-wiring.html`.

- **Firmware:** version 18 (`ZERO axis position`, M2 cap 11.5 V; 17 added `TONE`) is on the board (`board=TEENSY41`) and verified to
  boot, answer commands and keep the watchdog quiet. Build and flash with
  `.\build.ps1 -Board teensy41 -Flash`; the console is the Teensy's own USB
  serial (**COM5**), e.g. `GimbalDriver('COM5')`.
- **Bring-up:** done 2026-12-03 (all three axes calibrated and saved). To
  repeat it after rewiring:
  1. `DIAG 1` and `DIAG 2` must show frames near 900–1100 µs; `DIAG 3` needs
     `ALLOWWEAK 3 ON`.
  2. Calibrate each axis with `setup_motor(n, profile, recalibrate=True)`.
  3. Run bounded `TEST` checks, then
     `two_axis_test.py --port COM5 --axes 1,2,3 --run`.
- **Axis 1 (base) is done** (2026-12-03): encoder verified, calibrated and
  saved, and tuned for the loaded arm (`gm5208_base` profile: velocity
  2.7/3.3 at the true 20 V, position 25, `BRAKE 20`, 10 V cap). A 90° step
  overshoots 2.7° and settles in 0.64 s; see VALIDATION.md.
  Its range is set by cable wind-up (intentional): keep it within about
  ±280° of center.
- **Axis 2 (first joint) is done** (2026-12-03): calibrated at 6 V and saved,
  tuned as `gm5208_joint` with axis 1 holding center. Gravity takes about
  8 V × sin(angle from hanging), so there is little margin near horizontal.
  Characterize one axis only while holding the other (`char2.py` in
  `logs/teensy41-axis2-20261203/`). Lower axis 2 before disabling: if it
  drops, it spins the unpowered base.
- **Firmware rules for multi-axis work:** CAL, LOAD_CAL, LIMIT and TEST all
  need every axis disabled. So calibrate first, then ENABLE the holding axis
  and drive the other with `TARGETS`, guarded from the host. Every new
  connection sends ESTOP and disables both.
- **Axis 3 (second joint, FIT1036) is done** (2026-12-03): calibrated and
  saved (direction −1), tuned as `fit1036_joint` (velocity 0.6/4,
  position 30, 6 V cap, 400 kHz I2C). Gravity barely loads it: at most
  1.4 V of 6 V over ±80° at every joint 1 lift (0, 35, 60°).
- **Axis 3's I2C bus is long and noisy:** about 1.5 m, past the motors, on
  the Teensy's 22 kΩ internal pull-ups. With the motors driving it sees about
  3 failed transactions per second. Firmware 16 bridges them: a failed or
  implausible read is skipped and the angle extrapolated from the last good
  angle and the sensor's 5 ms velocity, and the axis faults only after
  10 ms without a good sample (`AS5600_MAX_GAP_US`). It also clears a stuck
  bus itself instead of the Wire library's 16 ms wait. Observed gaps stay
  under 0.7 ms. STATUS shows `enc_misses`, `enc_rejects`, `enc_gap_max_us`
  and `bus_resets`.
  - **Hardware fix worth doing:** 2.2–4.7 kΩ pull-ups from SDA (18) and SCL
    (19) to 3.3 V at the Teensy, and twist SDA and SCL each with a ground
    wire, away from the phase leads.
  - Before firmware 16, one bad read faulted the axis and stalled the whole
    control loop 9–19 ms (calibration failed at 400 kHz). 100 kHz was
    cleaner but slowed the loop from 156 to 580 µs.
- **The supply is 20 V.** CONFIG must match it: `motor_profiles.SUPPLY_V`
  feeds `setup_motor`, and the GUI's "Supply V" field must match too. A wrong
  value scales every voltage, including the safety caps. Until 2026-12-03 a
  12 V CONFIG let ~10 V through a "6 V" cap. That matters most for the
  FIT1036 on axis 3.
- **5 V warning:** Teensy pins are not 5 V tolerant. Both AS5048A encoders
  must run on 3.3 V.
- **Watchdog fix:** the first Teensy build reset itself on every boot. WDOG1's
  SRS and WDA bits are active-low and must be written as 1. Fixed in
  `watchdogBegin()`.
- **Pull-downs:** pins 14/15 use `INPUT_PULLDOWN` so an unwired encoder input
  cannot flood the interrupt.
- **DIAG quirk:** on the Teensy, `DIAG`'s `sda_idle`/`scl_idle` read 0 while
  the pins are in I2C mode; ignore them and use `ack_0x36`.

## Tools

Run everything from this folder in PowerShell:

```powershell
$py = "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
.\build.ps1 -Flash                       # build + flash the Nucleo (resets the board)
& $py -m unittest discover -s tests      # host tests (103 pass)
& $py .\buzz_jingle.py --dry-run         # motor-as-speaker jingle (needs firmware 17 TONE)
& $py .\demo_three_axis.py --port COM5   # 1-minute three-axis show (Teensy rig)
& $py .\point_gimbal.py --port COM5      # point the gimbal with the mouse (IK)
& $py .\usb_control.py --port COM4       # interactive console: type board commands
& $py .\usb_control.py --port COM4 --gui # GUI with dial, setup and timed tests
& $py .\two_axis_test.py --port COM4     # preview; add --run to move both axes
```

- **Demo (`demo_three_axis.py`):** a 60 s show for all three axes: wake
  up, panorama (the head counter-tilts to stay level), a 1:2:3 figure-8,
  snaps, pirouette, statue and bow.
  - Start with the base near its cable-neutral point (that becomes home),
    joint 1 hanging free and joint 2 at rest.
  - `--dry-run` checks the choreography against the speed, acceleration and
    range limits without hardware; `--slow 1.5` rehearses.
  - Ctrl+C glides home and stops. A fault or more than 25° of tracking
    error stops all axes, and then joint 1 drops.
  - Full speed on 2026-12-03: 1.1° / 0.7° / 0.36° RMS on axes 1 / 2 / 3,
    worst 9° on the base during the deliberately fast snaps. Logs:
    `logs/demo3-20261203/`.
- **Mouse pointing (`point_gimbal.py`):** a window mapping azimuth (left
  to right, ±180°) and elevation (up and down, −60 to 90°). Hold the left
  button and move to steer; release to hold. Space follows without
  clicking, arrows nudge 2°, H drives every joint home, Esc glides home
  and releases.
  - **Start pose (camera weight + M2 counterweight, 2026-12-04):** M2 now
    rests at 90 on its counterweight. Encoders are zeroed at connect, so
    `--start 0,90,45` (the default) tells each axis what it reads there
    (firmware 18 `ZERO axis position`; profile `home_deg`, `setup_rig()`). Home,
    landing and `retune.py` all return to the start pose. Start with M2
    resting at 90 and M3 resting balanced at 45 (the level-ahead pose).
  - The cross is the target, the yellow ring the IK's reachable aim and the
    green dot (with trail) where the red mount points now, from the encoders.
  - Kinematics are in `pointing_ik.py`: a spherical wrist. M1 vertical; M2
    and M3 tilted 45° from vertical, opposite ways, 90° apart; the
    camera's forward axis is perpendicular to M3 (rig, 2026-12-04).
  - **Level ahead = motors (0, 90, 45):** az/el (0, 0) solves to exactly
    that pose, which also defines azimuth 0 and upright. M2 at 90 lays M3's
    axis horizontal, so with the camera upright it is a pan/tilt head: base
    = −azimuth, M3 = 45 − elevation, M2 stays at 90. The GUI holds the
    start pose until the first aim.
  - **Roll:** a slider in the side panel (or `[` / `]`, ±5°) sets the
    camera's roll about its forward axis; 0 = upright. M2 leaves 90 to make
    roll, so how much is reachable depends on the aim (about −21° to +30°
    at level ahead, within M2's ±120° limit).
  - **M2 load (rig, 2026-12-04):** holding M2 at 90° is its worst case
    (about 8 V of its 10 V just to hold). In a 2-minute run M2 held within
    0.1° near 0° but, held still at 90°, its sag grew 1.5° → 11° → 15° →
    26° over ~40 s (sagging and recovering every ~3 s, the base swinging
    with it) until the 25° tracking stop. The growth with time points at
    the motor warming up and losing its 2 V margin. The commands were dead
    still, so this is torque, not the host. Fix in hardware (counterweight
    or rebalance), or keep sessions short.
  - **Motor polarity:** the GUI panel has "reverse M1/M2/M3" checkboxes.
    Each flips that motor's commanded and measured angle (motor = polarity
    × model angle); the model and target stay put and the motor glides to
    the mirrored command. Also: "Level ahead pose" (L), "Home" (H) and test
    aims (level ahead, 45° up, 90° left/right). "Save geometry" writes
    `pointing_geometry.json`, loaded on every start (`--polarity`,
    `--facing` and `--lift` override it).
  - **Smooth motion:** the mouse aim is smoothed on the map (100°/s,
    300°/s², `--speed` scales it) so the joints move together; each joint
    follows its goal at the goal's own speed within its limits (base 3,
    M2 1.5, M3 4 rad/s). While you steer, the IK stays on its wrist branch;
    when the aim pauses it may reconfigure by ≤ 60°. At the base's ±200°
    cable limit it parks and shows OUT OF REACH instead of unwinding.
    Simulated drags: goal steps ≤ 3° per tick, accelerations within limits.
  - Every run writes a per-tick CSV to `logs/pointing/` (aims, IK goals,
    setpoints, encoder angles, tick time); `--log ""` turns it off.
  - The control loop runs in its own thread: dragging the window cannot
    starve the 1 s heartbeat.
  - Checked on the rig 2026-12-04 (scripted aims, earlier 43° model):
    joints within 0.1° of the IK solution, 49 Hz loop.
- **Jingle (`buzz_jingle.py`):** plays an annoying tune on repeat
  through one motor's windings until Ctrl+C. Needs firmware 17's `TONE`
  command (flashed 2026-12-04); on older firmware the script stops and
  says so.
  - Why firmware: nothing in firmware 16 can make an audible pitch. `TEST
    SINE` tops out at 5 Hz, and a host loop runs at about 50 Hz.
    `TONE axis hz volts ms [Q|D]` adds an AC voltage on top of an enabled
    axis's hold, sampled by the ~6 kHz control loop, so pitches from 50 Hz
    to 2 kHz come out clean. `Q` (default) ripples the torque, which is
    loudest. `D` drives the field axis and makes no torque.
  - Caps: it only plays on an ENABLEd axis (never during TEST, CAL or
    OPEN). The amplitude can be at most the axis's continuous cap (6 V on
    axis 3), and tone plus hold is clamped to that same cap. Each note ends
    by itself within 3 s. DISABLE, ESTOP, a fault or the heartbeat timeout
    silence it.
  - Run: `buzz_jingle.py --port COM5` (axis 3, `valse`, 5 V). Options:
    `--tune valse|elise|weasel|alarm|beeper`, `--volume <V>` (capped),
    `--axis 1` (base), `--drive d`, `--passes N` (stop after N passes),
    `--notes` (your own tune, see `--help`) and `--dry-run` (prints every
    note and `TONE` command, no hardware). Axis 2 is refused because it drops when
    released.
  - The axis holds where it sits. A fault, or more than 10° of drift, sends
    ESTOP. Ctrl+C silences the motor, glides back to the start angle and
    releases. Feel the motor on long runs, since nothing measures its
    temperature.
  - Rig check 2026-12-04 (axis 3, `valse`, 5 V, axes 1–2 disabled): it
    played, repeated, glided back and released with no fault. The q voltage
    stayed within −5.2 to +5.2 V (cap 6 V), and `TONE 3 440 9 200` was
    refused with `max_volts=6.000`.
    - The tone's current disturbs axis 3's long I2C line. Encoder misses
      went from about 80/s holding silently to about 1700/s with `Q` and
      1000/s with `D`, and the longest gap was 0.62 ms (it faults at
      10 ms). The firmware 16 bridging covers this easily. The I2C
      pull-up fix above would quiet it.
    - The hold moved at most 0.7° with `Q` and 0.09° with `D`.
- **USB stalls in tight loops:** a host loop of TARGETS + POS with no
  telemetry running sometimes waited up to 300 ms for a reply (Windows,
  Teensy). Keeping a `STREAM` going removed every stall over 50 ms. Use one
  in any real-time loop, e.g. a vision tracker, until the cause is found.
- **Only one program can own COM4.** Close the GUI or console before
  scripting, or you get "Access is denied".
- **Every connection sends ESTOP.** Setup (`setup_motor`, GUI Apply setup)
  clears it.
- **Heartbeat:** the firmware disables any enabled axis 1 s after the last
  PING/TARGET. `MotorLink` and `GimbalDriver` send PING every 250 ms while
  open.

Scripted control from Python:

```python
from stm32h7_driver import GimbalDriver
with GimbalDriver('COM5') as g:            # Teensy rig; closes with ESTOP
    g.setup_rig()                          # all 3 axes, saved calibration, no motion;
                                           # reads the rest pose as (0, 90, 45) deg
    for axis in (1, 2, 3): g.enable(axis)
    g.targets(0.2, 1.5708, 0.7854, rates=(0, 0, 0))  # radians, absolute joint angles
    print(g.positions())
```

Single axes: `g.setup_motor(2, 'gm5208_joint')` (also reads its rest angle;
`home=0.0` overrides) or `g.setup_motor(1, 'fit1036', recalibrate=True)`
(sweeps to calibrate). Profiles (pole pairs, voltage, gains, `home_deg`) are
in `motor_profiles.py`; `AXIS_PROFILES` maps each axis to its motor and
`AXIS_HOME_DEG` gives the rest pose.

## Debugging checklist

Send these from the console or GUI command box, motors disabled unless noted:

| Symptom | Check |
|---|---|
| Axis won't enable | `STATUS n`: `fault=`, `calibrated=`, `sensor_ok=`. `ESTOP` or `COMMAND_TIMEOUT` needs `CLEARSTOP` then `CLEAR n`. `calibrated=0` needs `LOAD_CAL n` or `CAL n`. |
| `fault=SENSOR` on axis 1 | `ALLOWWEAK 1 ON`, then `CLEAR 1`. `DIAG 1` should show `ack_0x36=1` and `status=0x73`. `SCAN 1` lists I2C addresses. |
| `fault=SENSOR` on axis 2 | `DIAG 2`: `frames` must climb and `bad_frames` stay ~0, with period ≈ 900–1100 µs. `pin_level` toggling but all frames bad means the timing logic. Frames stuck means wiring (white→D20, red→5V, black→GND). |
| Jerky or oscillating axis | Lower `PID n VEL` P/I or `PID n POS` P; check `loop_us`/`worst_us` in STATUS. Tune with bounded `TEST` commands first (below). |
| Motor buzzes but doesn't hold | Recalibrate (`CAL n`, then `SAVE_CAL n`). Check pole pairs in `CONFIG n 12 <pp>`: 11 for the FIT1036, 7 for the GM5208. |
| Need a live trace | `STREAM n 50 5000` prints `DATA` lines (columns in COMMANDS.md); `POS` gives all three axes at once. |

**Bounded tuning:** `TEST` commands time out and disable on their own, and
`GUARD n <travel_rad> <speed_rad_s>` adds travel and speed trips. Examples:
`GUARD 2 1 10`, then `TEST 2 STEP 0.17 3000` (10°) or
`TEST 2 SINE 0.17 6000 1`. Use these before any open-ended `ENABLE`.

## Next steps

1. **Fix axis 1: it produces no torque** (2026-12-01).
   - Symptom: the drive sat at 6 V for 2 s and the shaft did not move, while
     the encoder reads fine.
   - **Likely cause:** neither Mini's GND was tied to the Nucleo's GND, so
     the IN/EN logic signals had no reference. Tie both Mini signal-header
     GND pins to the Nucleo GND first. One shared rail or splice is fine.
   - Then check Mini #1 12 V power, EN at D49/PG2, its three phase wires to
     the FIT1036, and that the AS5600 sits on that same motor.
   - 2026-12-01, after grounding: still no motion. `OPEN 1 1.5 1.4` (one
     open-loop turn, no encoder) moved the axis 1 encoder by 0.0°. So either
     Mini #1 delivers nothing to the motor, or the AS5600 is not on the motor
     Mini #1 drives. Watch the shaft during `OPEN 1` to tell which.
     `PWMTEST 1` with a multimeter (motor power off) checks IN1–IN3 at the
     Mini: about 0.8/1.65/2.5 V.
   - Do not connect a Mini's 3.3 V pin to the Nucleo 3.3 V. It is the
     DRV8313's own regulator output. Only GND is shared.
   - The GM5208's AS5048A runs on 3.3 V and reads cleanly. If it later shows
     `bad_frames` or dropouts in `DIAG 2`, move its red wire to 5V (CN8-9).
   - Verify with `GUARD 1 1 10`, then `TEST 1 STEP 0.17453 2000` while
     streaming (`STREAM 1 50 2600`). The `pos` column must follow `target`.
2. Re-run `two_axis_test.py --port COM4 --run` and record the results in
   VALIDATION.md.
3. Optional: tune the GM5208. Axis 2 already passes with the starting gains:
   10° steps settle in under 0.35 s and the 1 Hz sine is 0.6–0.9° RMS.

Done: axis 2 encoder verified, calibrated and saved; bounded tests and the
two-axis run passed for axis 2.

## Safety limits (firmware)

- **Continuous ENABLE:** per axis (`AXIS_CONTINUOUS_V`). On the Teensy rig
  that is 10 V on the GM5208 axes 1–2 and 6 V on the FIT1036 (axis 3). The
  calibration sweep is capped per axis too (6 / 8 / 3 V); timed
  TEST bursts go to 11 V / 8 V for at most 2 s. The Nucleo uses 6 V / 8 V
  on all axes and 3 V calibration.
- **Current:** nothing measures current. At a 6 V stall the FIT1036 draws
  about 0.8–1.7 A. Check motor temperature during long holds.
- **Stopping:** ESTOP latches. CLEARSTOP and CLEAR are deliberate re-arms;
  don't automate clearing a stop a person triggered.

## Repository state

GitHub `leoliao0606-creator/The-Toad`:

- **PR #1 is merged:** firmware 12 at a 3 V cap.
- **Branch `H7-motordriver`:** also has the 6 V-ceiling commit, not yet
  merged.
- **Local only, in this folder (not a git checkout):** the GUI dial and
  editable tests, the Teensy port, firmware 13 (per-axis encoders and the
  AS5048 PWM reader), `two_axis_test.py`, `motor_profiles.py`, this runbook
  and the pinout docs.

To publish, clone the branch, copy this folder over it, then commit.
