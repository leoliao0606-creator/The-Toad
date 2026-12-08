# Original Jetson Nano 2GB deployment runtimes

Current entry points:

- [Standalone USB/GH5 real-time processing](../../docs/nano-realtime.md): `realtime.py`, optional target region, shared motion/angular geometry and a read-only live preview.
- [Desktop interface parity](../../docs/jetson-desktop-parity.md): shared viewer and recorded-result inspection.

The initial YOLO26n/320 bundle below is retained as a compatibility baseline.
The subsequent YOLO26s/960 + BoT-SORT deployment is described in
[`docs/jetson-nano.md`](../../docs/jetson-nano.md), including the trained one-to-one
head export and the legacy tracker adapter. Use its explicit model/head/tracker
options for that bundle.

This path targets the observed Ubuntu 18.04 / Python 3.6.9 / CUDA 10.2 /
TensorRT 8.2.1 / L4T 32.7.1 device. It does not install the desktop package,
PyTorch, Ultralytics, PyCUDA, or a replacement CUDA stack on the Nano.
The initial manual-execution steps below predate the dedicated SSH key setup.
The current deployment uses the verified `~/.ssh/toad_nano_config` connection.

The first deliverable is offline single-ball evaluation, annotated MJPEG video,
and JSONL records. The desktop web viewer, BoT-SORT, camera capture and motor
control are not included in the initial `run_video.py` bundle described below. Original Nano hardware validation
has now been completed for the initial bundle: 150 frames in 48.7 seconds,
13 selections and 9 angular-rate frames. The subsequent YOLO26s/960 + BoT-SORT
run also succeeded; see the linked measured report. These offline results do
not establish real-time camera operation.

## Prepare on the development computer

The checked bundle is `results/jetson_nano_2gb_bundle/`. To reproduce it in an
environment with the project's YOLO extra, ONNX 1.18.0 and ONNX Runtime 1.23.2:

```bash
YOLO_AUTOINSTALL=false .venv/bin/python scripts/prepare_jetson_bundle.py
.venv/bin/python scripts/validate_jetson_bundle.py
scp -r results/jetson_nano_2gb_bundle toad@192.168.120.32:~/
```

During preparation the additional export dependencies were installed into
`/tmp/toad_jetson_export_deps`, leaving the desktop venv unchanged; prepend
`PYTHONPATH=/tmp/toad_jetson_export_deps` to reproduce in this session. This
temporary directory may disappear after reboot. Export uses static 320x320,
batch 1, opset 12, `end2end=False`, `dynamic=False`, `nms=False`,
`simplify=False`. FP32 ONNX is converted to an FP16-enabled engine on the board.
Only the highest valid sports-ball box is selected, so CPU NMS cannot change that
top selection. Raw-head inference can differ from the desktop's end-to-end head;
320-pixel inference can miss small balls. This is an explicit compatibility path,
not a claim that the desktop and Nano emit identical detections.

`prepare_jetson_bundle.py` copies the current shared `motion.py`, hashes model,
code and source, checks ONNX, and creates a 150-frame 640x360 sample from the
known source. Raw footage/model binaries remain ignored by Git. Validation
compares raw ONNX output against the same PyTorch head at four real frames and
exercises selection/motion/geometry over the sample. Inspect `validation.json`.

The initial CPU smoke test selected a ball in only 12 of 150 frames at threshold
0.50 and published rates in 8 frames. This is sparse tracking, not an acceptable
continuous-tracking result. Keep the requested threshold unchanged; evaluate
larger inference inputs or model choices after the device pipeline is verified.

## Run on the Nano

Use the system Python 3.6. Do not run `pip install .[yolo]` on this device.

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends python3-numpy python3-opencv python3-libnvinfer
python3 - <<'PY'
import numpy, cv2, tensorrt
print('numpy:', numpy.__version__)
print('OpenCV:', cv2.__version__)
print('TensorRT:', tensorrt.__version__)
PY
```

If apt fails, stop and retain its error. Do not disable repository signatures or
replace JetPack's packages with pip wheels. The observed 5 GiB swap is already
present. Close GUI applications; when working through SSH, optionally free the
desktop's RAM (this blanks the attached display):

```bash
sudo systemctl stop display-manager
free -h
cd ~/jetson_nano_2gb_bundle
python3 - <<'PY'
import hashlib, json
from pathlib import Path
manifest = json.loads(Path('manifest.json').read_text())
for name, expected in manifest['files'].items():
    actual = hashlib.sha256(Path(name).read_bytes()).hexdigest()
    if actual != expected:
        raise RuntimeError('Bundle hash mismatch: ' + name)
print('Bundle hashes OK')
PY
set -o pipefail
python3 -u build_engine.py --workspace-mib 128 2>&1 | tee build.log
python3 -u run_video.py --threshold 0.5 2>&1 | tee run.log
```

Engine building may take time and may exhaust available memory. A 128 MiB workspace
limits temporary tactic workspace, not total memory. If building fails, keep
`build.log`; do not immediately repeat with a bigger workspace on a 2GB device.
The engine is built on the target because serialized engines are platform/device
dependent. Do not copy an x86 engine to this board. No `sudo` is needed to run the
Python scripts. Restore the desktop when desired:

```bash
sudo systemctl start display-manager
```

From the development computer, retrieve results:

```bash
scp toad@192.168.120.32:~/jetson_nano_2gb_bundle/annotated.avi /tmp/toad-nano-annotated.avi
scp toad@192.168.120.32:~/jetson_nano_2gb_bundle/observations.jsonl /tmp/toad-nano-observations.jsonl
```

## Pan gimbal dry-run (no serial)

`gimbal_bridge.py` turns each live frame's camera-relative bearing and yaw rate
into the firmware 12 lines that `Stm32H7Driver/stm32h7_driver.py` would send and
records them as `row["gimbal"]`. Every frame plans **both** paths from the same
input; `--pan-path` marks the active one (the line a future serial mode sends).
Dry-run never opens a serial port and assumes the pan stays at 0 rad.

```text
target_now = motor_pan(t_c) + sign*bearing + (motor_rate(t_c) + sign*camera_rate) * ((t_now - t_c) + capture_lead)
position (MODE POS): TARGET axis target_now target_rate
velocity (MODE VEL): TARGET axis target_rate + velocity_gain*(target_now - motor_pan(t_now))
```

| Path | No usable target | Notes |
| --- | --- | --- |
| position | send nothing; the board extrapolates the last rate for at most 100 ms, then holds | per-update step (20°) and soft angle (±85°) limits |
| velocity | keep the last rate for `--pan-velocity-hold-ms` (100), then send `TARGET axis 0` once; also when frames stop | the board keeps a velocity while PING heartbeats continue |

`--pan-smooth-ms` (default 0, off) applies predict-then-blend smoothing to the
target angle and rate: no steady lag at constant speed, but it overshoots when
the target reverses. `t_c` is the host read time, not exposure. `--pan-sign`,
`--pan-capture-lead-ms` and the velocity gain (2 1/s) are unverified initial
values until checked on the rig.

The live page (port 8878) shows the whole chain per frame: capture, detection,
selection, pixel motion, camera angle, planner input/target/smoothing, both path
commands with the active one marked, 15 s angle and rate charts, and host-side
stage timings.

```bash
cd ~/toad_desktop
TOAD_GIMBAL=dry-run TOAD_PAN_PATH=velocity TOAD_PAN_SMOOTH_MS=150 TOAD_GIMBAL_PRINT=1 bash start_gh5_live.sh auto
# Offline, on either computer, from a saved record (summary only):
python3 gimbal_bridge.py --replay results/gh5-live-....jsonl --pan-smooth-ms 150
# Same record in the live page, planner recomputed with these options:
python3 replay_preview.py --records results/gh5-live-....jsonl --pan-path velocity --pan-smooth-ms 150
```

`scripts/check_pan_preview_ui.py` replays the paced-simulation record with its
source video into the page and saves screenshots under `results/pan-preview-ui/`.

### Launcher defaults (since 2026-11-14)

The vision defaults changed on 2026-11-14 to the fast path: 720p capture, 448x256
engine, pipelined inference, ByteTrack and the GPU letterbox (`TOAD_GPU_PREPROCESS=1`).
Capture lead, time stamp source and bearing scale follow the capture size (720p:
85 ms, V4L2 driver time stamp, 0.80; 1080p: 130 ms, host read time, 0.84), and the
motor is polled at 50 Hz. Two opt-in switches shorten the result delay further:
`TOAD_TRACK_BETWEEN=1` (template tracking between detections) and
`TOAD_CROP_ENGINE_SIZE=256x256` (a small detector on a crop around the ball). See
[tracking between detections](../../docs/nano-tracking-between-detections.md) for the
design, measurements and the `verify_gpu_preprocess.py`, `record_capture.sh`,
`benchmark_ball_tracker.py` and `benchmark_crop_engine.py` tools.

The planner defaults below date from 2026-11-11: capture
lead 130 ms (1080p), bearing scale 0.84, `kalman` rate mode with `current` feed-forward,
`ramp` set point, correction gain 0.5, step limit 10°, rate limit 120°/s and
motor speed 3 rad/s. `TOAD_PAN_SIGN` and `TOAD_MOTOR_ALLOW_WEAK` remain explicit,
so a serial run on this rig is:

```bash
TOAD_GIMBAL=serial TOAD_PAN_SIGN=1 TOAD_MOTOR_ALLOW_WEAK=1 bash start_gh5_live.sh auto
```

Keep the lens O.I.S. switch off. Lead and scale belong to this camera, lens,
video mode, capture-buffer setting and computer; re-measure them (observe mode,
ball still, pan turned by hand) after any of those change. With this set the pan
holds a still ball steadily (0.28° RMS) but still moves stepwise when the ball
moves fast: on the Nano the commanded rate differs from the smoothed target
rate by about 28°/s (6–10°/s would be the target's own variation), because about
8 noisy measurements per second are differentiated and extrapolated about
0.36 s; gain 0.7 with a 250 ms rate decay reduced the lag but brought back
1.24° RMS hunting with a still ball.

**Laptop inference removes the stepwise motion.** With the capture card and
ST-LINK on the development laptop (`scripts/start_desktop_live.sh`, PyTorch,
about 58 results/s, 15.7 ms per frame) the same planner settings need their own
lead and scale: observe mode with a static ball and a hand-turned pan gave a
**80 ms** lead and a slope of −1.233 (r −0.9997, residual 0.36°), so scale
**0.81**. `start_desktop_live.sh` now defaults to these values with the same
`kalman` / `current` / `ramp` / gain 0.5 / 10° / 120°/s / 3 rad/s settings.
Serial run, 2026-11-11 (truth = recorded base-frame angle smoothed over 0.6 s):

| Same settings | Nano (8 commands/s) | Laptop (46 commands/s) |
| --- | --- | --- |
| Motor behind the target at 20–40°/s / 40–70°/s | 9.1° / 17.4° | 5.5° / 8.4° |
| Motor rate ÷ target rate while moving, median | 0.35 | 0.84 |
| Moving time with the motor below 0.3 of the target rate | 49% | 32% |
| Motor-rate power at 2–5 Hz (stepping, hunting) / 0.5–2 Hz | 64% / 23% | 30% / 62% |

The operator saw essentially no stepwise motion on the laptop. The laptop's
capture card repeated its first picture for about 12 s after opening (the
frozen-picture check held the pan), then never again during the run.

```bash
TOAD_GIMBAL=serial TOAD_PAN_SIGN=1 TOAD_MOTOR_ALLOW_WEAK=1 bash scripts/start_desktop_live.sh auto
```

### Rate modes and the base-frame Kalman predictor

`--pan-rate-mode` (`TOAD_PAN_RATE_MODE`) chooses how the planner predicts ahead:

| Mode | Prediction | Status |
| --- | --- | --- |
| `full` (default) | `motor_rate + sign*camera_rate`, extrapolated over the whole horizon | The camera-relative rate includes the camera's own rotation (about ±100°/s noise on the rig); the gimbal swung ±80° |
| `none` | no extrapolation, no feed-forward | Used for the 2026-11-05 to 2026-11-11 serial runs |
| `kalman` | constant-velocity Kalman filter of the base-frame angle `motor_pan(t_e) + sign*bearing`; `target_now = angle + rate*tau*(1 - exp(-horizon/tau))`, feed-forward `rate*exp(-horizon/tau)` | Run on the Nano motor 2026-11-11; needs a correct `--pan-capture-lead-ms` (below) |

The base-frame angle already removes the camera's rotation, so the filtered rate
is the target's own motion. The decaying extrapolation (`--pan-kalman-tau-ms`,
default 120) exists because a hand-moved ball reverses within a few hundred ms:
extrapolating the full rate over 0.4 s was worse than no prediction. Jumps beyond
5 standard deviations and 3° (target switch, detector outlier) and gaps over
`--pan-smooth-ms`'s reset time (0.5 s) restart the filter at zero rate; unusable
frames hold the command but keep the filter state. The rate used for
extrapolation is clipped to `--pan-max-rate-deg-s`. `--pan-kalman-sigma-deg`
(0.2) and `--pan-kalman-accel` (10 rad²/s³) barely changed the offline result
between 0.05–1° and 3–30 rad²/s³.

Offline result on the 2026-11-11 laptop serial record (`results/desktop-live/gh5-live-20261111T204644Z.jsonl`,
62 s, 3556 planner frames at 60 Hz, ball moved by hand; truth is the later measured
target angle, so its noise is included):

| Horizon | `none`: RMS / median abs error | `kalman` τ 120 ms | 7.5 Hz input (every 8th frame), `none` → `kalman` |
| --- | --- | --- | --- |
| 300 ms | 9.70° / 6.20° | 9.10° / 5.35° | 9.70° / 6.18° → 9.99° / 6.04° |
| 400 ms | 11.74° / 7.90° | 10.63° / 6.52° | 11.73° / 8.06° → 11.19° / 6.98° |
| 500 ms | 13.95° / 10.38° | 12.54° / 8.36° | 14.04° / 10.48° → 13.40° / 9.22° |

On that record the motor angle matched the target angle best 410 ms later (RMS
11.6° at zero lag, 1.9° at 410 ms), so the loop lag, not the shape of the motion,
dominates the error. Prediction removes roughly 10% (RMS) to 17% (median) of it
for this kind of motion; the camera's HDMI latency is the larger lever. Only one
record was usable (the 2026-11-06 dry-run record has under 100 target frames), and
a target with steadier speed (e.g. a rolling ball) has not been recorded.

On the motor (Nano, 2 capture buffers, 8 results/s, ball moved by hand; each run's
motion differs, so the off-centre numbers are indicative only):

| Run | Motor direction reversals | Dominant motor frequency | Command reversals | Ball off-centre median / within 10° |
| --- | --- | --- | --- | --- |
| `none`, capture lead 250 ms | 1.2/s | 0.33 Hz | 0.79/s | 8.5° / 55% |
| `kalman`, capture lead 250 ms | 6.1/s | **4.1 Hz oscillation** | 5.6/s (111 step clamps) | 3.2° / 92% |
| `kalman`, capture lead 130 ms | 1.2/s | 0.47 Hz | 0.84/s | 7.2° / 62% |

The oscillation was not the motor PID: while commands were held the motor moved
0.09°. With a capture lead longer than the true exposure-to-read delay,
`motor_pan(t_e)` is read before the exposure, so the gimbal's own motion enters
the base-frame angle; `kalman` turned it into a target rate (median 58°/s against
19°/s with 130 ms) and the commands alternated every frame. 250 ms dated from the
laptop measurement with four buffers. Using the 4 Hz oscillation as excitation,
the frame-to-frame change of the base-frame angle was smallest at a 130 ms lead
(2.5° RMS, 7.2° at 250 ms), consistent with the 169.9 ms screen-to-arrival timer
measurement minus display latency. Re-check the lead whenever capture buffers,
resolution or the camera change.

With the 130 ms lead the motion was stable but stop-and-go when the ball moved
fast: the default `--pan-kalman-feed-forward decayed` sends `rate*exp(-horizon/tau)`,
a median 0.11 of the filtered rate on the Nano, so between the 121 ms commands
the board had almost no rate to extrapolate. With the target above 40°/s the
motor ran at 0.25–1.39 times the target rate (p10–p90) and at 0.56 of it in the
first 40 ms after each command. `--pan-kalman-feed-forward current`
(`TOAD_PAN_KALMAN_FEED_FORWARD=current`) sends the filtered rate itself, clipped to
`--pan-max-rate-deg-s`; the board then keeps moving the set point for up to
100 ms per command. A reversal costs at most rate × 100 ms before the next
command corrects it.

| Nano run, `kalman`, 130 ms lead | `decayed` | `current` |
| --- | --- | --- |
| Motor/target rate with target >40°/s, p10 / p50 / p90 | 0.25 / 0.76 / 1.39 | 0.56 / 0.93 / 1.44 |
| Share of those samples below 0.3 (nearly stopped) | 14% | 2% |
| Rate ratio 0–40 / 40–80 / 80–120 ms after a command | 0.55 / 0.82 / 0.89 | 0.82 / 0.96 / 0.98 |
| Motor acceleration p90 (target >40°/s) | 541 (820) °/s² | 454 (527) °/s² |
| Step-limit clamps | 9 | 0 |
| Ball off-centre median / p90 / within 10° | 7.2° / 20.3° / 62% | 3.7° / 9.5° / 92% |

The `current` run had a fast target only 4% of the time (22% for `decayed`), so
part of the off-centre gain may come from slower hand motion.

Two effects remain visible on the rig. Every command interval (median 120 ms)
exceeds the board's 100 ms extrapolation, so the set point still pauses about
20 ms per frame (speed dips below 0.3 of the target rate 13% of the moving time:
42% `none`, 20% `decayed`). With a still target the pan hunts at about 3 Hz:
1.33° RMS and 5.3 reversals/s with `current` against 0.87° / 3.6 with `decayed`,
because the filtered rate of a still target jitters (9°/s high-pass std; a larger
`--pan-kalman-sigma-deg` reduced it only to 7°/s at 2°). `--pan-kalman-ff-deadband-deg-s`
(`TOAD_PAN_KALMAN_FF_DEADBAND_DEG_S`, default 0) subtracts a band from the
feed-forward magnitude, so such noise sends 0 while a 60°/s target keeps 50°/s
with a 10°/s band; the angle prediction is unchanged. Not yet run on the motor.
The velocity path (`TOAD_PAN_PATH=velocity`) would remove the pause, since the
board holds a velocity until the next command, but with velocity PI 1.0/1 the
board reached only 41% of a 17°/s and 59–70% of a 57°/s VEL command
(`pan_smoke_test.py --velocity`, averages over 0.7 s and 0.4 s).

A correction gain of 1.0 (no deadband) cut the speed dips to 12% but the pan
oscillated at 3.2 Hz (2.18° RMS with a still target). The laptop run at 60 Hz
also oscillated (2.3 Hz), so the pan's own motion leaks into the base-frame
angle. **Bearing scale check** (observe mode, ball resting on a table, pan turned
by hand from 41° to 18°, 96 frames): regressing the bearing on the pan angle gave
a slope of −1.13 (r −0.995, residual 1.45°) at a 150 ms lead, so the
photo-derived bearings are about 12% too large in video mode (an unverified
explanation is extra sensor crop or electronic stabilisation in video mode).
`--pan-bearing-scale` (`TOAD_PAN_BEARING_SCALE`, default 1) multiplies the bearing
before planning. The 1.45° residual with a still ball was the noise of the
base-frame angle itself, about the size of the pan's hunting with a still target.

**Lens O.I.S. must be off.** That run had the lens's optical stabiliser on; it
moves the image against the pan's rotation. Repeated with the lens O.I.S. switch
off (in-body electronic stabilisation was already off; 340 frames, pan span 49°):
slope −1.19 (r −0.999) at a 130 ms lead and a residual of **0.52°**. The
stabiliser added about 1.3° RMS of pan-dependent error and hid part of the scale
error: bearings are about 19% too large, so use `TOAD_PAN_BEARING_SCALE=0.84`
and `TOAD_PAN_CAPTURE_LEAD_MS=130` on this rig (Nano, two capture buffers) until
the camera is calibrated in its 16:9 video mode. When the GH5 loses power or
its HDMI signal, the card repeats the last picture; the frozen-picture check
holds the pan.

With those settings (`kalman`, `current`, gain 0.5) the still-target hunting fell
to 0.77° RMS, but the motion stayed stepwise: every TARGET restarts from the
motor angle (`motor_now + gain*(target - motor_now)`), so the set point jumped a
median 1.9° per frame while the ball moved, and a 3 Hz component remained.
`--pan-setpoint-mode ramp` (`TOAD_PAN_SETPOINT_MODE=ramp`, position path) keeps a
host set-point trajectory instead: each frame starts from where the previous
ramp has the set point now (no jump), ramps for one frame interval (EMA of the
measured intervals) to `start + gain*(predicted angle at the next frame - start)`,
then continues at the feed-forward rate until `--pan-ramp-hold-ms` (250) after
the frame and holds. `gimbal_link.CommandSender` re-sends that set point every
`--pan-ramp-refresh-ms` (40), since the board extrapolates one TARGET for at most
100 ms, and sends the end point with rate 0 once when the hold time passes.
The motor angle no longer enters the command except to restart the ramp when
the set point is more than the step limit away from the motor.

First motor run (same settings, gain 0.5, 64 s): with a still ball the pan's
hunting fell from 0.77° to **0.28° RMS** and from 3.0 to 0.8 reversals/s; across
494 frame changes the set point never jumped (no restarts), and the link
re-sent the ramp 1137 times without a failure. While the ball moved the motor
reached a median 0.76 of the target rate (1.07 in `motor` mode) and dropped
below 0.3 of it 15% of the time (12%): with gain 0.5 each frame closes only half
of the gap to the next-frame prediction. The ball moved for only 19 s of that
run, so the moving-target numbers are indicative.

```bash
.venv/bin/python scripts/evaluate_pan_prediction.py results/desktop-live/gh5-live-....jsonl
.venv/bin/python scripts/evaluate_pan_prediction.py results/desktop-live/gh5-live-....jsonl --every 8   # Nano-like rate
TOAD_PAN_RATE_MODE=kalman TOAD_GIMBAL=serial ... bash scripts/start_desktop_live.sh   # live, same options as before
```

## Pan motor link: smoke test, observe, serial

`gimbal_link.py` connects to the Nucleo ST-LINK serial port through the
teammate's `stm32h7_driver.py` / `usb_control.py` (copied into the bundle).
Requirements on the Nano: pyserial (`python3 -m pip install --user pyserial==3.5`
or `python3-serial`), the user in the `dialout` group, firmware 12 and a **saved
electrical calibration** for the pan axis. These tools never run `CAL` (it moves
the rotor); without a saved calibration they stop with an explanation.

After changing these files on the laptop, run `bash scripts/sync_nano.sh` from the
repository root. It compares the live-tracking runtime files with `~/toad_desktop`,
backs up and replaces those that differ, and checks them with the Nano's Python 3.6
(compile, `--help`, imports, `dialout`, engines, capture card, ST-LINK port, a
planner replay). `--check` compares and checks without copying.

Order of first use:

1. **Smoke test, read-only.** `python3 pan_smoke_test.py` prepares the axis
   without motion (CLEARSTOP, CLEAR, CONFIG, LOAD_CAL, ZERO), latches ESTOP
   again and prints the pan angle for 5 s. Turn the gimbal by hand.
2. **Smoke test, motion.** `python3 pan_smoke_test.py --yes-move [--velocity]`
   uses LIMIT 2 V / 2 rad/s, ENABLEs and steps 0 → +5° → 0 → −5° → 0; each step
   must settle within ±1° in 2 s. Every exit sends ESTOP. Keep the range free.
3. **Observe.** `TOAD_GIMBAL=observe bash start_gh5_live.sh auto`: live tracking
   with the real pan angle, axis disabled and ESTOP latched. With the ball
   still, turn the gimbal by hand; the page's *Sign check slope* tends to +1 or
   −1, which is `--pan-sign`. A magnitude far from 1 points at the angular
   calibration or the capture lead. POS samples go to `<records>.motor.jsonl`; in serial mode the acknowledged TARGET lines also go to `<records>.commands.jsonl` (stage latencies: `pipeline_latency.py`).
4. **Serial.** `TOAD_GIMBAL=serial TOAD_PAN_SIGN=<measured> bash start_gh5_live.sh auto`
   runs the teammate's `setup_axis` (saved calibration, ZERO at the current
   angle, default gains), ENABLEs when capture starts and sends only the newest
   active-path line from a sender thread. A board error or unexpected axis
   state stops sending and sends ESTOP; exit and SIGTERM send ESTOP; a dead
   process stops PING, so the board's 1 s timeout disables the axis.

Start serial with the gimbal centred: ZERO makes the start angle 0 and the soft
limit is ±85°.

Measured on this rig (2026-11-05, camera mounted, 3 V, weak encoder field so
`--allow-weak` / `TOAD_MOTOR_ALLOW_WEAK=1` is required):

| Gains (velocity PI · position P) | ±5° step result |
| --- | --- |
| 0.4/8 · 60 (driver bare-rotor default), old calibration | settled at +13.9°: wrong electrical zero |
| 0.4/8 · 60 after recalibration | centred on the target, growing ±9° oscillation |
| 0.2/8 · 20 | growing ±22° oscillation (integral-dominated) |
| 0.4/1 · 20 | all four steps within 0.22 s, overshoot ≤0.9° |

Repeated on 2026-11-11 (same rig, 3 V, 3 rad/s speed limit; reports in the Nano's
`results/pid-20261111/`). Times are to within 1° for three reads (about 27 ms apart):

| Gains (velocity PI · position P) | ±10° steps: time, overshoot | ±5° steps: time, overshoot |
| --- | --- | --- |
| 0.4/1 · 20 | 0.25–1.13 s, up to 3.7° (negative side) | 0.22–1.11 s, up to 1.4° |
| 0.6/1 · 20 | 0.22–0.77 s, up to 2.0° | — |
| 0.8/1 · 20 | 0.19–0.22 s, up to 0.9° | — |
| **1.0/1 · 20** (two runs) | **0.19–0.22 s, up to 0.4°** | **0.19–0.20 s after a 0.66 s first step, 0°** |
| 1.0/1 · 30 | 0.18–0.22 s, up to 1.1° | — |
| 1.0/2 · 20 | 0.18–0.20 s, up to 1.0° | — |

The 2026-11-05 gains no longer met their earlier result, so the cause (mechanics,
cabling, encoder field) is not identified. With 1.0/1 · 20 the axis stops
0.3–1.0° short of or past a 5° target and stays there (steady error, no oscillation; hold std ≤0.22°).

The smoke test and serial mode default to 1.0/1 · 20 (`--motor-vel-p/--motor-vel-i/--motor-pos-p`,
`TOAD_MOTOR_VEL_P/VEL_I/POS_P`). The first connection after the ST-LINK port
appears can answer `ERR INVALID_CHARACTER`; the link retries once.

## Meaning of outputs and limits

**Frozen picture.** On 2026-11-11 the capture card logged `uvcvideo: Failed to
resubmit video URB (-1)` and then returned the same picture for every read. The
planner kept seeing the ball 26.4° right of centre while the camera turned, and
drove the pan into its 85° soft limit. The reader now compares a sparse pixel
sample (`image[::67, ::67]`) of consecutive reads; after `FROZEN_REPEATS` (3)
identical repeats the frame is not fresh (`stale_reason: frozen_frame`,
`capture_repeated_frames` in each row) and the planner holds. A live sensor's
noise changes that sample every frame; one repeat is allowed for sources that
duplicate frames. Verified on the frozen card in dry-run: 129 frames held over
13 s, normal planning resumed when the card was re-plugged. The cause of the
URB failure (power or USB suspend) is not identified; re-plug the card.

Qualifying detections (COCO class 32, confidence >=0.50) belong to logical B1,
regardless of detector track IDs. With multiple balls, the highest score wins;
this policy does not prove physical identity. Missing detection yields no usable
angle/rate. The reused Kalman motion estimator requires three observations and
resets on long gaps/jumps. It estimates pixel motion from video time, not wall
processing time. JSONL records include filtered position/velocity, rate in rad/s
and deg/s, reason, source/engine hashes and geometry. Rate measures target bearing
change relative to the camera; it is not ball spin or world angular velocity.

`sample_geometry.json` is bound to the sample SHA-256 and exact dimensions.
It assumes constant 27mm metadata, linearly interpolates the measured 12/60mm
photo fits, assumes the photo-to-video center crop, and then scales to 640x360.
It is **approximate**, has no direct 27mm calibration views and does not compensate
zoom or stabilization. The old OpenCV point inverse is accepted only after a
forward projection round-trip check; unstable derivatives yield unavailable rates.
Full-frame undistortion is unnecessary for this bearing calculation.

Do not reuse this geometry for an unrelated video or live camera. The runner
rejects a video hash or dimension mismatch. Live capture needs confirmed camera
interface, capture mode, focal state, calibration and acquisition timestamps;
after offline verification these are the next integration inputs. The detector
and CUDA wrapper are separate modules for that extension. A changed focal length
needs matching intrinsics and distortion; file metadata is not zoom telemetry.

Sources: [NVIDIA JetPack 4.6.1](https://developer.nvidia.com/embedded/jetpack-sdk-461),
[Ultralytics export options](https://docs.ultralytics.com/modes/export/), and the
installed Ultralytics 8.4.102 exporter, which disables end-to-end mode for
TensorRT versions below 8.5 due to the Mod operator.

## Touch target selection

Sync this checkout from the laptop with `bash scripts/sync_nano.sh`. Connect the GH5 capture card to the Nano.
If the touchscreen is on the Nano, connect HDMI for the picture and USB for touch. On the Nano, run:

```bash
cd ~/toad_desktop
bash run_live.sh touch
```

Wait for `Touch preview: http://127.0.0.1:8878`, then open that address in a browser on the touchscreen
and press F11 for full screen. The live image fills the screen with a centered crop when the aspect
ratios differ. The **Choose again** button appears in the lower right after you pick an object.
The `touch` preset uses the same vision settings as `tuned` and keeps the motor and serial port off.
The capture card must negotiate 1280×720 MJPG at 60 fps with two V4L2 buffers. The preset uses the existing YOLO26s
448×256 full-frame engine and 256×256 crop engine under `models/`.
If auto-detection cannot find the capture card, pass its image node with `bash run_live.sh touch /dev/videoX`.

If the touchscreen is still connected to the laptop, keep the browser there and forward the Nano's
local preview over SSH. Start the preset in one terminal and open the same address in the laptop
browser. Use the Nano SSH alias that works for your connection.

```bash
ssh -t -F ~/.ssh/toad_nano_config -o ExitOnForwardFailure=yes -L 8878:127.0.0.1:8878 toad-nano 'cd ~/toad_desktop && bash run_live.sh touch'
```

- **Choose:** The preview shows the existing YOLO engine's COCO detections above the preset's confidence
  threshold. Tap a box. The server checks the displayed frame and confirms a unique continuation of
  that detection before treating it as the target.
- **Track:** The selected object's box stays on screen. YOLO updates the selected class and the existing
  template tracker follows the object on newer frames. The tuned presets can use the existing crop
  engine once a target is selected. JPEG preview work runs separately from tracking.
- **Search:** A missed or ambiguous detection keeps the current target number and switches back to
  full-frame detection. During the search the preview omits the tracking box and the planner gets
  no position for that target. Any sufficiently distinct object of the selected class can be matched
  against its stored color and edge appearance. The best match must stand apart from other candidates
  and known distractors in two consecutive detections before tracking resumes with the same number.
  Person matching compares the central upper body and a wider view. Separated person detections
  supply the appearance history so overlapping players contribute less background and clothing mix.
  Appearance is kept in memory for the current selection. A large change of pose or lighting, a very
  small object, or nearly identical objects can leave the tracker searching.
- **Choose again:** Tap the button at any time to discard the current selection and its appearance
  history. A new choice gets a new target number.

For the three-axis Teensy rig, start with the camera at its normal camera-down balance pose:

```bash
cd ~/toad_desktop
bash run_live.sh arm-touch
```

Open the same browser preview and place the target in the camera's initial view. The arm connects
and reads the joints while you choose. It enables the motors after a tap is confirmed on a
fresh frame with a usable position. **Choose again** drops the previous target and holds the
current aim while you pick another. Use `arm-dry` to try the same flow with simulated motors.
`arm-touch-level` raises the camera to level at startup for targets in front of the rig.

To show `arm-touch` directly on the touchscreen, run this from the Nano's graphical desktop:

```bash
cd ~/toad_desktop
TOAD_TOUCH_UI=native bash run_live.sh arm-touch
```

The fullscreen GTK3 picker shares the same frames and selection state with the tracking process.
It requires GTK3 and the Python 3 GI and Cairo bindings. Tap **Exit** to stop the run and let the
arm finish its normal shutdown. For a motor-free check, use `TOAD_TOUCH_UI=native bash run_live.sh arm-dry`.

For the single-axis pan rig, use the existing motor setup with
`TOAD_TOUCH_SELECT=1 bash run_live.sh tuned`. This prepares the serial link while choosing and enables
the axis only after a fresh target is confirmed. The axis stops while searching. Each resumed
serial session keeps the original pan zero and writes separate `.touch-N.motor.jsonl` and
`.touch-N.commands.jsonl` logs. A motor fault requires a new run. Use `TOAD_GIMBAL=dry-run` to inspect
the proposed pan commands without opening the serial link.

The supplied engines recognize the 80 COCO classes, including person, sports ball, bottle, cup, book
and backpack. They recognize objects they detect confidently in the camera view. A particular object
outside those classes needs a different detector or an added trained class. Choosing a person
selects the full person box.
