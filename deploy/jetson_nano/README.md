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

## Pan motor link: smoke test, observe, serial

`gimbal_link.py` connects to the Nucleo ST-LINK serial port through the
teammate's `stm32h7_driver.py` / `usb_control.py` (copied into the bundle).
Requirements on the Nano: pyserial (`python3 -m pip install --user pyserial==3.5`
or `python3-serial`), the user in the `dialout` group, firmware 12 and a **saved
electrical calibration** for the pan axis. These tools never run `CAL` (it moves
the rotor); without a saved calibration they stop with an explanation.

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
   calibration or the capture lead. POS samples go to `<records>.motor.jsonl`.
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
| **0.4/1 · 20** | **all four steps within 0.22 s, overshoot ≤0.9°** |

The smoke test and serial mode default to 0.4/1 · 20 (`--motor-vel-p/--motor-vel-i/--motor-pos-p`,
`TOAD_MOTOR_VEL_P/VEL_I/POS_P`). The first connection after the ST-LINK port
appears can answer `ERR INVALID_CHARACTER`; the link retries once.

## Meaning of outputs and limits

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
