# Nano: GPU letterbox, tracking between detections and a crop detector (2026-11-14)

Goal: shorten the time from camera exposure to a ball position the pan planner can use, without a
new camera. Before this work the fastest tested Nano configuration (720p capture, 448x256 YOLO26s
engine, pipelined, ByteTrack) took about **210 ms** from exposure to result: about 85 ms in the
GH5 -> HDMI -> capture card chain (fitted capture lead), 36 ms MJPEG decode and queue, and a
median 87 ms from host read to result (2026-11-05/06 live records, 12 runs).

Four changes, each behind its own switch in `deploy/jetson_nano/start_gh5_live.sh`:

| Change | Switch | Default | Status |
| --- | --- | --- | --- |
| Fast path is the launcher default (720p, 448x256, pipelined, ByteTrack, driver time stamps, lead 85 ms, bearing scale 0.80) | `TOAD_CAPTURE_SIZE`, `TOAD_ENGINE_SIZE`, `TOAD_PIPELINE`, `TOAD_TRACKER` | on | live-tested before (it was `run_live.sh fast/tuned`) |
| GPU letterbox (`gpu_preprocess.py`) | `TOAD_GPU_PREPROCESS` / `--gpu-preprocess` | on | verified against the CPU path (identical or within one grey level), live-tested on the rig 2026-11-14 |
| Tracking between detections (`ball_tracker.py`) | `TOAD_TRACK_BETWEEN` / `--track-between` | off | live-tested on the rig with the motor (still ball), offline-tested on a 60 fps rig clip with camera motion |
| Crop detector (`--crop-engine`, `CropPolicy`) | `TOAD_CROP_ENGINE_SIZE` / `--crop-engine` | off | live-tested on the rig (motor off), offline-tested on the rig clip |

> **Update 2026-11-16:** `run_live.sh tuned` now turns on the GPU letterbox, tracking between detections and the 256x256 crop engine (with correction gain 0.45); the older `tuned` is `tuned-nov14`. Hand-moved results: [gain-sweep-2026-11-16.md](gain-sweep-2026-11-16.md).

`run_live.sh` (the other session's preset wrapper) pins its own values; its presets keep
`TOAD_GPU_PREPROCESS=0` until the user chooses otherwise.

## 1. GPU letterbox

The CPU path resized the 720p frame with `cv2.resize(INTER_AREA)` (11.7 ms on the Nano with three
OpenCV threads) and built the padded float tensor (2.8 ms); in live runs the step took about 20 ms.
`gpu_preprocess.py` uploads the uint8 frame once (1.5 ms), and one CUDA kernel (compiled at start-up
with NVRTC through ctypes; no PyCUDA) computes OpenCV's INTER_AREA weights, writes the normalised
RGB tensor straight into the TensorRT input binding, and writes the uint8 tracker image used by
BoT-SORT, the preview and target flow.

- Weight tables are built on the host in float64 exactly like OpenCV's `computeResizeAreaTab`
  (the first kernel computed them in double precision on the GPU: 5-10 ms on Maxwell). Integer scale
  factors (1280->640, 1920->640) use OpenCV's separate integer-block path and rounding.
- `verify_gpu_preprocess.py` compares tracker image, tensor, raw ball score and decoded boxes with
  the CPU path on real frames, including crops and enlargement:

| Engine / capture | Tracker image vs CPU | Ball score diff | Box diff | Letterbox | Letterbox + infer (CPU path) |
| --- | --- | --- | --- | --- | --- |
| 448x256 / 720p | <= 1 level on 0.04% of pixels | <= 0.004 | <= 0.19 px | 3.6 ms | 36.5 ms (50.3 ms) |
| 640x384 / 720p (2x) | identical | <= 0.003 | <= 0.19 px | 3.3 ms | 74.1 ms (81.4 ms) |
| 640x384 / 1080p (3x) | identical | <= 0.003 | 0 px | 5.5 ms | 76.2 ms (90.5 ms) |

The work moves from the main thread to the GPU worker thread, so in the pipelined loop it shortens
each frame's read-to-result time rather than raising the frame rate much.

## 2. Tracking between detections

Idea (from the user): instead of classifying every frame, follow the ball cheaply for a few frames
from where the detector last saw it, and let the detector correct it.

Design choices, from the measurements:

- On the rig the ball is large: median 250 px wide in a 720p frame (p10 165, p99 444), detector
  confidence median 0.94, image speed p90 950 px/s, p99 2700 px/s (2026-11-05/06 records).
- A whole-ball **template** (`cv2.matchTemplate`, normalised correlation) is used instead of feature
  points: a spinning ball moves its surface features differently from its centre; outline and colour
  do not spin. The template is the detector's box, scaled so its longer side is 32-40 px, and is
  re-taken at every detection, so appearance changes never accumulate. The search covers
  max-speed x time, capped at one ball diameter, around a constant-velocity prediction.
- Acceptance: correlation >= 0.6, peak distinct from the next-best peak by >= 0.1, newest detection
  <= 200 ms old. The tracker never starts a track on its own.
- **Absorbed detections.** In the pipelined loop a detection finishes about 45 ms after its frame
  was read, by which time tracker rows for newer frames were already sent. The motion filter and
  the planner need increasing frame times, so such a detection is not emitted: it re-anchors the
  tracker (shifting the whole track by the detector's correction for that frame) and is reported
  in the next row's `detector_update` (found, centre, confidence, correction).
- Loop (`realtime.py --track-between`, needs `--pipeline-inference`): poll every 4 ms; when the
  GPU result is ready, collect it, give the GPU the newest frame at once, then finish the detection
  and track the new frame. Each row carries `observation_source` (`detector` or `tracker`), tracker
  rows carry `ball_tracking` (score, contrast, search size, time) and no preview image.

### Offline: the basketball game clip (P1014364, 960x540, 30 fps, ball about 60 px)

`benchmark_ball_tracker.py` replays a clip at the live cadence (a detection every 43 ms arriving
`latency` ms after its frame) against a per-frame full-detector reference. "Stale" is what the
planner has today between results: the newest finished detection.

| Detection latency | Tracker accepted | Stale error p50 / p95 | Tracker error p50 / p95 | Track time (Nano) |
| --- | --- | --- | --- | --- |
| 55 ms | 85% | 39.1 / 98.9 px | 2.7 / 9.9 px | 5.0 ms (first version, see below) |
| 87 ms | 57% | 59.9 / 132.1 px | 4.2 / 14.0 px | 4.8 ms |

The reference is the detector itself, so its jitter is in every number. Tracker error grows slowly
with frames since the anchor (2.0, 2.6, 3.4 px median after 1, 2, 3 frames). Acceptance falls at
87 ms because a small, fast game ball moves more than one ball diameter between anchors; on the rig
the ball is four times larger and frames come twice as often.

A paced replay of the same clip through the full live loop on the Nano (gimbal off) gave tracker rows
7.6 ms (p50) and 21 ms (p90) after the frame was read, against 91 ms for the baseline loop. Detector
rows took 45 ms (no queue wait plus the GPU letterbox). Detections still found the ball as often
(about 45% of detector frames in both runs), and the median detector correction of the tracker was
2.0 px (p90 8.2 px).

### Rig: 60 fps clip with camera motion

`record_capture.sh` recorded 50 s of 720p MJPEG (3000 frames, 17 ms apart) of the basketball on the
lab table while `pan_smoke_test.py --yes-move --step-deg 15 --velocity` swung the camera twice through
+-15 deg steps (at the 2 rad/s speed limit) and slow velocity pulses: the ball crosses the image at
up to about 2000 px/s and stops abruptly. Detection every 43 ms (25 ms for the first runs):

| Detection latency | Tracker accepted | Stale error p50 / p95 | Tracker error p50 / p95 | Track time (Nano) |
| --- | --- | --- | --- | --- |
| 45 ms | 100% | 0.4 / 16.6 px | 0.3 / 1.8 px | 2.2 ms (1.8 ms grayscale) |
| 87 ms | 100% | 0.5 / 28.6 px | 0.3 / 2.7 px | 2.3 ms (1.9 ms grayscale) |

The ball is still most of the time, so the medians are small; the p95 is the moving part. The first
version took 6-8 ms per frame on the Nano: OpenCV's general INTER_AREA path for the search window
dominated. A whole-number reduction factor (ball size // template size) uses OpenCV's integer path
(about 8x faster) with the same accuracy. Grayscale saves only 0.4 ms, so colour stays the default.

### Rig: live runs (2026-11-14, ball still on the table, 35 s each)

| Configuration | Rows/s | Read to row p50 / p90 | Detections/s | Notes |
| --- | --- | --- | --- | --- |
| Fast path, CPU letterbox | 27 | 80.4 / 87.8 ms | 27 | the configuration of `run_live.sh tuned` |
| + GPU letterbox | 26 | 61.1 / 75.1 ms | 26 | |
| + tracking between detections | 50 | 6.2 / 8.5 ms (tracker rows) | 18.8 | detector correction of the tracker median 0.1 px |
| + tracking + 256x256 crop engine | 49 | 6.5 / 11.5 ms | 25.3 | |

Adding the fitted 85 ms capture lead and the 34 ms driver-to-read time, exposure to a usable ball
position falls from about 200 ms (fast path) to about 180 ms (GPU letterbox) and about 125 ms (tracking).
Detections run less often with tracking (18.8/s) because the tracker shares the CPU; the crop engine
restores the rate.

With the motor (`run_live.sh tuned` planner settings, still ball, 20 s): GPU letterbox alone was on
target 98% of the time, off-centre median 0.13 deg, RMS 0.56 deg, max 2.0 deg, 2.2 motor reversals/s;
with tracking (47 rows/s) on target 100%, median 0.16 deg, RMS 0.24 deg, max 0.6 deg, 0.6 reversals/s.
The 2.5x faster planner updates did not destabilise the pan. Not yet tested: a ball moved by hand
with the motor following (the user was not at the rig), and the push/ring behaviour.

`pan_metrics.py` counts tracker rows' empty detector diagnostics as score 0, so its "all detections"
confidence line is wrong in tracking runs (it printed median 0.00); use `detector_update` instead.

## 3. Crop detector

The second half of the idea: classify only the region where the ball should be. With the same
engine a crop only changes resolution, not cost; it pays only with a smaller engine. Inference time
on the Nano is almost exactly proportional to input pixels (448x256: 32.7 ms; 640x384: 69.4 ms;
about 0.28 us per pixel plus 0.6 ms), so a 256x256 engine needs about 19 ms and 192x192 about 11 ms.

`CropPolicy` (`--crop-engine`) places a square crop of `--crop-scale` (default 2.5) x the ball size
around the newest estimate (detector or tracker) moved by its velocity, clamped inside the frame,
and runs the crop engine on it; detections are restored to source pixels like any target region.
The main engine scans the whole frame at least every `--crop-full-scan-ms` (750 ms), whenever the
newest estimate is older than 200 ms, and right after the detector lost the ball. Both engines live
in the GPU worker thread and share one CUDA context (`trt_runtime.Engine(path, share=main)`); the
tracker image keeps the main engine's geometry so ByteTrack coordinates do not jump.

Engines: `yolo26s_256x256` and `yolo26s_192x192`, exported with the same recipe as the existing ones
(`scripts/prepare_nano_realtime.py`: one-to-one head weights, raw output, opset 12) and built on the
Nano with `build_engine.py` (FP16, 128 MiB workspace).

`benchmark_crop_engine.py` on the rig clip, crop centred on where the ball was 3 frames (50 ms) earlier,
a worse prediction than the tracker's (reference: the full-frame 448x256 engine on every frame):

| Crop engine | Crop side / ball size | Ball found | Centre error p50 / p95 | Letterbox + inference |
| --- | --- | --- | --- | --- |
| 256x256 | 1.6 | 79.8% | 1.5 / 2.4 px | 23.2 ms |
| 256x256 | 2.0 | 99.9% | 0.7 / 2.7 px | 23.2 ms |
| 256x256 | 2.5 | 100% | 0.5 / 2.7 px | 23.3 ms |
| 192x192 | 1.6 | 100% | 0.4 / 2.3 px | 18.1 ms |
| 192x192 | 2.0 | 98.8% | 0.6 / 2.7 px | 18.1 ms |
| 192x192 | 2.5 | 12.8% | 0.8 / 8.1 px | 18.1 ms |

The full-frame 448x256 engine takes 36.5 ms. 192x192 is erratic with the ball's size in the crop, so
**256x256 with a crop of 2.5x the ball** is the recommended setting (default `--crop-scale 2.5`).
Only one scene and one ball were measured; check the found fraction on other scenes before relying on it.

## Commands

```bash
# Nano, from the deployed directory
python3 verify_gpu_preprocess.py --engine models/yolo26s_448x256.engine --video videos/P1014364.MP4 \
    --size 1280x720 --output results/gpu-check.json
bash record_capture.sh 60                                   # raw MJPEG clip, no decoding, every frame
python3 benchmark_ball_tracker.py --engine models/yolo26s_448x256.engine \
    --video results/rig-clip-<stamp>.mkv --output results/tracker-study.json
python3 benchmark_crop_engine.py --crop-engine models/yolo26s_256x256.engine \
    --video results/rig-clip-<stamp>.mkv --reference results/tracker-study.reference.jsonl \
    --output results/crop-study.json
TOAD_TRACK_BETWEEN=1 bash start_gh5_live.sh                  # tracking, motor off
TOAD_TRACK_BETWEEN=1 TOAD_CROP_ENGINE_SIZE=256x256 bash start_gh5_live.sh
```
