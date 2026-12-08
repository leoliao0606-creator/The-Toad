# Original Jetson Nano 2GB: deployment and evidence

Current deployment: [shared desktop interface](jetson-desktop-parity.md) and
[standalone USB real-time capture](nano-realtime.md). The square-input sample
below is an earlier measurement, retained for comparison.

The original Nano can run the vision pipeline under its existing JetPack stack.
The current route uses TensorRT on the board, a Python 3.6 compatible BoT-SORT
adapter, logical single-ball selection at confidence >=0.50, and approximate
angular geometry. This is offline evaluation; the desktop browser application
has not been ported to Python 3.6. No motor output is enabled.

## Device and connection

The observed device is a Nano 2GB Developer Kit, Ubuntu 18.04.6, L4T 32.7.1,
Python 3.6.9, CUDA 10.2 and TensorRT 8.2.1.8. It has about 1.9 GiB RAM,
5 GiB swap and 12 GiB free storage when initially inspected. These are original
Nano measurements, not Orin Nano results. Do not install the desktop package
(Python >=3.11) or replace the system CUDA/Python to run it.

The authorized SSH connection uses a dedicated local configuration:

```bash
ssh -F ~/.ssh/toad_nano_config toad-nano
```

The separate configuration bypasses an existing permissions error in the
computer's system SSH configuration. Private keys remain outside this repository.
Remote evaluation files live in `~/toad_yolo26s_960/`; the earlier 320-pixel
Nano model and its measurements remain in `~/jetson_nano_2gb_bundle/`.

## Why the initial deployment was insufficient

The first runtime used YOLO26n at 320x320 without BoT-SORT. On the board it
processed 150 frames in 48.7 seconds (3.08 offline FPS), selected a ball in
13 frames and published angular rates in 9. It established engine build and
inference compatibility, but was not a satisfactory tracking result.

The desktop ball configuration uses YOLO26s at 960 with BoT-SORT. A comparison
on the same first 150 source frames, retained at 1280x720 rather than 640x360,
kept the selection threshold at 0.50:

| YOLO26s input | Default raw compatibility head | Desktop one-to-one weights, raw output |
| --- | ---: | ---: |
| 320x320 | 17 selected frames | 15 selected frames |
| 480x480 | 31 | 29 |
| 640x640 | 53 | 50 |
| 960x960 | 73 | 74 |

The right column initially required the ball to be the winning class at its
anchor. Reproducing the desktop global top-300 class/anchor postprocess on CPU
restored 75 selected frames at 960, matching the desktop end-to-end head's count.
The data indicates that resolution is the dominant difference in this clip;
changing heads alone does not fix the low-resolution result. These counts are
selection coverage, not labeled detection recall or accuracy. The ball is fully
or partly occluded in portions of this clip, so 150 measured outputs are not an
appropriate target.

## Preserve desktop detection semantics on TensorRT 8.2

YOLO26's end-to-end ONNX postprocess contains a Mod operator unsupported by the
old TensorRT path. Simply passing `end2end=False` also selects a different set of
head weights. `scripts/prepare_jetson_s_bundle.py` instead copies the trained
one-to-one regression/classification weights to the raw head before export.
The ONNX network emits decoded xywh and 80 class scores, shape `(1,84,18900)`
at 960x960. CPU code reproduces global top-300 class/anchor selection, then
filters class 32 and confidence >=0.10 before tracking. Single-ball selection
still requires >=0.50. No NMS or extra appearance model is added to this head.

Export settings are opset 12, static batch 1, FP32 ONNX, no graph simplifier.
The Nano builder enables FP16 tactics with 128 MiB workspace. This is not a
promise that every layer runs in FP16, nor a cap on total process memory.
Build engines on this board; do not copy desktop TensorRT engines.

## BoT-SORT and logical B1

`deploy/jetson_nano/nano_botsort/` derives the no-ReID tracker from installed
Ultralytics 8.4.102. It retains XYWH Kalman state, two-stage association,
lost/confirmed track lifecycle and sparse optical-flow camera-motion compensation.
Modern annotations and heavyweight imports are removed. A NumPy implementation
solves the same cost-limited assignment objective as lapjv, avoiding another
compiled dependency on the Nano. Equal-cost assignments may have different IDs.
Unsupported ReID and oriented boxes are explicitly rejected.

The source license and SHA-256 hashes are included. Reproduce the derived files
with `scripts/vendor_nano_botsort.py`; the package has AGPL-3.0 licensing as noted
in its LICENSE. The tracker parameters come directly from `configs/ball_botsort.yaml`,
serialized as `botsort.json` so Python 3.6 does not need PyYAML on the board.

BoT-SORT IDs are evidence of algorithmic association, not proof of physical
identity. The user-requested selection policy remains logical B1 across IDs.
When there is no confirmed track, the adapter retains actual detector observations
with a null track ID, matching the desktop callback. It does not fabricate a
measured target during an occlusion. The independent motion estimator requires
three observations and emits no usable rate from a missing detection.

## Reproduce and operate

On the computer, use the project's existing environment with ONNX/ONNX Runtime
available. The additional export packages for this session were installed into
`/tmp/toad_jetson_export_deps`, without changing the desktop environment:

```bash
PYTHONPATH=/tmp/toad_jetson_export_deps YOLO_AUTOINSTALL=false \
  .venv/bin/python scripts/prepare_jetson_s_bundle.py
PYTHONPATH=/tmp/toad_jetson_export_deps \
  .venv/bin/python scripts/validate_jetson_s_bundle.py
```

Copy `results/jetson_yolo26s_960/` into a separate directory on the Nano.
It contains the model, sample, explicit geometry, tracker, code and manifest.
With the system NumPy, OpenCV and TensorRT Python bindings installed, run:

```bash
cd ~/toad_yolo26s_960
python3 verify_bundle.py
python3 -u build_engine.py --onnx yolo26s.onnx --engine yolo26s.engine \
  --imgsz 960 --workspace-mib 128 > build.log 2>&1
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u run_video.py \
  --engine yolo26s.engine --head one2one --tracker-config botsort.json \
  --threshold 0.5 > run.log 2>&1
```

The default video/geometry/output names are `sample.avi`, `sample_geometry.json`,
`annotated.avi` and `observations.jsonl`. The run also writes
`observations.jsonl.summary.json`: offline throughput and mean/p50/p95 times for
decode, preprocessing, synchronous inference with data copies, postprocessing
and tracking, angular geometry/overlay, and video/record writing. The total
includes engine initialization. These are sequential offline timings, not camera
latency or hard real-time guarantees. SSH disconnection does not stop jobs started
by the deployment's detached launcher; inspect `build.exit`, `run.exit`, logs and
process state before starting another build/run.

## Verification and remaining scope

The export passed ONNX validation with no Mod operator. All 150 real frames
matched desktop end-to-end detection outputs within FP32 tolerances. The derived
BoT-SORT and desktop BoT-SORT matched all tracker outputs over 150 real frames.
The complete ONNX CPU pipeline selected 75 frames and published rates in 67;
47 selected frames had confirmed BoT-SORT IDs. This last result is on the
development computer, not a Nano speed measurement.

The actual Nano build and inference both completed with exit status 0. Its
150-frame run selected 75 frames and published angular rates in 67, with 47
selected frames carrying a confirmed BoT-SORT ID. It took 138.13 seconds,
or **1.086 offline FPS**, including engine initialization and annotated video/
JSONL output. This result improves coverage over the initial 13/9-frame result,
but it does not meet real-time processing requirements. It is one measured run;
startup and occasional large timing outliers affect the mean.

| Nano stage | Mean per frame | Median per frame |
| --- | ---: | ---: |
| Decode | 18.9 ms | 15.4 ms |
| Preprocess | 56.6 ms | 46.7 ms |
| Inference including data copies | 522.8 ms | 270.7 ms |
| CPU postprocess and BoT-SORT | 85.4 ms | 69.6 ms |
| Angular geometry and overlay | 3.1 ms | 0.9 ms |
| Video and JSONL output | 116.8 ms | 111.6 ms |

The inference median alone is about 271 ms, so eliminating video file output
cannot make this configuration a 30 FPS pipeline. A larger model at desktop
resolution is a quality baseline on this board, not a real-time deployment.
The hardware run used Python 3.6.9, NumPy 1.13.3 and OpenCV 4.1.1. Floating-point
and OpenCV differences may affect boxes, associations and rates; matching
selection counts do not establish identical per-frame values.

![Actual Nano outputs at frames 90 and 146: initial configuration on the left, YOLO26s with BoT-SORT on the right](images/jetson-nano-comparison.jpg)

Both columns are actual Nano-generated videos, resized to the same display size.
At frame 90 the larger model detects the visible ball missed by the initial
configuration. At frame 146 both models detect the airborne ball; angular
estimates remain approximate. The overlay can show a null T ID when the actual
detector observation has not yet been confirmed by BoT-SORT; it is still logical
B1 under the requested policy.

The [measurement report](measurements/2026-11-03-jetson-nano/report.json) includes
commands, hashes, tracker settings, stage timing and exit codes. Large videos
and frame records remain outside version control in
`results/jetson_comparison/nano_s960/`; the deployable bundle is in
`results/jetson_yolo26s_960/`.

The sample geometry assumes constant 27mm from file metadata, interpolates the
measured 12/60mm photo fits and assumes a photo-to-video center crop. It is
approximate, not a measured 27mm video calibration, and does not compensate
continuous zoom or stabilization. It is bound to the exact sample hash and
1280x720 dimensions. A live input needs its own verified capture mode, focal
state, calibration and acquisition timestamps. No camera or motor interface is
assumed by this deployment.

Sources: [NVIDIA JetPack 4.6.1](https://developer.nvidia.com/embedded/jetpack-sdk-461),
[Ultralytics tracking](https://docs.ultralytics.com/modes/track/), installed
Ultralytics 8.4.102 exporter/head/tracker sources identified in the bundle.
