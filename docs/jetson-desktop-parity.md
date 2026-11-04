# Match the actual desktop experience on the original Nano

This deployment prioritizes the current desktop model, image geometry, tracking,
angular telemetry and interface. It keeps YOLO26s, a 960-pixel input width,
BoT-SORT, detector confidence 0.10 and single-ball selection confidence 0.50.
It does not lower these settings to claim a higher frame rate.

## Compare the same source and pipeline

The desktop session actually open during this work uses `P1014364.MP4`, not
the earlier `fully_tracked_shot.mp4` sample. It is a 690-frame, 3840x2160 video
at 29.97002997 FPS, with 12mm file focal metadata. The identical original file
is copied to the Nano without transcoding; source SHA-256 is checked. The
12mm photo estimate and its assumed video center crop remain explicitly
approximate, exactly as on the desktop.

The previous Nano test used a square 960x960 tensor. The desktop actually
resizes its source to 960x540 using `INTER_AREA`, then YOLO's rectangular
letterbox pads two pixels above and below, producing **960x544**. Matching that
shape removes unnecessary padded image processing without discarding scene
pixels. The input RGB tensor is checked byte-for-byte against the desktop's
Ultralytics letterbox preparation.

```mermaid
flowchart LR
    A[Same original 3840x2160 frame] --> B[INTER_AREA resize to 960x540]
    B --> C[Pad two rows above and below: 960x544]
    C --> D[YOLO26s one-to-one weights]
    D --> E[Same global top-300 postprocess; sports ball >=0.10]
    E --> F[BoT-SORT and camera motion compensation at 960x540]
    F --> G[Restore detections to original source pixels]
    G --> H[Same single-ball B1 selection >=0.50]
    H --> I[Shared pixel motion and angular geometry]
    I --> J[Same two-panel web interface]
```

Unlike the previous sample runner, BoT-SORT operates on the same resized image
and coordinates as the desktop, before source-coordinate restoration. Motion
uses the original 3840x2160 coordinate system and video timestamps. Raw track
IDs remain association hypotheses; logical B1 continues across them.

## Reuse application behavior

`scripts/prepare_nano_desktop.py` copies the HTML/CSS/JavaScript byte-for-byte and
mechanically adapts these desktop Python modules to Python 3.6:

- Viewer worker, atomic frame/telemetry publication, controls and rendering.
- Target selection, motion estimation, motion overlay and angular telemetry.
- Calibration validation, photo profiles and source-hash bindings.
- Detection/result dataclasses and the small required benchmark/device helpers.

The generated application is in `results/jetson_desktop/nano_desktop/` and is
deployed to `~/toad_desktop/nano_desktop/`. It uses the official dataclasses 0.8
backport with its license. The transformation preserves dataclass field
annotations as strings, replaces Python 3.7's threaded HTTP server with the
equivalent mixin, and replaces `str.removeprefix`. One-argument coordinate
rounding explicitly returns an integer because NumPy 1.13 returns float64 from
some `round()` calls, which the Nano's OpenCV drawing API rejects.

`shared-source-manifest.json` records original module, frontend, video and model
hashes and every compatibility adaptation. The desktop installation is unchanged.
The Nano model/device catalog advertises the deployed TensorRT sports-ball
configuration; unrelated face models and unsupported CPU inference are not
advertised as available.

TensorRT replaces the detector backend only. The exported graph retains trained
one-to-one head weights and emits raw predictions; the CPU performs the same
global top-300 postprocess without the Mod operator unsupported by TensorRT 8.2.
The Nano builder enables FP16 tactics. FP16 arithmetic, GPU kernels, OpenCV and
NumPy versions can cause numerical differences; matching behavior is not a claim
of bit-identical results or identical hardware throughput.

## Inference and smooth saved replay are different modes

The existing interface's **Run model** mode performs actual Nano inference,
including tracking, pixel velocity and angular rates. Playback advances only
when the next frame is processed. Its wall speed is limited by the device.

The existing **Saved run** mode replays the Nano's already computed results.
The evaluation records the exact comparison JPEG and telemetry for each frame.
An optional read-only cache adapter serves those same JPEGs atomically with
their saved telemetry, avoiding repeated 4K decoding and JPEG encoding during
replay. It does not interpolate detections, fabricate motion, or run a hidden
desktop model. Cached replay can be smoother than on-device inference; this is
not evidence of real-time vision throughput. The UI labels the mode as Saved
run and keeps its original read-only target-selection behavior.

No prediction supplies an automatic angle when the ball is missing. Missing
observations keep the same unavailable/predicted/expired policies as the shared
desktop code. Calibration remains marked approximate; no motor outputs exist.

## Access and restart

On the computer, the dedicated SSH tunnel exposes the Nano's loopback server:

```bash
ssh -F ~/.ssh/toad_nano_config -N \
  -L 127.0.0.1:8877:127.0.0.1:8877 toad-nano
```

Open **http://127.0.0.1:8877**. The original desktop viewer on port 8766 is
untouched. The Nano server is bound to loopback and control requests retain the
same-origin checks. Do not start a second tunnel if the existing one is active.

To restart the server after a Nano reboot, run on the Nano:

```bash
cd ~/toad_desktop
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u -m nano_desktop.viewer \
  --root /home/toad/toad_desktop --port 8877 --display-width 960
```

This command stays in the foreground; the deployment currently runs it in a
detached process with `~/toad_desktop/viewer.log`. Saved runs appear automatically.
Select Run model, the original video and YOLO26s + BoT-SORT, then Load, for fresh
on-device processing. Seeking in Run model resets tracker/motion state as on the
desktop; different track IDs after a seek are expected. Seeking in Saved run
keeps the recorded results.

## Reproduce and inspect

Preparation requires the project's desktop environment and the temporary ONNX
export dependencies used in this session. Download the official Python 3.6
dataclasses backport wheel without installing it in the desktop environment:

```bash
.venv/bin/python -m pip download --dest /tmp/toad_dataclasses --no-deps \
  --only-binary=:all: --python-version 36 dataclasses==0.8
# On a fresh output directory, first create the required rectangular model.
PYTHONPATH=/tmp/toad_jetson_export_deps YOLO_AUTOINSTALL=false \
  .venv/bin/python scripts/prepare_nano_realtime.py --models yolo26s \
  --width 960 --height 544 --output results/nano_parity_export
mkdir -p results/jetson_desktop/models
cp results/nano_parity_export/yolo26s_960x544.onnx results/jetson_desktop/models/yolo26s.onnx
PYTHONPATH=/tmp/toad_jetson_export_deps \
  .venv/bin/python scripts/prepare_nano_desktop.py
```

The rectangular ONNX uses static `(1,3,544,960)`, opset 12, no graph simplifier
and no embedded NMS. The Nano build command is:

```bash
python3 -u build_engine.py --onnx models/yolo26s.onnx \
  --engine models/yolo26s.engine --imgsz 960 --height 544 --width 960 \
  --workspace-mib 128
```

`evaluate_viewer.py` records frames by stepping the actual shared application
worker, not a separate approximate evaluation pipeline. Desktop reference uses
the actual CUDA model on the current RTX PRO 2000 laptop. Nano uses its TensorRT
adapter. Outputs include `frames.jsonl`, `timings.csv`, actual comparison JPEGs,
`run.json` and `summary.json`; the manifest becomes complete only after all
requested frames succeed. Failed compatibility trials remain separate and are
not advertised as completed runs.

The desktop reference processed all 690 frames, with 483 selected observations
and 461 available angular rates. Its measured sequential evaluation time was
26.72 seconds including initialization and artifact writing. This is offline
throughput, not physical camera latency. Nano measurements and browser checks
are recorded with the deployment's completed measurement report.

## Completed 690-frame measurement

The Nano's old OpenCV/FFmpeg decoder produces measurably different pixels from
the desktop decoder. An optional lossless FFV1 proxy contains the desktop's
960x540 `INTER_AREA` images, with every decoded frame checked against a BGR
SHA-256. Proxy creation performs decoding/resizing only. All detections, tracking,
motion, geometry and rendering are calculated on the Nano. Logical coordinates
remain those of the original 3840x2160 source. The adapter uses frame index /
original FPS, correcting the old decoder's next-frame `POS_MSEC` offset.
This proxy is an offline comparison tool, not a live acquisition implementation.

| Continuous evaluation | Selected frames | Angular frames | Wall time | Offline throughput |
| --- | ---: | ---: | ---: | ---: |
| Desktop CUDA, original source | 483 / 690 | 461 | 26.72 s | 25.82 FPS |
| Nano TensorRT, original decoder | 505 / 690 | 485 | 713.73 s | 0.97 FPS |
| Nano TensorRT, verified pixel proxy | 481 / 690 | 457 | 266.88 s | 2.59 FPS |

With identical model input pixels, selected/not-selected agrees on 688/690
frames (99.71%). The differing frames are 67 and 595. On frames where both emit
angular rates, the median absolute difference is 0.0543 deg/s and the 95th
percentile is 0.2111 deg/s. This measures agreement with the desktop predictions;
it is not accuracy against human labels. The input/model/engine/source manifests
and complete measurement scope are in
[the measurement report](measurements/2026-11-03-nano-desktop-parity/report.json).

Actual browser checks passed saved seek/play/pause, fresh TensorRT inference,
threshold 0.50, B1 continuity, approximate 12mm calibration, angular overlay and
panel, and reset warmup. No JavaScript errors were observed. Fresh inference at
frame 5 displayed approximately -12.79 deg/s. Frame 4 has no selected observation
and correctly withholds a numeric angular rate. Replay advanced 63 source frames
in 2.21 seconds and painted 56 canvas frames; neither figure is inference FPS.

![Actual Nano inference using the desktop interface](images/nano-desktop-ui.png)

For standalone live capture and the speed/quality tradeoff requested afterwards,
see [Nano real-time capture](nano-realtime.md). The desktop viewer remains the
fidelity reference and saved-result inspection tool.
