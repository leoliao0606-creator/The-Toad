# Nano model, tracker and optical-flow comparison

The Nano now supports YOLO26n or YOLO26s with either ByteTrack or BoT-SORT. Both trackers are CPU algorithms in this deployment; BoT-SORT ReID is disabled. They are alternatives, not two neural networks to chain together. The existing GPU TensorRT engines are reused.

The quality-preserving default remains **YOLO26s + BoT-SORT**, with target optical flow disabled. **YOLO26n + ByteTrack** is the fastest tested detector-every-frame profile, but substantially reduces detection coverage on the reference video. ByteTrack with YOLO26s is a smaller speed/behavior tradeoff.

## Same-video measurements

Every configuration processes all 690 frames of the same pixel-verified 960x540 proxy of `P1014364.MP4`. Detector tensors are 640x384, selection threshold is 0.50, ROI is enabled, smoothing is off, and OpenCV uses three workers. The first ten frames are excluded from timing. Only one GPU engine runs at a time. These are offline replay rates including decoding, not camera-to-display latency; preview JPEG encoding is excluded.

| Profile | Replay FPS | Selected frames | Desktop positive frames retained | Frames with an available angular rate |
| --- | ---: | ---: | ---: | ---: |
| YOLO26n + BoT-SORT | 12.56 | 300 | 56.5% | 272 |
| YOLO26n + ByteTrack | 14.45 | 322 | 61.1% | 296 |
| YOLO26s + BoT-SORT | 8.90 | 493 | 90.7% | 471 |
| YOLO26s + ByteTrack | 9.36 | 497 | 90.7% | 477 |

The reference is saved desktop predictions, not human labels. “Retained” does not mean recall against ground truth, and additional selections are not automatically false positives. Confidence scores from different model sizes are not calibrated probabilities. Thresholds were held constant rather than tuned to improve these counts.

![Measured speed and reference agreement](images/nano-model-tracker-comparison.png)

The n engine's inference including copies takes about **35 ms**, versus **71 ms** for s. Replacing BoT-SORT with ByteTrack reduces tracker work from roughly **12 to 3 ms** in the s runs. Overall speed gains are smaller because decoding, resizing and geometry remain. Tracker boxes feed the next ROI, so different trackers can change subsequent detector inputs even when weights and thresholds are identical.

In matched selected frames, s + ByteTrack differs from the Nano s + BoT-SORT angular-rate output by about 0.52 deg/s median and 2.95 deg/s p95. For n + ByteTrack, the differences are about 0.83 and 6.29 deg/s. These are differences from a baseline with the same source-coordinate/filter geometry, not physical angular-rate errors. The fixed-12mm photo-derived calibration assumption remains approximate. The baseline also uses BoT-SORT, so agreement is not an independent accuracy ranking.

![A real source frame illustrating a missed selection](images/nano-small-model-miss-example.png)

## Two different uses of optical flow

BoT-SORT already uses sparse optical flow to estimate camera motion and adjust track predictions. It does not stabilize the image before YOLO. ByteTrack omits that compensation and uses a different Kalman box representation. See the [BoT-SORT paper](https://arxiv.org/abs/2206.14651), [ByteTrack paper](https://arxiv.org/abs/2110.06864), and the vendored implementations in `nano_botsort/`.

The new optional **target-flow ROI** follows points inside the last selected ball box and proposes the center of the next crop. YOLO still runs on every processed frame and must confirm a selected observation. Flow alone never creates a detection or usable angle.

```mermaid
flowchart TD
    A[Latest source frame] --> B[Fit full tracker image]
    B --> C{Target flow enabled and anchor valid?}
    C -->|yes| D[Local feature flow and forward-backward check]
    C -->|no| E[Existing motion-based crop prediction]
    D --> F{Consistent points?}
    F -->|no| E
    F -->|yes| G[Propose crop center]
    E --> H[ROI policy and periodic full-frame scan]
    G --> H
    H --> I[Crop, letterbox, GPU YOLO]
    I --> J[Selected tracker and 0.50 selection gate]
    J --> K[Restore source coordinates, motion, angular geometry]
    J --> L[Seed flow from the current selected detector box]
    L --> C
```

The implementation uses at most 40 corners, requires at least six consistent points and 60% survival, limits forward/backward error to 1.5 tracker-image pixels, rejects poor photometric matches, and expires an unrefreshed detector anchor after 200 ms. The existing 750 ms full-frame scan and 500 ms ROI fallback remain. No points or an occluded target causes a fallback, not an invented observation. Optical flow cannot bootstrap a ball that YOLO has never confirmed.

The first version still built gradients and pyramids over the entire tracker image. A mask restricts accepted corners but does not remove the full-image gradient cost. The revised version crops before corner extraction and before forward/backward pyramidal LK, then restores global feature coordinates. This reduced average target-flow CPU overhead across all replay frames by about **75%**:

| ByteTrack profile | No target flow FPS | Full-image target flow FPS | Local target flow FPS | Local-flow selected frames |
| --- | ---: | ---: | ---: | ---: |
| YOLO26n | 14.45 | 12.11 | 13.55 | 302 |
| YOLO26s | 9.36 | 8.20 | 9.09 | 497 |

Mean flow-plus-reseeding cost fell from 11.63 to 2.90 ms for n, and 17.91 to 4.56 ms for s. These costs are already included in preprocessing/geometry timers and must not be added to total time again. The local version still adds work without reducing the fixed-size CNN, so it is not enabled by default. One extra retained desktop-positive frame for s is not sufficient evidence of a general improvement.

![Target-flow CPU cost before and after local cropping](images/nano-local-flow-cost.png)

The [OpenCV optical-flow tutorial](https://docs.opencv.org/4.x/d4/dee/tutorial_optical_flow.html) explains brightness consistency and neighboring-motion assumptions. Exposure changes, smooth ball surfaces, occlusion and blur can violate them. We propose crops instead of warping the full image; warped-image angular geometry would also need an inverse image transform.

## Detector cadence experiment

`benchmark_flow_cadence.py` tries skipping alternate detections only when target flow is consistent. Invalid flow immediately falls back to detection. Flow-only rows explicitly have `selected=None` and no usable angular rate. They are advisory image motion, not fresh YOLO detections.

| ByteTrack profile | Every-frame replay FPS | Cadence replay FPS | Fresh YOLO calls/s in cadence | Angular-rate frames: every-frame / cadence |
| --- | ---: | ---: | ---: | ---: |
| YOLO26n | 14.45 | 14.14 | 12.50 | 296 / 198 |
| YOLO26s | 9.36 | 10.64 | 8.59 | 477 / 343 |

Only 79 n frames and 133 s frames could use flow-only advice. A guard avoids resizing when a feature seed has already failed; it preserves all semantic records and improves the initial cadence implementation's 13.52/10.32 FPS to 14.14/10.64. Flow advisory center disagreement against full-detector predictions reaches about 8.92/9.90 source pixels at p95, without labeled truth. The limited whole-frame speed gain and loss of fresh angular observations do not support making this the default.

## Live capture limitation

Four physical-input profiles were attempted, but the original USB frames contained colored vertical stripes. A separate process without TensorRT also captured corrupted frames. Switching MJPEG/YUYV and 720p/1080p did not restore the input. A raw JPEG packet also decoded as incomplete on the desktop. These facts place the observed failure before detection/tracking; its physical cause is unconfirmed. The recorded live timings are diagnostic only and excluded from model recommendations. Camera-body display and HDMI/card connections need confirmation before a valid physical-scene retest.

The runtime was restored to s + BoT-SORT, target flow off, preserving the previous screen-smoothing setting. Restoration of software is not a claim that the camera input recovered.

## What changed, how, and why

| Change | Implementation and purpose | Status |
| --- | --- | --- |
| Model/tracker selection | Factory constructs actual `BYTETracker` or `BOTSORT`; launcher validates `TOAD_MODEL` and `TOAD_TRACKER`. No unused BoT-SORT GMC runs in ByteTrack mode. | Available; original default retained |
| Local target flow | Crop before gradients and LK pyramids; preserve feature coordinates and reject unreliable motion. | Optional experiment |
| Guarded cadence | Skip only eligible alternate detections; no fake detector score or angle on flow-only rows. Avoid redundant resize when no feature seed exists. | Benchmark only |
| CPU worker count, previous round | Three OpenCV workers replace the fixed single-thread setting, leaving room for capture. | Retained |
| Exact partial top-k, previous round | Partition scores, preserve tied-cutoff order, then sort only retained scores. | Retained |
| Latest-frame scheduling | One replaceable capture slot prevents an unbounded inference backlog. | Existing mechanism retained |
| Runtime cleanup, previous round | Stop the old offline viewer holding another CUDA context. | Retained |

The project suite passed **357 tests**. Tests cover both trackers' missing/reacquired observations, flow displacement and expiry, featureless/occluded rejection, local work bounds and preservation of full-frame reacquisition. Every recorded-video variant ran on the Nano's existing GPU engines. Bundle hash verification passed.

## Choose a profile

Stop the current live process before launching another. On Nano, run from `~/toad_desktop`; refresh the browser to load the model/tracker label.

```bash
# Fastest tested every-frame combination; reduced reference coverage.
TOAD_MODEL=yolo26n TOAD_TRACKER=bytetrack bash start_gh5_live.sh

# Smaller change, retaining the s detector.
TOAD_MODEL=yolo26s TOAD_TRACKER=bytetrack bash start_gh5_live.sh

# Original quality-oriented default.
TOAD_MODEL=yolo26s TOAD_TRACKER=botsort bash start_gh5_live.sh

# Experimental local target-flow crop proposals.
TOAD_MODEL=yolo26s TOAD_TRACKER=bytetrack TOAD_FLOW_ROI=1 bash start_gh5_live.sh
```

The launcher keeps smoothing off by default; `TOAD_DETECTOR_BLUR_SIGMA=2` reproduces the prior screen-picture experiment. Do not infer that smoothing helps real moving balls.

For a reproducible offline run, choose a new output directory:

```bash
python3 benchmark_realtime.py --engine models/yolo26n_640x384.engine \
  --video videos/P1014364.desktop_ffv1.avi --tracker-config bytetrack_realtime.json \
  --roi --opencv-threads 3 --photo-profile calibrations/photo_estimates/photo_12mm.json \
  --focal-mm 12 --photo-mapping center_crop --capture-mode offline_gh5_recording_fixed12mm \
  --output results/new-n-bytetrack-study
```

[Structured measurements](measurements/2026-11-04-nano-tracker-flow/report.json) retain engine/video/source hashes and all 14 variants. Raw JSONL, scripts, diagnostic capture packets and original frames remain outside Git under `results/nano-tracker-flow-20261104/` locally and `~/toad_desktop/results/` on Nano. The earlier [latency optimization report](nano-latency-optimization.md) covers CPU/GPU utilization, power warnings and capture-path alternatives.
