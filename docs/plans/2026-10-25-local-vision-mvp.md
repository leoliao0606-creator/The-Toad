# Local Vision MVP Implementation Plan

> **For Hermes:** Use subagent-driven-development skill to implement this plan task-by-task.

**Goal:** Reproducibly evaluate local face and person tracking on existing footage, and prepare measured calibration for angular yaw error.

**Architecture:** Separate video decoding, backend inference and tracking, target selection, calibrated geometry, and logging. Keep all control output informational until hardware and sign conventions are measured. Embedded deployment remains a later, unselected phase.

**Tech Stack:** Python 3.13, OpenCV, NumPy, MediaPipe Tasks, Ultralytics YOLO26, pytest, FFmpeg, optional PyTorch CUDA.

## Confirmed requirements

- Laptop inference on Debian 13 and RTX PRO 2000 Blackwell is the MVP.
- Stationary single-axis yaw and one selected face are the initial task.
- Compare YuNet / MediaPipe face detection with temporal association, YOLO26n + ByteTrack, and YOLO26s + BoT-SORT.
- COCO person detection is a distinct task from face localization; never score it as a face detector.
- Cover optical focal length, subject and camera motion, occlusion, and continuous zoom with recorded evidence.
- No assumed motor hardware, capture card, intrinsics, accurate live focal telemetry, or fabricated metrics.
- All repository text is English. Keep the original bilingual handoff outside this repository.

## Inspection evidence

- Repository has no commits and no source files; origin points to The-Toad on GitHub.
- Nineteen existing 4K, 29.97 fps, 10-bit HEVC clips total 605.1045 seconds.
- Camera/lens provenance and focal lengths need confirmation; metadata alone does not establish them.
- Python 3.13.5 and FFmpeg exist. OpenCV, Torch, MediaPipe, Ultralytics, and pytest are initially absent.
- GPU is available outside the execution sandbox: driver 580.142, 8151 MiB VRAM. In-sandbox GPU visibility is absent.

## Shared contracts

`src/toad_vision/types.py` defines `Detection(bbox, confidence, label, track_id)`,
`BackendResult(detections, detector_ms, tracker_ms)`, and `Backend.process(frame_bgr, timestamp_ms)`.
Bounding boxes are xyxy pixels in the provided inference image. Source coordinates must be restored in benchmark logs.
Unknown measurements are JSON null, never zero estimates. Backend elapsed time includes synchronization when CUDA is used.

## Task 1: Calibration and pixel geometry

**Objective:** Provide real chessboard calibration and distortion-aware pixel-to-yaw conversion.

**Files:** Create `src/toad_vision/geometry.py`, `src/toad_vision/calibration.py`, `tests/test_geometry.py`, `tests/test_calibration.py`.

1. Write tests for centered/off-axis rays, sign, distortion, pure resizing, crop transforms, invalid image sizes, and calibration mode mismatches. Run to establish missing implementations.
2. Implement an explicit intrinsics JSON schema per focal length and capture mode with image size, K, distortion, RMS, image counts, and per-view residuals. Validate finite values and positive focal lengths.
3. Implement `pixel_to_yaw(u, v, calibration)` using `cv2.undistortPoints` and `atan2(ray_x, 1)`; source pixels only. Refuse unknown geometry and unmeasured calibration.
4. Implement chessboard generation and per-focal calibration from image directories, with physical square size, at least 10 usable views, mixed-size rejection, and documented quality limits. Save only successful measured fits, no preset K.
5. Run geometry and calibration tests. Obtain independent specification review then code-quality review.

**Verification:** `.venv/bin/python -m pytest tests/test_geometry.py tests/test_calibration.py -q`.
Synthetic tests establish mathematical behavior only; actual intrinsics require photographs of a measured board.

## Task 2: Backends and selected-target state

**Objective:** Swap dedicated face detectors and YOLO tracker combinations behind the shared contract.

**Files:** Create `src/toad_vision/backends.py`, `src/toad_vision/selection.py`, `tests/test_selection.py`, `tests/test_backends.py`, `configs/*.json`, `configs/*track*.yaml`.

1. Write behavioral tests for unique initial acquisition, ambiguity, user point/ID selection, missing target, retention of selected ID, and no automatic switch to a different person. Verify initial failures.
2. Implement lazy imports and a factory `create_backend(config: dict) -> Backend`. Explicit CPU/CUDA options; no silently substituted model/device.
3. YuNet and MediaPipe Tasks VIDEO use CPU and per-frame IoU association; MediaPipe timestamps strictly increase. Describe association limits and preserve selected-target state during loss.
4. Implement explicit YOLO26n + ByteTrack and YOLO26s + BoT-SORT using pinned local weights and tracker config files. Default classes to person, confidence 0.1 for tracker access to low-score detections; no ReID by default.
5. Record model/tracker configuration and model hashes. Expose unseparable detector/tracker stage timing as null rather than claiming exact attribution.
6. Run behavioral tests, followed by independent specification and quality reviews.

**Verification:** `.venv/bin/python -m pytest tests/test_selection.py tests/test_backends.py -q`.
Real backend smoke tests use the same input clip, device, and image dimensions; observed presence is not detection recall.

## Task 3: Reproducible replay and metrics

**Objective:** Replay identical videos, save selected-target coordinates and timing, and evaluate against optional human ground truth.

**Files:** Create `src/toad_vision/video.py`, `src/toad_vision/metrics.py`, `src/toad_vision/benchmark.py`, `tests/test_metrics.py`, `tests/test_benchmark.py`.

1. Write tests for selected-target coverage versus ground-truth recall, labeled center error and ID changes, missing labels, and invalid/mismatched label coordinates.
2. Implement streaming offline decoding, monotonically increasing video timestamps, explicit width scaling, and resource cleanup. No whole-video RAM load.
3. Implement config-based CLI, frame limits, separate warmup, optional point/ID target selection, JSONL detections, CSV stage timing, environment/config/source/model hashes, and optional annotated video.
4. Log original-resolution centers and boxes, selected state, calibration status, nullable yaw radians, timing scopes, initialization/warmup versus steady state, decode/preprocess/backend/selection/geometry/output and processing wall time. Physical scene-to-output latency remains null for offline recordings.
5. Ground-truth input uses explicit selected target, frame ID, visible flag, and source-resolution bbox. Quality metrics remain null without labels; report observational availability separately. Never compare person center error against a face bbox.
6. Run unit and generated-video integration tests, then independent specification and quality reviews.

**Verification:** `.venv/bin/python -m pytest -q`; then short actual-video runs of all available backends with saved command/config/environment.

## Task 4: Dataset inventory, setup, and reports

**Objective:** Turn existing files into an auditable dataset and document remaining data collection.

**Files:** Create `src/toad_vision/inventory.py`, `scripts/download_models.py`, `data/metadata.csv`, `docs/capture-and-calibration.md`, `docs/evaluation.md`, `docs/status-2026-10-25.md`, `README.md`, dependency locks.

1. Inventory source files with ffprobe, metadata, optional SHA-256, and external relative paths; do not copy gigabytes into Git.
2. Inspect sample frames locally. Ask about provenance, scene labels, focal length, stabilization/crop, and intended subject without blocking independent implementation.
3. Install isolated dependencies, fetch official weights, save exact versions and hashes, and test CUDA capability with actual GPU work outside the sandbox if available.
4. Run a short fair face smoke comparison and a separate person smoke comparison; report their limits. Preserve machine-readable results and an annotated example outside tracked source files.
5. Document complete recording matrix at 12 / 18 / 25 / 35 / 50 / 60 mm, static and motion scenes, occlusion, crossing subjects, matching face size series, continuous zoom, and focus/stabilization settings. Unknown focal telemetry disables angular output during zoom.
6. Publish a local status report distinguishing measured, proposed, and blocked work. Verify tracked project text contains no Chinese. Review integration before completion.

## Acceptance and deferred work

The first increment is complete when commands run on actual video, tests validate geometry/loss behavior/metric semantics, and missing evidence is explicit. A winning model, real calibration values, optical focal coverage, ID accuracy, and physical end-to-end latency require labeled recordings and hardware measurements. Live capture follows offline validation; IMU, joystick blending, motors, and board deployment are deferred adapters.
