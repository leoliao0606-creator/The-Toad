# Synchronized Comparison Viewer Implementation Plan

> **For Hermes:** Use subagent-driven-development skill to implement this plan task-by-task.

**Goal:** Let the user inspect matching raw and detected video frames, process recordings interactively, and understand the existing vision work.

**Architecture:** A local-only Python HTTP server streams a single combined JPEG containing raw and annotated views from the same decoded frame. Plain HTML/CSS/JavaScript provides transport, source/backend selection, target clicking, and an educational inspector. Existing backend, selector, coordinates, and result files remain authoritative.

**Tech Stack:** Existing Python/OpenCV environment, standard-library HTTP/threads, local browser, pytest, headless Playwright for UI verification. No hosted service or new production framework.

## Task 1: Playback and inference engine

**Files:** Create `src/toad_vision/viewer_engine.py`, `src/toad_vision/viewer.py`, `tests/test_viewer.py`.

1. Test shared-frame raw/overlay rendering, saved coverage boundaries, seek and step behavior, target loss and selection, source-coordinate mapping, missing logs and unknown IDs.
2. Discover recorded runs under `results/`, video inputs from `data/inventory.json`, and four known backend configs. Expose opaque IDs; do not accept arbitrary browser paths.
3. Implement paused-by-default saved replay and fresh per-frame local inference. Restore source coordinates and reuse target selection; distinguish saved selection from interactive selection. Seeking fresh inference resets backend tracking and target state explicitly.
4. Decode once for each frame and encode a combined raw/overlay JPEG. Publish image and telemetry atomically with a revision. Report timestamps, source geometry, coverage, target state, detections, known/null yaw, timing scope, and precise errors.
5. Add play/pause, bounded seek, frame step, speed, configuration loading, and source-coordinate click selection for fresh inference. Limit saved playback to logged coverage; never show an unprocessed tail as detected footage.
6. Expose localhost endpoints `GET /api/catalog`, `GET /api/state`, `GET /api/frame?after=N`, `POST /api/control`, and explicit static assets. Preserve failures in state rather than silent model fallback. Add `toad-viewer` CLI with port/root options.
7. Run targeted behavioral and HTTP tests; obtain independent specification review and then quality review.

## Task 2: Visual interface

**Files:** Create `src/toad_vision/viewer_assets/index.html`, `viewer.css`, `viewer.js`.

1. Build an English dark olive inspection interface with a prominent synchronized source/detection canvas, simple transport, frame slider, mode/run/video/backend selectors, and a telemetry inspector.
2. Use one combined image from one API response; update associated telemetry with that image. Allow keyboard Space and arrow stepping, playback speed, seek, and clicking the detected side with correct source-coordinate mapping.
3. Keep saved and freshly processed data labels explicit. Show logged prefix coverage, model label face/person, ambiguous/lost states, and unknown calibration. Confidence is not accuracy; backend time is not physical latency.
4. Add concise explanations of decode/detect/track/select/calibrate/report and the meaning of box colors/IDs. Present errors and loading state accessibly, without duplicate requests or unbounded object URLs.
5. Verify layout, playback, pause/step/seek, mode/model selection, click selection, and error handling in headless Playwright; inspect screenshots.

## Task 3: Integrate, demonstrate, and teach

**Files:** Modify `pyproject.toml`, `README.md`, and `AGENTS.md`; create `docs/system-walkthrough.md` and viewer instructions.

1. Add the CLI entrypoint and package static assets. Record the user's expectation that explanation and independent operation are part of delivery.
2. Run actual saved footage and fresh YuNet inference; verify at least one requested GPU backend with host device access. Keep model inference separate from cached-result rendering in every claim.
3. Launch the local viewer and provide its address. Explain current project modules, results, constraints, tests, dependencies, and completion-sound configuration using concrete file and frame examples.
4. Run the full regression suite, dependency checks, English-only project scan, and independent integration review. Document performance/accuracy/calibration/live-camera limits without fabricated results.

## Acceptance

- The user can see raw and detected versions of the same frame together, pause, step, and seek.
- Saved replay exposes its analyzed prefix and exact recorded source; fresh processing covers the selected recording at achievable speed.
- Face/person labels, selection, loss, unavailable angles and timing scopes remain truthful.
- The learning material explains how to operate the viewer and trace one actual frame through the implemented modules.
- Camera-live capture and measured sensor-to-output latency remain deferred until actual input hardware exists.
