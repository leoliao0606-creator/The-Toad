# Portability, Identity and Ball Tracking Implementation Plan

> **For Hermes:** Use subagent-driven-development skill to implement this plan task-by-task.

**Goal:** Provide portable local demonstrations, explain the complete repository, add ball tracking, and separate temporary trajectories from experimental face identity reassociation.

**Architecture:** Preserve the current detector/tracker contracts and baseline measurements. Resolve optional PyTorch devices explicitly, add an opt-in YuNet/SFace appearance gallery with a separate identity field, and expose sports-ball configurations and user-provided video files through the local viewer. Keep measurement evidence distinct from compatibility design.

**Tech Stack:** Python/OpenCV CPU core; optional MediaPipe/PyTorch/Ultralytics; browser UI; pytest and headless browser checks; GitHub Actions OS matrix.

## Task 1: Portable runtime and documentation

**Files:** `src/toad_vision/devices.py`, `tests/test_devices.py`, `pyproject.toml`, `README.md`, `.github/workflows/tests.yml`, portable environment documentation.

1. Add behavioral tests for CPU/CUDA/MPS/auto selection and explicit unavailable-device failure without requiring GPU libraries in core tests.
2. Implement a small lazy device resolver and synchronization helper with requested/resolved device metadata. Auto selects an available accelerator or CPU; explicit requests fail rather than silently changing devices.
3. Make general YOLO example configs use portable auto selection. Preserve historical measured configurations in archived results.
4. Rewrite setup around a CPU demonstration that needs neither CUDA nor the author's footage paths. Include Windows PowerShell, macOS and Linux setup, optional CUDA/MPS, dependency/codec caveats and actual validation status.
5. Describe every public repository directory by function, including all source modules. Move the original Linux/CUDA environment snapshot into an explicitly platform-specific location.
6. Add a core pytest CI matrix for Windows/macOS/Linux using generated fixtures. Do not claim these jobs ran before they are actually executed remotely.
7. Obtain independent spec review, then quality review and run focused checks.

## Task 2: Experimental face identity reassociation

**Files:** `src/toad_vision/identity.py`, `types.py`, `backends.py`, `selection.py`, focused identity/selection/backend tests, `scripts/download_models.py`, `configs/yunet_sface.json`.

1. Test short track expiration versus appearance identity retention, one-to-one matching, cosine threshold/margin rejection, missing/invalid features, and loss/reacquisition behavior.
2. Keep `track_id` as the short trajectory identifier. Add nullable `identity_id` for opt-in appearance associations; do not relabel every track as a known identity.
3. Add YuNet + SFace face alignment/feature extraction and a bounded, in-memory, per-session gallery. Use conservative similarity and ambiguity gates. Store no embeddings in result logs. Long absence, side profiles, tiny faces and similarity can still fail.
4. Keep target selection tied to a selected identity when available, allowing a new track with the same confidently associated identity to reacquire it. Absent/ambiguous identity yields no selected target. Baseline selection remains unchanged for backends without appearance IDs.
5. Fetch the official versioned SFace asset with a pinned SHA-256. Provide explicit opt-in configuration and document CPU processing scope and uncertainty.
6. Integrate portable device selection from Task1 into YOLO and keep timed accelerator work synchronized.
7. Obtain independent spec and quality reviews. Real video results require actual execution; synthetic feature tests do not establish recognition accuracy.

## Task 3: Ball tracking and portable viewer inputs

**Files:** `configs/yolo26n_ball_bytetrack.json`, `configs/yolo26s_ball_botsort.json`, appropriate ball tracker YAML, `viewer_engine.py`, `viewer.py`, viewer assets, `benchmark.py`, viewer/browser tests.

1. Add sports-ball-only configurations with explicit COCO class32, task label, confidence and tracker settings. Describe this as sports-ball detection used on basketball footage, not a basketball-specific classifier.
2. Add both candidates plus the face-ReID candidate to the viewer. Preserve existing face/person baselines and source-coordinate target controls.
3. Add repeatable `--video PATH` CLI registration, so another computer can run its own recording without the developer's inventory or absolute paths. Relocate saved sources only when their identity can be verified; never silently attach logs to a different file.
4. Serialize/display both track and appearance identity fields consistently. Explain that seek/source/model changes reset identities and that identity reassociation is experimental.
5. Add portable benchmark `--device` override and SFace asset hashing; preserve metrics task-label validation for face, person and sports ball.
6. Remove Linux-only browser-test assumptions where practical; add package `__main__`/documentation examples as needed with Task1 coordination.
7. Test catalog registration, ball labels/classes, source relocation, identity rendering/selection, and device override. Obtain independent spec and quality review.

## Task 4: Real measurements and next steps

1. Run ball configurations on the supplied recordings and inspect annotations. Record detections/selected continuity and timing as observations; accuracy remains null without labels.
2. Run a full face-ReID recording and compare trajectory IDs against appearance IDs and visible reacquisition. Inspect false merges as well as apparent successes; make no guaranteed-identity claim.
3. Re-run the actual browser checks, full regression and dependency validation. Restart the local demonstration after loading the final code.
4. Verify AGENTS is ignored and project text remains English. Write a measured progress report plus an ordered next-step recommendation grounded in target loss, ball misses, annotation and calibration needs.

## Completion boundaries

Linux actual execution, Windows/macOS-compatible code and a configured CI matrix are different evidence levels. An appearance gallery can reassociate a face but cannot promise persistent identity under all reentry conditions. A sports-ball class can detect basketballs but still misses small, blurred or occluded balls. Intrinsics, labeled accuracy and physical camera-to-result latency remain unmeasured until their required data exists.
