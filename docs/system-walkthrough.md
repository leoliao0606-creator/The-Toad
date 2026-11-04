# Understanding The Toad Vision MVP

This guide traces actual files and one real frame through the implemented system. The first delivery is an offline vision evaluation platform. The comparison viewer adds interactive inspection and local inference on recorded video. Motor control, IMU stabilization, live camera capture, and embedded deployment remain future work.

For the picture-first explanation, start with the [visual system guide](visual-guide.md). It supplies rendered architecture, frame/coordinate flows, model alternatives, selection states, ball-gap handling, browser sequence and evidence flow, with editable Mermaid sources. This walkthrough provides the file-by-file detail behind those diagrams.

## Start with a visible example

Create and activate the portable environment from the root README, then launch the local viewer from the repository root:

```bash
python -m toad_vision.viewer --video "path/to/your_video.mp4" --port 8766
```

Open `http://127.0.0.1:8766`. The left half shows the decoded recording; the right half shows the same frame with detections and target state. Both halves come from one decoded image, so they cannot drift like two independent video players. Both views are resized for display; the model's actual inference resolution is a separate configuration value.

A fresh clone can process its own supplied video; the following worked example additionally requires its original saved logs and source. When those are present, select the saved `face_point_selection_demo`. Its source is `close_up_attack.mp4`, whose metadata records 60 mm. Only its first 120 frames were analyzed in that saved run; the original has 555 frames. The interface must expose this prefix rather than suggesting that the whole recording has saved recognition results.

Switch to **Run model** to run a selected backend while the recording is decoded. This mode uses the current computer's processing resources and can cover the complete recording. It does not connect to a camera. Playback can fall below the nominal recording frame rate when inference takes longer than a frame period.

All project UI and files are English. Conversation explanations can be Chinese, matching the user's preference.

## Read the picture before the numbers

- **Amber box:** an available associated detection.
- **Green box and dot:** the currently selected target and its box center.
- **Track ID:** the tracker's association hypothesis, not proof of a person's identity.
- **Confidence:** a detector score, not measured accuracy or the probability that tracking will remain correct.
- **Ambiguous:** several candidates are present and no explicit target has been chosen.
- **Waiting:** a requested/unique candidate has not yet been acquired.
- **Lost:** the previously selected ID is missing; selected-target output is cleared.
- **Uncalibrated:** no geometry is loaded, so angular output is unavailable.
- **Approximate:** a photo fit is active under explicit fixed-focal/crop assumptions; numeric values are marked with `≈`.

In saved mode, these states come from the original run logs. Changing playback does not edit those results. In fresh processing mode, click inside a box on the right side to choose a target. Resetting or seeking can reset tracker state; compare IDs only within a continuous tracking segment.

For precise selection, pause before clicking. If a click arrives during playback, the interface pauses and asks you to select again on the stopped frame. The request includes the displayed frame ID so a delayed click cannot be applied to a different frame. Multiple browser tabs control the same local playback session.

## One real frame, step by step

Use frame 0 of `close_up_attack` in the YuNet saved run. The recording is 3840 by 2160 pixels. The benchmark provided YuNet a 640 by 360 image, with a scale factor of one sixth in each direction.

The first face detection was recorded as:

```json
{
  "bbox": [1816.0918579101562, 356.1386260986328, 2000.8394165039062, 631.8019409179688],
  "center_px": [1908.4656372070312, 493.9702835083008],
  "confidence": 0.9045014977455139,
  "label": "face",
  "track_id": 1
}
```

These are **original source-video pixels**, after restoring the one-sixth inference coordinates. `bbox` means `[left, top, right, bottom]`; the origin is the upper-left corner, x increases rightward, and y increases downward. The center is the average of opposite box edges.

This face center is about 11.53 pixels left of the image's horizontal midpoint, 1920. That is an image-center offset. It is not yet a measured camera yaw angle: a matching calibration for this recording's capture geometry has not been established. The new still-photo fits do not resolve that video-mode requirement.

Two faces exist in this frame. The ordinary YuNet comparison run reports `ambiguous` because auto-selection does not arbitrarily pick one. The separate point-selection demonstration requested source point `(1908.466, 493.970)` and selected the box containing it. Its 117/120 selected-output availability measures the presence of that selected track, not independently labeled accuracy.

## 1. Decoding: obtain a frame and its time

`src/toad_vision/video.py` reads one frame at a time with OpenCV. `VideoFrame` carries the image, frame index, video timestamp, timestamp provenance, and decode wall time. Full video frames are not collected into a RAM list.

Video timestamps describe when a frame belongs in the recording. They are different from the wall-clock time at which the computer processes it. OpenCV position timestamps are preferred; a documented frame-index/FPS fallback is used only when needed. No fallback was needed in the first 12 measured jobs.

## 2. Detection: find faces or people in one frame

`src/toad_vision/backends.py` adapts multiple configurations to a shared contract in `types.py`:

| Configuration | Label | Execution | Association |
| --- | --- | --- | --- |
| YuNet | face | CPU | Explicit greedy IoU association |
| MediaPipe short-range BlazeFace | face | CPU Tasks VIDEO | Explicit IoU IDs in addition to internal video behavior |
| YuNet/SFace | face | CPU | Short tracks plus experimental appearance identity |
| YOLO26n | person | Auto: CUDA / MPS / CPU | ByteTrack |
| YOLO26s | person | Auto: CUDA / MPS / CPU | BoT-SORT, body ReID disabled |
| YOLO26n/s ball configs | sports ball | Auto: CUDA / MPS / CPU | ByteTrack / BoT-SORT |

The detector outputs location and confidence. COCO person boxes surround bodies; a body's center is different from a face's center. Face, person and sports-ball tasks require separate annotations and interpretations. Sports ball can include a basketball but is not a basketball-specific class.

Lazy imports keep a face-only run from requiring every optional model package. Local model files and explicit device availability are checked. Model downloads come from official versioned assets, with pinned SHA-256 digests in `scripts/download_models.py` and `models/manifest.json`.

## 3. Tracking: associate observations over time

A detector does not by itself answer which current box corresponds to a previous target. The basic face associator compares box overlap, called intersection over union (IoU), and assigns a one-to-one match when overlap is sufficient. Missing tracks have a finite retention period; they do not emit invented predicted boxes.

This baseline can fail during fast movement, scale changes, crossing people, or occlusion. In one short sample, YuNet emitted 44 association IDs in 120 frames; another emitted 129. These are observed ID fragmentation counts, not a ground-truth physical identity-switch metric. Better prediction/association and labeled evaluation are next experiments.

ByteTrack and BoT-SORT provide more sophisticated association for the YOLO person baselines. BoT-SORT's configured global motion compensation is a visual tracking feature; it is not an IMU stabilization controller.

## 4. Target selection: decide which observation matters

`src/toad_vision/selection.py` holds a sticky selected ID. With no user selection, it acquires a unique associated candidate. With several candidates, it waits. A user point or ID can make the choice explicit.

After acquisition, an absent selected ID produces `lost`, no selected position, and no usable selected angle. For baselines without appearance identities, a different new ID does not silently become the replacement target. The opt-in YuNet/SFace backend adds a separate appearance `identity_id`; a confident match to that selected hypothesis may reacquire the target under a new short `track_id`. Missing or ambiguous appearance emits no selected target. The in-memory gallery is scoped to one continuous session and resets on source/model changes or nonsequential seeking. It does not provide body ReID for the person backends. Association can still assign the same numeric ID to a different physical person, so sticky selection does not solve identity by itself.

The viewer lets this distinction become visible: detection boxes can remain present while the selected-target state is ambiguous or lost.

The sports-ball configurations now explicitly assume one ball: qualified observations at confidence ≥0.50 belong to logical B1 across T ID changes. This [single-ball policy](single-ball-tracking.md) is separate from the strict face/person association described above.

## 5. Calibration: convert a pixel to a camera ray

`src/toad_vision/calibration.py` generates a chessboard and fits the OpenCV pinhole model from actual board observations. Each focal length and capture mode requires its own measured artifact. The strict path requires at least ten usable views; 15-25 diverse views and held-out checks are the collection recommendation.

`src/toad_vision/geometry.py` validates these parameters:

```text
K = [ fx   0  cx ]
    [  0  fy  cy ]
    [  0   0   1 ]
```

`fx` and `fy` are focal lengths in image pixels, while `cx` and `cy` are the principal point. They are different quantities from the lens's physical focal length in millimeters. Distortion coefficients describe lens/projection deviations from the ideal pinhole model.

For a source pixel `(u, v)`, OpenCV undistortion produces a normalized ray `(x, y, 1)`. The horizontal camera-relative angle is `atan2(x, 1)` radians. With zero distortion, `x = (u - cx) / fx`. Positive x points toward image right; actual motor polarity and camera-to-gimbal alignment still need measurement.

On 2026-10-30, 13 actual 5184×3888 JPEG views supplied measured still-image fits: 8 views at 12 mm and 5 at 60 mm, using the user-measured 24 mm square edge. These are external reports, not accepted runtime video artifacts: their schema differs, their view counts are below the current 10-view loader threshold, and the mapping to 3840×2160 video/focus/stabilization is unverified. See [calibration integration](calibration-integration.md) for measured errors, actual loader checks, point-versus-frame undistortion and the required next measurements. File-level focal metadata and an assumed sensor size remain insufficient substitutes; continuous zoom requires synchronized focal information and a validated model.

Since 2026-11-03, the viewer can also use those exact fits through an explicit [photo-estimate adapter](photo-calibration-estimates.md), preserving actual counts and identifying its crop/resize and fixed-focal assumptions. The known local ball video applies the 60 mm estimate automatically by source hash. Its numbers remain visibly Approximate; this does not turn the photo fits into validated video/zoom calibration.

## 6. Evaluation: preserve evidence and measure the right thing

`src/toad_vision/benchmark.py` joins decoding, resizing, backend inference, selection, optional calibrated geometry, logs and overlay. It writes separate initialization, warmup, and steady timing records; it records source/model/config/code hashes and package versions.

| Artifact | What it answers |
| --- | --- |
| `run.json` | Which source, configuration, options and code produced the run? |
| `environment.json` | Which software and visible host/GPU environment were used? |
| `frames.jsonl` | What boxes and selected-target state were produced in each frame? |
| `timings.csv` | How long did measured processing stages take? |
| `summary.json` | What aggregates and limitations follow from those raw records? |
| `overlay.mp4` | What did the resulting boxes and target state look like? |

`metrics.py` reports operational observations separately from independently labeled quality. Detection presence and selected availability can be counted without labels. Recall, localization/angular error, and ID diagnostics require ground truth and remain null in the current unlabeled runs.

Backend milliseconds include the adapter's actual inference/tracking work. Offline decode-to-output processing time is another scope. Neither measures physical exposure, camera buffering, capture transport, or live queue delay. A fast number does not demonstrate a reliable gimbal loop.

The viewer shows either the saved benchmark's per-frame backend time or the fresh viewer's actual backend time. A saved warmup frame is explicitly identified; its timing is not part of the steady benchmark averages. Fresh UI timings are interactive observations, not replacements for a controlled benchmark. The viewer does not save a new benchmark run or fit a calibration while you browse.

## What the first measurements actually establish

The first comparison used three clips, four candidates, 120 initial frames per job, ten timing warmup frames, width 640, annotated output, and one sequential Python process. Detailed numbers are in `docs/status-2026-10-25.md` and `docs/measurements/2026-10-25-smoke/`.

It established that all four original adapters run in the measured Linux environment on that footage, the logging/overlay pipeline works, and short processing measurements are available. It exposed sparse MediaPipe short-range detections and unstable simple face association in these scenes. It did not establish a winning face model, labeled accuracy, long-run memory/thermal behavior, optical focal constancy, or physical end-to-end latency.

The original software increment had 63 passing tests and no broken dependency requirements. New viewer tests add coverage of frame synchronization, transport, target controls and the browser interface. Synthetic tests validate software behavior; they do not replace real calibration or labeled footage.

## A map of the repository

| Path | Responsibility |
| --- | --- |
| `configs/` | Explicit backend/tracker choices; no hardware platform is hard-coded into the pipeline |
| `data/metadata.csv` | Footage curation and unknown recording settings |
| `data/inventory.json` | Source stream properties, file paths and hashes |
| `data/camera_metadata.json` | Extracted Panasonic camera/lens/focal snapshots |
| `models/` | Ignored downloaded binaries plus versioned origin/hash manifest |
| `src/toad_vision/` | Reusable decoding, inference, selection, geometry, evaluation and viewer modules |
| `scripts/` | Asset download and repeatable comparison matrix runner |
| `tests/` | Mathematical, behavioral, pipeline and viewer regression checks |
| `results/` | Local run artifacts and annotated videos, ignored by Git |
| `docs/measurements/` | Retained measured evidence, excluding original footage |
| `docs/plans/` | Implementation decisions and verification steps |
| `requirements/platform/` | Exact historical OS/Python/accelerator snapshots; not portable installers |
| `.github/workflows/` | Generated-fixture CPU-test matrix for Windows, macOS and Linux |
| `AGENTS.md` | Optional local agent guidance, ignored by Git; shared requirements are in the README |

Original footage remains in the sibling `../test_footage_1` folder. The bilingual handoff remains outside this GitHub repository. Repository text is English; no source videos or large model weights were added to version control. No commit or push was performed as part of these changes.

## The separate Codex completion sound

On the original Linux development computer, this is a user-environment setting independent of the vision project. Other platforms do not need it to run the demonstration. The native user-level `notify` command in `~/.codex/config.toml` invokes `~/.local/share/codex-notifications/notify.py` for the `agent-turn-complete` event. Its WAV keeps the system completion motif, raises its pitch, and adds a short final note. The tested clip lasts 1.17 seconds.

The configuration was backed up; unrelated settings and Claude Code's existing sound were preserved. Validation used the installed command with a synthetic completion payload and actual system audio playback. An already-running session can require reopening to load the updated setting; that test is different from observing a future automatic real-turn notification.

## What to do next

1. Inspect a saved face run, pause on a two-face frame, and compare detection versus selected-target state.
2. Process the same recording locally, click one face, and observe what happens during movement and loss.
3. Compare a person backend while keeping the face/body distinction explicit.
4. Add independent selected-target annotations before judging accuracy or choosing a final model.
5. Extend the existing still-image calibration with enough diverse, matching video-mode views and independent validation before enabling real yaw output.
6. Confirm live capture equipment and timing before measuring camera-to-result latency or integrating motor control.
