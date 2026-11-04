# The Toad

A smart camera gimbal that helps keep a chosen subject in frame. The first hardware goal is a camera that turns left and right to follow a face.

**Available now:** a local video demo that shows the original recording beside face, person or ball detections.

**New to the project?** Start with the [visual system guide](docs/visual-guide.md): rendered architecture, frame flow, model alternatives, target states, motion, browser synchronization and experiment evidence. For the measured 12/60 mm photo calibration and its video integration limits, read [distortion and calibration integration](docs/calibration-integration.md).

For the original Jetson Nano 2GB, use the separate [TensorRT deployment and measured limitations](docs/jetson-nano.md). Its Python 3.6 runtime is separate from the desktop installation below.
For the current desktop-matching model, original footage and web interface, see [Nano desktop parity](docs/jetson-desktop-parity.md).

```text
Your video -> Find targets -> Track and select -> Compare the two views
```

## Run the demo

You need Python 3.11-3.13 and a browser. Start in this repository's folder. A GPU is optional.

**Windows PowerShell**

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\Activate.ps1
```

**macOS / Linux**

```bash
python3 -m venv .venv
source .venv/bin/activate
```

**Then, on any system:**

```bash
python -m pip install -e .
python scripts/download_models.py yunet
python -m toad_vision.viewer --video "your_video.mp4" --port 8766
```

Replace `your_video.mp4` with your video path. Open **http://127.0.0.1:8766**, then press **Play**. Stop the program with **Ctrl+C** in the terminal.

This installs the face demo. For people, balls or additional face models, see [model setup](docs/models-and-tools.md). For installation problems, see [platform setup](docs/cross-platform.md).

## Read the picture

- **Left:** original frame. **Right:** the same frame with detection boxes.
- **Yellow box:** something the model found. **Green box:** your selected target.
- **Blue dashed marker:** a predicted ball position during a short detection gap, not a detection.
- **Run model:** choose a model and device, then click **Load**. Pause and click a target on the right to select it.
- **Saved run:** replay an earlier experiment. Only the analyzed part is available.
- **Hover** a value or status to see what it means and what it does not measure.

You can pause, step one frame at a time, drag the timeline and change playback speed.

The motion panel shows the selected target's estimated speed and direction in **pixels per video second**. Ball predictions last at most 0.5 s. Camera movement and zoom affect these readings; actual metres/second are unavailable. See [motion and occlusion](docs/motion-and-occlusion.md).

Both sports-ball configurations now use **single-ball mode at confidence ≥0.50**: each qualified observation belongs to logical target **B1**, even if the backend changes its T ID. Multiple eligible boxes resolve to the highest confidence. The inspector shows both IDs, for example **B1 · T43**. Missing or lower-score observations still leave the target unavailable; a later qualified detection automatically resumes B1. See [single-ball tracking](docs/single-ball-tracking.md).

The **Angular velocity** panel and right-hand overlay show signed camera-relative yaw rate in **deg/s** and **rad/s**. All 19 existing compatible recordings automatically select photo-derived geometry by source hash and their file-level focal snapshot: 12/60 mm use the measured endpoints, while interior settings such as **27 mm** use an explicitly unvalidated endpoint interpolation. Outputs stay **Approximate**, with actual 8/5 endpoint provenance and zero directly measured views at interior settings. These estimates assume constant focal length and a centered crop; they do not compensate zoom or establish video accuracy. Strict video-calibration upload remains available. Three actual observations are required for velocity; missing targets clear rates. See [photo-estimate operation](docs/photo-calibration-estimates.md) and [formulas](docs/angular-velocity.md).

## How the pipelines run

**Each session runs one selected detector/tracker pipeline.** The seven options are alternatives, not seven models running together. Steps connected by `->` execute in order. YuNet and YOLO do not currently detect faces, people and balls in parallel.

Fresh processing in the viewer follows this flow for every frame:

```mermaid
flowchart TD
    accTitle: Fresh Viewer Per Frame Processing
    accDescr: One decoded image supplies the original display and one selected detector/tracker pipeline. Source-pixel observations feed selection and motion before the synchronized pair is shown.
    A["Video file"] --> B["Decode one frame + source-video timestamp"]
    B --> C["Original view: scale for display"]
    B --> D["Resize a copy for inference"]
    D --> E["Run ONE pipeline from the table below"]
    E --> F["Map boxes back to original-video pixels"]
    F --> G["Choose the observed target"]
    G --> H["Estimate image velocity / short ball-gap position"]
    H --> I["Draw boxes and motion on a copy of the decoded frame"]
    C --> J["Display the synchronized pair + frame information"]
    I --> J
```

The two views branch from the **same decoded frame**. This is a display branch, not parallel model inference. One worker processes frames and commands sequentially; the HTTP server and browser handle interaction separately.

<details>
<summary>All seven detector/tracker pipelines, step by step</summary>

The resize preserves aspect ratio. Widths below are the current configuration defaults. A **T ID** is a short track; a **P ID** is an experimental face-appearance association.

| Selected option | Steps inside this pipeline |
| --- | --- |
| **YuNet + IoU** | Resize to 640 px wide -> **YuNet** detects face boxes and landmarks -> filter/clip valid face boxes -> **IoU associator** matches overlapping boxes across frames -> face boxes with T IDs. |
| **MediaPipe + IoU** | Resize to 640 px wide -> convert BGR to RGB -> **MediaPipe FaceDetector**, in VIDEO mode, runs the short-range **BlazeFace** model with its internal 128 x 128 input -> filter/clip face boxes -> our **IoU associator** assigns T IDs. MediaPipe's video processing does not replace our explicit track-ID association. |
| **YuNet + SFace** | Resize to 960 px wide -> **YuNet** finds face boxes and landmarks -> **IoU associator** assigns T IDs -> crop/align each eligible face using its landmarks -> **SFace** extracts an appearance vector -> compare with the in-memory appearance gallery -> create a new P ID or reuse an unambiguous match. A small, clipped or unsuitable face can retain its box/T ID without a P ID. |
| **YOLO26n + ByteTrack** | Resize to 640 px wide -> **YOLO26n** detects objects, retaining COCO **person (class 0)** boxes -> **ByteTrack** predicts track motion and associates high-/low-confidence boxes -> person boxes with T IDs. There is no second face detector in this path. |
| **YOLO26s + BoT-SORT** | Resize to 640 px wide -> **YOLO26s** detects objects, retaining **person (class 0)** boxes -> **BoT-SORT** uses sparse optical flow for camera-motion compensation and associates boxes with track motion -> person boxes with T IDs. Appearance ReID is disabled. |
| **YOLO26n + ByteTrack / sports ball** | Resize to 960 px wide -> **YOLO26n** detects objects, retaining **sports ball (class 32)** boxes -> **ByteTrack** associates ball boxes -> ball boxes with T IDs. This reuses the person option's YOLO26n weights with different class, resolution and tracker settings. |
| **YOLO26s + BoT-SORT / sports ball** | Resize to 960 px wide -> **YOLO26s** detects objects, retaining **sports ball (class 32)** boxes -> **BoT-SORT** compensates for camera motion and associates ball boxes -> ball boxes with T IDs. This reuses YOLO26s weights; appearance ReID is disabled. |

YuNet and SFace run **in sequence**: SFace needs the faces and landmarks found by YuNet. IoU association, ByteTrack, BoT-SORT and the later Kalman motion estimator are tracking/math components, not extra pretrained detector downloads. BoT-SORT's camera-motion compensation adjusts track association; reported image velocity still includes camera movement and zoom.

Implementation: [detectors and trackers](src/toad_vision/backends.py), [appearance gallery](src/toad_vision/identity.py), and [configuration files](configs/).

</details>

<details>
<summary>What happens after tracking: selection, speed, prediction and outputs</summary>

Every selected detector/tracker feeds the same downstream components:

1. **Choose one target.** Face/person selection acquires a unique tracked candidate or uses your click, then follows that track; multiple candidates can be ambiguous. SFace can reacquire a matching appearance hypothesis. The two sports-ball configurations instead assume a single ball and assign the highest-confidence observation at or above 0.50 to B1, independently of T ID. Missing qualified observations produce no selected target.
2. **Estimate image motion.** Pass the selected center in original-video pixels and the source timestamp to **TargetMotion's constant-velocity Kalman filter**. After three actual observations, publish horizontal/vertical velocity, speed and direction. This adds no neural-network model and does not depend on playback speed.
3. **Handle a missing ball.** If the selected sports ball disappears after sufficient history, forecast its position for at most 500 ms while its predicted center stays inside the frame. Draw the blue advisory marker/spread. The selected target remains missing, yaw is withheld, and forecasts do not become new observations. Other target classes do not use this gap prediction. There is no full future-trajectory curve yet.
4. **Convert eligible motion into angular velocity.** With matching fixed-state calibration, transform the filter's same-time source position and two-dimensional velocity through the local undistortion derivative. Publish camera-relative yaw rate in radians/second and degrees/second. Warmup, missing targets, invalid geometry and unvalidated zoom leave rates empty.
5. **Prepare the result.** The viewer combines the original view, annotated view and matching frame information. New benchmark runs save both motion and angular telemetry in frame logs. Reloading, changing/clearing the target or seeking nonsequentially resets motion history. Every source/model Load clears the viewer's calibration binding; seeking within the loaded video retains it.

The related workflows have distinct jobs:

| Workflow | Actual sequence |
| --- | --- |
| **Offline benchmark** | Decode frame/timestamp -> resize -> selected detector/tracker -> select in inference-image coordinates -> restore source-pixel coordinates -> motion estimation -> optional calibrated yaw and yaw rate -> write frame/timing logs and optional annotated video -> aggregate measurements and provenance. GUI processing does not automatically save this benchmark. |
| **Saved-run replay** | Verify the recording against its saved hash, when present -> decode requested frame -> read that frame's saved detections, selection and motion -> draw the synchronized pair. No detector, tracker or motion estimator is rerun. Old logs without motion remain unavailable. |
| **Camera calibration** | Generate or inspect a chessboard -> measure its printed squares -> capture each fixed focal length/mode -> find corners -> fit K and distortion -> validate and preserve provenance. Measured 12/60 mm still-image fits now exist; matching video calibration remains unavailable. See [integration review](docs/calibration-integration.md). |
| **Optional angular calculation** | Benchmark calibration arguments or fresh viewer Calibration control -> validate fixed focal/capture geometry -> undistort the actually selected center for yaw -> map matching filtered position/velocity to camera-relative yaw rate. No motor control is connected. |
| **Controlled-gap evaluation** | Load a saved ball-detection log and verify its recording hash -> deliberately withhold one track's observations for a specified interval -> run the same motion estimator -> compare valid forecasts with withheld detector centers -> save errors, traces and paired previews. This tests artificial detector gaps, not independently labeled hidden-ball accuracy. |

Implementation: [viewer](src/toad_vision/viewer_engine.py), [target selection](src/toad_vision/selection.py), [motion](src/toad_vision/motion.py), [benchmark](src/toad_vision/benchmark.py), [calibration](src/toad_vision/calibration.py), [angular geometry](src/toad_vision/geometry.py), and [controlled-gap evaluation](scripts/evaluate_motion_gap.py).

</details>

## Which model should I use?

**Start with YuNet for faces, YOLO26n for people or balls.** Compare alternatives on your own footage.

A **detector** finds boxes in each image; a **tracker** connects them across frames. [YuNet](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet) is the small face detector used by default. Our IoU tracker links boxes by how much they overlap. [SFace](https://github.com/opencv/opencv_zoo/tree/main/models/face_recognition_sface) adds face-appearance comparison to test whether a returning face matches an earlier one.

| Viewer option | Finds | Compute guidance | Strength | Main limitation |
| --- | --- | --- | --- | --- |
| [YuNet + IoU](configs/yunet.json) | Faces | Light CPU workload | Small download; simplest face setup | Small, turned or hidden faces can be missed; returning faces can get new IDs |
| [MediaPipe + IoU](configs/mediapipe.json) | Faces | Light CPU workload | Alternative using Google's short-range BlazeFace | Intended for close-up faces; extra dependencies; no Intel Mac wheel for the pinned release |
| [YuNet + SFace](configs/yunet_sface.json) | Faces and appearance matches | More CPU work per visible face | Experiments with matching a face after it disappears | Slower; can split or confuse identities; still experimental |
| [YOLO26n + ByteTrack](configs/yolo26n_bytetrack.json) | People | CPU or GPU; smaller YOLO | Lower-compute person baseline | Body boxes, not face boxes; no appearance matching or camera-motion compensation |
| [YOLO26s + BoT-SORT](configs/yolo26s_botsort.json) | People | CPU or GPU; more work than `n` | Larger detector; compensates for camera movement | More processing; appearance matching is disabled in our config |
| [YOLO26n + ByteTrack / sports ball](configs/yolo26n_ball_bytetrack.json) | Sports balls | Same `n` model at a larger input size | Starting point for basketball footage | Small, blurred or hidden balls are often lost; IDs can fragment |
| [YOLO26s + BoT-SORT / sports ball](configs/yolo26s_ball_botsort.json) | Sports balls | Same `s` model at a larger input size | Larger detector plus camera-motion compensation | Higher cost; continuous ball tracking is not established |

Compute labels are guidance, not verified minimum hardware. Person and ball options reuse YOLO weights with different settings. Sports-ball detection includes basketballs but does not distinguish sports.

**Tracking names:** IoU means box overlap. ByteTrack also uses lower-confidence detections to continue tracks. BoT-SORT adds camera-motion compensation; appearance matching is off here. See the [tracker guide](https://docs.ultralytics.com/modes/track/). Track numbers do not prove identity.

<details>
<summary>Compute details: CPU, GPU, memory, model size and image size</summary>

These are current project defaults. Download sizes are verified, rounded decimal MB from our [pinned model files](scripts/download_models.py), excluding Python and libraries.

| Model files | Download size | Frame width before inference | Devices supported here |
| --- | --- | --- | --- |
| YuNet | 0.23 MB | 640 px | CPU |
| BlazeFace short-range | 0.23 MB | 640 px; MediaPipe then prepares a 128 x 128 model input | CPU |
| YuNet + SFace | 38.93 MB combined | 960 px; SFace processes aligned face crops | CPU |
| YOLO26n | 5.54 MB | People: 640 px; balls: 960 px | CPU, NVIDIA CUDA, Apple MPS |
| YOLO26s | 20.42 MB | People: 640 px; balls: 960 px | CPU, NVIDIA CUDA, Apple MPS |

The [BlazeFace short-range model](https://developers.google.com/edge/mediapipe/solutions/vision/face_detector) is designed for close-up images; its internal input stays 128 x 128.

- **CPU work:** YOLO `n` means nano; `s` means small. The [official reference](https://docs.ultralytics.com/models/yolo26/#performance-metrics) lists 2.4 / 9.5 million parameters and 5.5 / 20.9 billion operations at 640. These are fused-detector figures, excluding tracking; checkpoint counts can differ. They are not application speed measurements.
- **GPU:** Optional for YOLO; select CPU, CUDA or available MPS in the GUI. Our face adapters use CPU only. Auto prefers CUDA, then MPS, then CPU. CUDA is tested; actual Mac/MPS execution is pending.
- **RAM / VRAM:** File size is not working memory. Libraries, decoded frames and intermediate results add memory use. Minimum RAM/VRAM per option is unverified. CPU mode needs no dedicated GPU memory; larger detectors and inputs generally need more working memory.
- **Image size / latency:** A 960 x 960 YOLO input has 2.25 times the pixels of 640 x 640; runtime need not scale equally. Larger inputs may help small targets at extra cost. SFace adds work per eligible face. Decoding, tracking and display also take time.

</details>

**Measured evidence:** The Linux [initial comparison](docs/measurements/2026-10-25-smoke/README.md) and [face/ball experiments](docs/measurements/2026-10-25-targets/README.md) record offline timings and limitations. Accuracy, reliable reentry, other-computer FPS and physical latency remain unverified. Installation: [model setup](docs/models-and-tools.md).

## What is in each folder?

```text
src/toad_vision/       The video, detection, tracking and calibration code
  viewer_assets/      The browser page and playback controls
configs/              Settings for each model and tracker
data/                 Video lists and recording settings
  raw/                Your local videos
  calibration/        Photos of the calibration board
models/               Downloaded model files
results/              Experiment logs, timings and annotated videos
scripts/              Download models, repeat experiments and check the viewer
tests/                Automated checks
docs/                 Explanations, setup help and experiment reports
  plans/              Implementation plans
  measurements/       Saved evidence from experiments
requirements/         Saved software setups
  platform/           Exact versions from specific test machines
.github/workflows/    Automatic tests for Windows, macOS and Linux
```

Videos, model weights and generated results are excluded from Git. The file-by-file explanation is in the [system walkthrough](docs/system-walkthrough.md).

## Current limits

Tracking can lose a target or assign a new number after it leaves the image. Recognizing a returning face is still experimental. Real 12/60 mm photo fits now support approximate runtime angles under explicitly assumed 4:3-to-16:9 geometry and fixed focal state. Their actual 8/5 view counts, unverified video mapping and lack of per-frame zoom telemetry still prevent a validated-video accuracy claim. Matching video calibration, live camera input and motor control remain pending.

The demo has been tested on Linux. Windows and macOS testing is still pending. See [results and next steps](docs/progress-2026-10-25-portability-and-targets.md).

Standalone Nano USB capture and latest-frame scheduling: [real-time deployment](docs/nano-realtime.md).
GPU verification, measured CPU optimizations and remaining latency work: [Nano latency optimization](docs/nano-latency-optimization.md).
YOLO26n/s with ByteTrack/BoT-SORT and optical-flow trials: [Nano model/tracker comparison](docs/nano-model-tracker-flow.md).

## STM32H7 motor control

The [STM32H7 driver and bench tools](Stm32H7Driver/README.md) provide three-axis motor control firmware, a reusable serial client, a control GUI, and motor characterization tools. See the [command guide](Stm32H7Driver/COMMANDS.md) for setup and usage.
