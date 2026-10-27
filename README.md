# The Toad

A smart camera gimbal that helps keep a chosen subject in frame. The first hardware goal is a camera that turns left and right to follow a face.

**Available now:** a local video demo that shows the original recording beside face, person or ball detections.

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
- **Process video now:** choose a model and device, then click **Load comparison**. Pause and click a target on the right to select it.
- **Saved results:** replay an earlier experiment. Only the analyzed part is available.

You can pause, step one frame at a time, drag the timeline and change playback speed.

The motion panel shows the selected target's estimated speed and direction in **pixels per video second**. Ball predictions last at most 0.5 s. Camera movement and zoom affect these readings; actual metres/second are unavailable. See [motion and occlusion](docs/motion-and-occlusion.md).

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

Tracking can lose a target or assign a new number after it leaves the image. Recognizing a returning face is still experimental. Live camera input, camera calibration using real photos, and motor control are still pending.

The demo has been tested on Linux. Windows and macOS testing is still pending. See [results and next steps](docs/progress-2026-10-25-portability-and-targets.md).
