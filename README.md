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
- **Process video now:** choose a model and device, then click **Load comparison**. Pause and click a target on the right to select it.
- **Saved results:** replay an earlier experiment. Only the analyzed part is available.

You can pause, step one frame at a time, drag the timeline and change playback speed.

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
