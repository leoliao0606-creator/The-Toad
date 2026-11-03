# Models and experiment tools

For the first CPU face demonstration, use the root [README](../README.md). This guide adds models, saved experiments and development checks. Commands assume the environment is active and the terminal is in the repository root.

## Choose a model

| Configuration in `configs/` | Finds | Purpose |
| --- | --- | --- |
| `yunet.json` | Faces | Basic CPU face detector and short-term tracking |
| `mediapipe.json` | Faces | Alternative face detector |
| `yunet_sface.json` | Faces | Experimental reassociation of a returning face |
| `yolo26n_bytetrack.json` | People | Smaller person detector with ByteTrack |
| `yolo26s_botsort.json` | People | Larger person detector with camera-motion compensation |
| `yolo26n_ball_bytetrack.json` | Sports balls | Smaller ball detector with ByteTrack |
| `yolo26s_ball_botsort.json` | Sports balls | Larger ball detector with BoT-SORT |

COCO person boxes surround bodies, not faces. Its sports-ball class includes basketballs but does not identify the type of sport. Small, blurred and occluded balls remain difficult.

### Face reassociation

```bash
python scripts/download_models.py yunet sface
```

Select **YuNet + SFace** in the viewer. It runs on CPU using the core OpenCV installation.

`T` labels a short trajectory. It can change when a target disappears. The opt-in SFace candidate adds a separate `P` appearance association, which can link a new trajectory to an earlier face. These are similarity hypotheses, not verified identities. Matching may fail or confuse faces; the current measurements do not establish reliable reentry recognition.

The appearance gallery stays in memory and resets with a source/model change or nonsequential seek. Embeddings are not written into experiment logs. Person and ball baselines do not have persistent appearance identities.

### Alternative face detector

```bash
python -m pip install -e ".[face]"
python scripts/download_models.py mediapipe
```

The pinned MediaPipe release has no Intel-macOS wheel. Use YuNet/SFace there. See [platform constraints](cross-platform.md) for details.

### People and balls

Install Torch/TorchVision using the [official PyTorch installer](https://pytorch.org/get-started/locally/), then:

```bash
python -m pip install -e ".[yolo]"
python scripts/download_models.py yolo26n yolo26s
```

For CPU-only Windows/Linux, the Torch installation can use:

```bash
python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
```

On macOS, use the standard macOS Torch installation. Compatible Apple devices can use MPS.

In the viewer, choose **Run model**, a model, and **Device**, then click **Load**. Loading restarts tracking; the choice applies to that session without editing configuration files. **Auto** prefers available CUDA, then Apple MPS, then CPU. The inspector shows both the **Requested** and **Actual** execution device. Unavailable accelerators are disabled; hover the device menu for the reason.

The three face adapters currently use CPU only. YOLO supports CPU and available accelerators. **Saved run** replays retain their recorded device because replay does not run inference. For command-line experiments, use `--device cpu`, `--device mps`, or `--device 0`. An unavailable explicit request fails rather than silently switching devices. Actual Mac/MPS execution remains unverified in the current evidence.

The original Linux/CUDA dependency list is a [measurement snapshot](../requirements/platform/linux-cuda128-py313.txt), not a general installer for other machines.

## Save an experiment

The viewer's fresh processing is interactive and does not save a benchmark. Use the benchmark command to keep frame results, timing and optional annotated video:

```bash
python -m toad_vision.benchmark --video "your_video.mp4" --config configs/yunet.json --output results/my_face_run --max-frames 120 --warmup 10 --overlay
```

For a CPU ball experiment after installing YOLO:

```bash
python -m toad_vision.benchmark --video "basketball.mp4" --config configs/yolo26n_ball_bytetrack.json --device cpu --output results/my_ball_run --max-frames 120 --warmup 10 --overlay
```

Use a new output directory for each run. Omit `--max-frames` to process the whole recording. The first ten frames in these examples remain logged but are excluded from steady timing.

Runs save source/model/config/code hashes, environment versions, frame logs, timing CSV, summaries and optional overlay video. Counts and selected-target availability are observations; accuracy needs independent labels. Backend time is not physical camera-to-result latency. See [evaluation details](evaluation.md).

New runs also record selected-target image velocity and advisory short-gap ball prediction, with a separate `motion_ms` timing stage. See [motion and occlusion](motion-and-occlusion.md) for operation, units, limits and a reproducible controlled-gap check.

`scripts/run_suite.py` repeats a video/model matrix. The supplied smoke suite references the original developer recordings; change those paths for your own dataset.

## Calibrate the camera

```bash
python -m toad_vision.calibration board --columns 9 --rows 6 --square-mm 25 --output results/chessboard.png
```

Print and measure the board, photograph it at each required focal length and capture mode, then follow the [calibration guide](capture-and-calibration.md). Measured 12/60 mm still-image fits now exist; the [integration review](calibration-integration.md) explains why their view counts and unverified video geometry prevent direct runtime loading. Until matching calibration exists, yaw remains unavailable.

## Run development checks

```bash
python -m pip install -e ".[dev]"
python -m pytest -q
python -m pip check
```

To check the running viewer in a browser:

```bash
python -m pip install -e ".[ui-test]"
python scripts/check_viewer_ui.py --url http://127.0.0.1:8766
```

This check uses the local `close_up_attack.mp4` fixture and changes the shared playback session. It restores the initial saved run afterward. Pass `--all-backends` to include face reassociation and ball candidates, `--browser-executable` to choose a compatible Chromium browser, or `--skip-gpu` to skip all YOLO checks. Core CI uses generated footage and does not require this recording or a GPU.
