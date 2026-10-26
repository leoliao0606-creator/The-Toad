# Cross-platform setup and evidence

The project targets local demonstrations on Windows, macOS and Linux. Its default YuNet/OpenCV CPU route keeps the first run independent of a particular GPU. Optional PyTorch acceleration and MediaPipe introduce additional constraints.

## Evidence levels

| Component | Current status |
| --- | --- |
| Linux CPU | Actually executed on the development system with real recordings and generated-fixture tests. |
| Linux NVIDIA CUDA | Actually executed for original YOLO comparisons; details remain with their measured evidence. |
| Windows CPU | Portable dependencies, paths and commands are provided; CI is configured, but no actual Windows run is claimed yet. |
| macOS CPU | Portable dependencies, paths and commands are provided; CI is configured, but no actual Mac run is claimed yet. |
| macOS MPS | Explicit resolution and synchronized timing are implemented; execution on an Apple GPU remains unverified. |
| Embedded boards | Deferred; no selected deployment platform. Desktop compatibility does not establish board support. |

`.github/workflows/tests.yml` runs core generated-fixture tests on Ubuntu, Windows and macOS with Python 3.11/3.13. It installs no optional GPU models or private source footage. A workflow definition alone is not a passed remote run.

## Portable first run

Create an environment and install the project as described in the root README. Install `.[dev]` only when running development tests. After activation, `python -m ...` works across the three systems. Without activation, substitute the environment interpreter:

| System | Interpreter |
| --- | --- |
| Windows PowerShell | `.\.venv\Scripts\python.exe` |
| macOS/Linux | `.venv/bin/python` |

```bash
python scripts/download_models.py yunet
python -m toad_vision.viewer --video "path/to/your_video.mp4" --port 8766
```

`--video` registers a user-provided path; repeat it for several recordings. Browser controls choose registered IDs, not arbitrary paths. No developer home directory or original GH5 II recording is needed for fresh processing. Saved logs still require their exact source; a matching filename is insufficient.

The browser assets are bundled and need no Node.js build. The application does not create an OpenCV desktop window. CPU decoding and display still cost time; achievable speed depends on codec, resolution and model.

## Binary wheel and OS constraints

OpenCV 4.14.0.94 publishes desktop wheels for Windows x86-64, macOS Apple Silicon with a macOS 13 deployment target, macOS Intel with a macOS 14 target, and Linux x86-64. See the published [OpenCV release files](https://pypi.org/project/opencv-python/4.14.0.94/#files). These package constraints do not establish tests on every platform. Use 64-bit Python 3.11-3.13; older systems and other architectures need separate dependency/build validation.

Optional MediaPipe 0.10.35 provides Apple Silicon macOS, Linux x86-64, and Windows x86-64/ARM64 wheels, but no Intel-macOS wheel; see its [release files](https://pypi.org/project/mediapipe/0.10.35/#files). YuNet and SFace use core OpenCV and are the suggested face route there. MediaPipe's wheel coverage does not override OpenCV's own requirements.

The MediaPipe extra adds `opencv-contrib-python` alongside the core `opencv-python` dependency. YuNet/SFace and YOLO do not require that extra. When both distributions are installed, they share `cv2` and are pinned to the same version. After removing either distribution from that combined environment, reinstall the retained one.

## Optional YOLO devices

Install Torch/TorchVision with the [official platform selector](https://pytorch.org/get-started/locally/), then `.[yolo]`. Explicit CPU-only wheels are available for Windows/Linux. Compatible Apple hardware can expose the [MPS backend](https://docs.pytorch.org/docs/stable/notes/mps.html).

| Request | Resolution |
| --- | --- |
| `cpu` | CPU; the core helper does not import Torch or probe a GPU. |
| `auto` | Available CUDA, then MPS, then CPU. Backend metadata separates requested and resolved device. |
| `0`, `cuda`, `cuda:0` | One explicit CUDA device; fail if unavailable. Other nonnegative indices are supported. |
| `mps` | Explicit MPS; fail if unavailable. |

Device resolution is lazy, so a CPU/YuNet installation needs no Torch. YOLO still requires its optional packages. CUDA/MPS synchronization surrounds timed backend work so asynchronous execution is not reported as completed processing.

`--device cpu` is the predictable benchmark choice on a new machine. MPS availability does not prove support for every model operation. If one fails, select a documented CPU experiment rather than reporting an undisclosed fallback.

The original Debian/NVIDIA exact environment under `requirements/platform/` reproduces its measurements; it is not a portable requirements lock.

## Video codecs and FFmpeg

Viewer/benchmark decoding uses OpenCV. The separate `ffmpeg` executable is unnecessary when that video backend supports the input. `toad-inventory` uses `ffprobe`; install [FFmpeg](https://ffmpeg.org/download.html) and place its tools on PATH for inventory or transcoding.

Original GH5 II recordings use 4K 29.97 fps 10-bit HEVC. Codec behavior can differ across OS/wheel combinations. Test a short input before a larger batch. If needed, make an H.264 copy:

```bash
ffmpeg -i input.MP4 -c:v libx264 -pix_fmt yuv420p -crf 18 -c:a aac compatible.mp4
```

Keep the original. The copy has a different hash and potentially different detection results; benchmark it as a new source. Preserve crop/resize information and revalidate calibration after geometric changes.

## Optional browser checks

`scripts/check_viewer_ui.py` is a real-footage integration check, separate from portable core tests. Install `.[ui-test]`; pass a Chromium-family executable with `--browser-executable` if automatic discovery fails. The supplied test uses `close_up_attack.mp4`; register/supply that exact fixture to reproduce it. A fresh clone can demonstrate its own recording without this fixture.

The script controls the shared viewer session. Core CI does not invoke it or claim browser/GPU measurements on untested machines.
