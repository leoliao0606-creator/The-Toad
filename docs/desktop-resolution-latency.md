# Desktop compute latency across input resolutions

These measurements use the user's **NVIDIA RTX PRO 2000 Blackwell Generation
Laptop GPU**, PyTorch 2.9.1+cu128, Python 3.13.5 and OpenCV 4.14.0. The native
project backend runs YOLO26s + BoT-SORT, detector confidence 0.10 and B1 selection
confidence 0.50. No screen-smoothing option is applied in this desktop baseline.

The same six original physical GH5 1920x1080 PNG frames are preloaded and cycled.
Each width has 20 warmup frames followed by 200 measured iterations. CUDA is
synchronized around the backend. The full-compute column includes source resize,
model/tracker, source-coordinate selection/motion/geometry and the actual shared
viewer two-panel JPEG rendering, with 960 pixels per panel at every width.
It excludes source acquisition and JPEG capture decoding, HTTP, browser and LCD.
The repeated images are timing controls, not a moving-ball accuracy experiment.

| Model content size | Padded model tensor, W×H | Model + tracker median | Full compute median | Full compute p95 | Compute-only mean FPS |
| --- | --- | ---: | ---: | ---: | ---: |
| 320×180 | 320×192 | 5.02 ms | 8.55 ms | 11.25 ms | 112.5 |
| 480×270 | 480×288 | 5.63 ms | 9.51 ms | 10.58 ms | 104.8 |
| 640×360 | 640×384 | 6.51 ms | 10.72 ms | 11.64 ms | 92.8 |
| 800×450 | 800×480 | 7.97 ms | 14.15 ms | 15.36 ms | 70.0 |
| 960×540 | 960×544 | 9.76 ms | 12.46 ms | 13.60 ms | 79.5 |
| 1280×720 | 1280×736 | 15.31 ms | 21.68 ms | 23.76 ms | 45.5 |
| 1600×900 | 1600×928 | 24.30 ms | 33.12 ms | 35.79 ms | 29.9 |
| 1920×1080 | 1920×1088 | 34.82 ms | 37.63 ms | 40.81 ms | 26.3 |

![Measured desktop resolution sweep](images/desktop-resolution-latency.png)

The camera/capture mode is unchanged; only the model input is resized. Internal
letterbox padding aligns the tensor to stride 32 and is shown separately.
The 800-wide total is slightly slower than the 960-wide total because resizing
1920 to 960 is an inexpensive exact half reduction; arbitrary-ratio resizing
costs more. The detector/tracker timing itself increases with resolution.

Compute-only FPS is not camera FPS or sensor-to-screen latency. A 60-FPS source
can still arrive with hundreds of milliseconds of upstream delay. At 1920,
this implementation's measured compute throughput alone is about 26 FPS; a
latest-frame capture strategy is needed to prevent a faster source from queuing.

## Expected local-camera latency

The earlier physical **laptop** capture optical experiment measured 250.2 ms
median, including stimulus display/compositor, camera/HDMI/card/USB and laptop
decoding. Adding the compute costs above plus queue, delivery and display leaves
a moderate-resolution latest-frame preview around **0.3 seconds** as a rough
estimate. It is not a new measured total: the capture card remains on the Nano.
Individual resolutions do not have independent measured sensor-to-screen totals.
Higher resolution also does not guarantee better screen-photograph detection;
that model-quality issue was investigated separately.

[Raw measurement, frame/model hashes and scope](measurements/2026-11-03-desktop-resolution-sweep/report.json)
and [CSV summary](measurements/2026-11-03-desktop-resolution-sweep/summary.csv).
Reproduce from the project root with GPU access:

```bash
YOLO_AUTOINSTALL=false .venv/bin/python scripts/measure_desktop_live_compute.py \
  --widths 320 480 640 800 960 1280 1600 1920 \
  --output results/new-desktop-resolution-sweep
```
