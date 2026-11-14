# Nano latency optimization, 2026-11-04

Follow-up: [model/tracker and optical-flow experiments](nano-model-tracker-flow.md) compare n/s engines, both trackers, local flow and detector cadence on identical recorded frames.

The deployed runtime keeps YOLO26s, its existing 640x384 TensorRT engine, BoT-SORT, the 0.50 selection threshold, ROI policy, source coordinates and angular geometry. It now permits three OpenCV CPU workers and uses an equivalent partial top-k decoder. `start_gh5_live.sh` selects three workers by default.

The measurement data and final comparison are in [the report](measurements/2026-11-04-nano-optimization/report.json). The source is the original Nano 2GB, L4T 32.7.1, CUDA 10.2 and TensorRT 8.2.1.8. Capture remains UGREEN USB 3.0, 1920x1080 MJPEG with 60 FPS requested. Negotiated capture FPS, decoded frames per second, inference results per second and exposure-to-display latency are different measurements.

## Stable physical-input comparison

The camera viewed a stationary basketball picture on a phone. One loaded engine alternated the original and optimized code paths twice, with 43 seconds per phase and the first 15 seconds excluded. All retained phases had zero selected balls: the picture was visible, but confidence did not reach the selected-observation threshold. This is an inference-pipeline benchmark, not evidence of successful basketball tracking or a new accuracy result. Moving-ball ROI processing and geometry can add work.

The camera used automatic exposure, and the final control image was darker. These are alternating live windows, not identical-frame replays; the measured improvement is specific to these conditions.

| Phase | Results/s | Processing p50 | Decoded-frame-to-result p50 | Decoded-frame-to-result p95 |
| --- | ---: | ---: | ---: | ---: |
| Original, first pass | 7.16 | 131.08 ms | 144.68 ms | 164.24 ms |
| Optimized, first pass | 9.11 | 101.82 ms | 121.20 ms | 135.87 ms |
| Original, repeat | 7.23 | 130.43 ms | 145.80 ms | 165.54 ms |
| Optimized, repeat | 9.27 | 100.05 ms | 117.25 ms | 133.57 ms |

Throughput improved by 27–28%. Decoded-frame-to-result median decreased by about 23–29 ms. Preprocessing fell from about 40 to 22 ms; inference with copies stayed near 71 ms. These timers exclude camera exposure, HDMI/capture-card buffering and browser/display latency. The initial no-signal comparison is retained separately in the report.

![Alternating original and optimized inference pipeline measurements](images/nano-optimization-20261104.png)

## Where the GPU is used

```mermaid
flowchart LR
    A[GH5 HDMI and capture card] --> B[USB MJPEG]
    B --> C[CPU JPEG decode]
    C --> D[One replaceable latest frame]
    D --> E[CPU resize, optional blur, RGB tensor]
    E --> F[CUDA copies and TensorRT GPU inference]
    F --> G[CPU exact top-k and BoT-SORT]
    G --> H[Selection, pixel motion, angular geometry]
    H --> I[CPU preview JPEG]
    I --> J[HTTP, browser, display]
```

`trt_runtime.py` creates a CUDA context, allocates device bindings, transfers the input, calls TensorRT `execute_v2`, and copies the output back. Errors raise exceptions; there is no CPU inference fallback. The active process maps `libcuda`, `libnvinfer` and cuDNN and has GPU device descriptors open.

Repeated 100 ms driver samples gave about 51% mean GPU busy before optimization on the no-signal slate, 0% with processing stopped, 66% in a later optimized no-signal window, and 58% in a restored-camera window. Peaks reached 99.7%. These are sampled device busy fractions, not SM occupancy or per-process percentages. The changing means include different capture scenes and a user-initiated reboot; use them to establish activity, not as a controlled efficiency comparison. Four-core aggregate CPU busy was about 47% in the restored-camera sample. The capture/decode thread used approximately one core.

The restored-camera sample reached 921.6 MHz GPU frequency. MAXN permits the maximum frequency; it does not require every idle sample to report it. EMC utilization was unavailable reliably with the current account. Do not interpret a printed `EMC_FREQ 0%` as no memory traffic.

An isolated synchronous inference breakdown measured medians of 1.62 ms input buffer copy, 2.19 ms host-to-device copy, 66.59 ms `execute_v2`, 1.83 ms device-to-host copy, and 1.03 ms output copy. This is wall time of the calls, not a kernel trace. `nvprof` kernel profiling was refused by the device's profiling permissions; no kernel trace was obtained. TensorRT's builder reports fast FP16 support, no fast INT8 support and zero DLA cores. The existing engine was already built with the FP16 flag enabled; this does not imply FP16 at every boundary or layer.

## Implemented changes and quality checks

- `--opencv-threads 3` replaces the fixed single-worker setting. Resize and Gaussian blur can use spare cores while capture continues. Four workers were slower than three in the initial complete-pipeline test. The setting is adjustable through `TOAD_OPENCV_THREADS` in the launcher.
- The decoder partitions scores, retains the exact top-k including the earliest indices at tied cutoffs, and stably sorts the retained values. It also skips ranking when no ball score reaches the existing detector threshold. The original global top-300 semantics and confidence gates remain intact.
- The old offline comparison viewer on port 8877 was stopped. It retained another CUDA context and roughly 1 GB of swapped process memory. Avoid running it alongside the live service on this 2GB board. A subsequent reboot was explicitly confirmed as manual; it is not evidence of a power-induced reset.

Six saved original camera frames gave bit-identical model tensors and tracker images with one versus three OpenCV workers. Old and new decoders produced identical detection records for those raw GPU outputs. Randomized and tied-score tests compare the new ranking against a full stable sort. Positive-frame decoder medians improved from roughly 6.9 to 4.4 ms. A no-ball early return saves more than the positive-frame path. These checks preserve the measured boundaries; they are not a claim of new detection accuracy or a guarantee over every scene. The project suite passed **350 tests**.

## Alternatives tested

The restored-input exploratory test retained the same engine and tested full-resolution hardware JPEG decode through `nvv4l2decoder`/`nvvidconv`, and uncompressed YUYV. Both delivered close to 60 decoded frames/s, but complete inference throughput was only about 7.79 and 8.09 results/s, respectively. Their inference and preprocessing stages were slower than the MJPEG CPU path. More capture frames create additional conversion and shared-memory traffic; this is a plausible explanation, not a measured memory-controller attribution. Neither alternative was selected for deployment. An initial baseline containing a UGREEN startup slate is excluded from the stable basketball comparison.

The audio interface exists, but UGREEN's capture PCM status is `closed` and the application opens video only. There is no active Nano audio capture/decode workload to remove. This does not measure any camera or capture-card firmware audio/video synchronization delay.

The earlier [690-frame model comparison](measurements/2026-11-03-nano-realtime/report.json) found that the faster YOLO26n ROI variant retained about 58% of the desktop reference's positive frames, versus 90% for YOLO26s ROI. Those are agreement rates against saved predictions, not labeled accuracy. The smaller model therefore remains an experiment rather than the default.

## Further work in priority order

| Candidate | Expected effect and evidence | Gate before adopting |
| --- | --- | --- |
| Stabilize power delivery | Kernel `OC ALARM 0x00000001` messages occurred during load. NVIDIA associates Nano OC alarms commonly with undervoltage. A power label alone does not measure voltage at the board. | Check the 5V/3A USB-C supply and cable under load. A separately powered **USB 3.0** hub is an option for peripherals; verify the card still enumerates at 5000M. Do not bypass protection. |
| Keep preprocessing and ROI pixels on the device | Avoid full-resolution BGR round trips and repeated CPU conversions. Potentially useful while retaining the same trained model. | Prototype an NVMM/VIC/CUDA path, then compare color range, interpolation, crop coordinates, raw scores and detection gaps on identical frames. Hardware decode alone did not win. |
| Remove redundant host copies | The two extra host buffer copies consumed about 2.65 ms combined in the isolated probe. | Preserve output ownership/lifetime and compare raw tensors. Pinned/mapped memory is an experiment on this shared-memory device, not an assumed win. |
| Bound and overlap preview encoding | Encoding cost is around 5–6 ms. A one-slot worker may overlap it with the next GPU iteration. `--port 0` already disables preview for data-only operation. | Measure complete frame age and keep image/telemetry atomic, dropping obsolete preview work. Keep the default live animation available. |
| Tune TensorRT tactics/workspace | Current execution itself is about 67 ms. FP16 was already enabled. | Build a separate engine with ample free memory, preserve hashes, benchmark and validate outputs. A larger workspace is not a total memory cap or a promised speedup. |
| Smaller model or detector resolution | Can reduce the dominant inference stage. Existing smaller-model agreement losses are substantial. | Use basketball-specific labeled validation, including small/blurred/occluded balls, before changing the default. Training a smaller basketball model is a separate task. |
| Headless OS / fewer resident applications | May increase memory headroom and reduce swap-related spikes on a 2GB board. | Measure `vmstat` and tail latency first; disabling the Nano desktop needs an intentional operational change. Do not count a fresh reboot's lower swap as a code optimization. |

At about 71 ms per current synchronous inference including copies, removing audio or hiding a web page cannot by itself make this engine process 30 FPS. Batching can increase throughput while increasing observation age, so it is inappropriate as an unqualified latency improvement.

## Operate and reproduce

For the current screen-image experiment, preserve its existing smoothing setting:

```bash
cd ~/toad_desktop
TOAD_OPENCV_THREADS=3 TOAD_DETECTOR_BLUR_SIGMA=2 bash start_gh5_live.sh
```

Since 2026-11-11 the launcher requests two V4L2 capture buffers (`TOAD_CAPTURE_BUFFERS=2`; `0` keeps the driver's four). The Nano decodes 1080p MJPG at about 28 FPS, so four buffers stay full and add about 65 ms of queue age: the screen-timer measurement gave a 234.6 ms screen-to-arrival median with four buffers and 169.9 ms with two (see `docs/nano-realtime.md`). Reproduce with the camera facing the laptop screen and no live process running:

```bash
.venv/bin/python scripts/measure_timer_latency.py --buffers 2
```

For ordinary scenes, the launcher's existing smoothing default is zero. Do not start a second live process while the first owns the camera. Keep GH5 focal length fixed at the declared 12 mm; the existing angular calibration remains the explicit photo-derived approximation.

Read-only resource sampling is included in the deployment bundle:

```bash
python3 profile_nano_resources.py --seconds 30 --output results/resources-new.jsonl
tegrastats --interval 1000
```

Raw experiment code, source frames, JSONL records and baseline source with its verified original hash are preserved locally under `results/nano-optimization-20261104/` and on the Nano under `~/toad_desktop/results/`. Raw images remain outside Git. The stable basketball test alternates original/optimized/original/optimized settings in one engine process and excludes the first 15 seconds after each source open.

Hardware references: [Nano 2GB power and USB limits](https://developer.nvidia.com/embedded/learn/jetson-nano-2gb-devkit-user-guide), [NVIDIA's Nano OC-alarm explanation](https://forums.developer.nvidia.com/t/jetson-nano-soctherm-oc-alarm/218775/5), [L4T 32 accelerated GStreamer](https://docs.nvidia.com/jetson/archives/l4t-archived/l4t-3275/Tegra%20Linux%20Driver%20Package%20Development%20Guide/accelerated_gstreamer.html).
