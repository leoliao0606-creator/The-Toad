# Standalone real-time processing on the original Nano 2GB

The selected deployment architecture runs capture, detection, BoT-SORT, B1
selection and telemetry on the Nano. The computer is only an optional browser
and SSH client. The input is a USB camera or an HDMI-to-USB capture card.
The full desktop configuration remains available as the fidelity reference.

## Completed board measurements

The recommended configuration is **YOLO26s / 640x384 + target region + the
200-corner, downscale-4 BoT-SORT configuration**, with the 0.50 B1 threshold.

| Candidate | Steady offline FPS | Selected / 690 | Desktop positive frames retained |
| --- | ---: | ---: | ---: |
| YOLO26n / 640, original GMC | 6.67 | 221 | 42.7% |
| YOLO26s / 640, original GMC | 5.44 | 361 | 71.6% |
| YOLO26n / 640, region + lighter GMC | 9.88 | 305 | 58.0% |
| YOLO26s / 640, region + lighter GMC, final preprocessing | **7.65** | **495** | **90.3%** |

These are 690 consecutive source frames, excluding the first 10 for steady
throughput; source decoding and JSONL writing are included, preview JPEG is not.
Reference is the desktop YOLO26s/960 run with 483 selected frames. The final
candidate keeps 436 of those 483 observations, misses 47 and adds 59 observations
on other frames. Common selected-box median IoU is 0.9674. This measures agreement
with desktop predictions, not accuracy against manual labels. More total selected
frames do not establish a more accurate model.

The full-paced simulation includes capture threading, inference, tracking,
approximate 12mm geometry, JPEG and the local preview. It processed **190 results
in 32.60 seconds (5.83 updates/s)**, skipping 500 of the 690 captured source
frames. Of the processed observations, 118 selected B1 and 102 emitted an
available approximate angular rate. Host frame age at processing completion was
165.5 ms median and 219.9 ms at the 95th percentile. The source decoder delivered
about 21.17 frames/s under contention rather than sustaining the file's nominal
29.97 FPS. This is a scheduling test, not a verified 60-FPS HDMI capture test.
A final 16-second browser check measured 5.61 updates/s and passed the same UI
and stale-data checks.

Browser checks passed actual TensorRT inference, B1 >=0.50, explicit 12mm photo
binding, approximate angular rates, skipped-frame counters, and withholding
numeric speed/rate after updates stop. No JavaScript errors were observed. Each
JPEG is decoded before its matching telemetry is displayed; publication occurs
in the same browser update. The client also expires the last result while its
network request is stalled. Its age estimate conservatively includes the
request duration, rather than assuming zero network delay.

![Actual standalone Nano preview during a paced video test](images/nano-live-ui.png)

[Measurement report](measurements/2026-11-03-nano-realtime/report.json) includes
engine/export hashes, environment, commands, comparison details and timing scope.
Raw records and exact benchmark runtime snapshots remain in
`results/nano-realtime-measurements/`; footage and model binaries remain ignored.

The following real-frame comparison shows both gains and losses from region
inference. Green boxes are selected observations; blue boxes show the Nano's
detector region. These are consecutive-run Nano outputs at the indicated source
indices, not live USB camera measurements.

![Desktop and Nano tradeoffs on actual source frames](images/nano-realtime-tradeoff.jpg)

## What the timing means

The matched YOLO26s 960x544 pipeline measured 2.59 offline FPS using verified,
already resized input pixels. Its steady backend median is approximately
261 ms before additional acquisition/rendering work. It cannot be called 30 FPS
live tracking. Smooth Saved run playback reuses stored detections.

The candidate experiments use rectangular 640x384 engines, trained one-to-one
weights, CPU global top-300 decoding, detector confidence 0.10, the same
BoT-SORT parameters and single-ball selection confidence **0.50**. A 16:9 source
becomes 640x360 plus 12 padding rows on each edge. Smaller/far-away balls lose
pixels as resolution drops, so speed and desktop agreement must be measured
together. Selected-frame counts alone are not accuracy: there are no complete
human labels for this clip.

## Bound the queue and measure freshness

```mermaid
flowchart LR
    U[USB camera / HDMI capture card] --> C[Continuous capture thread]
    C --> Q[One replaceable latest frame]
    Q --> T[TensorRT inference on Nano]
    T --> B[BoT-SORT on resized unpadded image]
    B --> S[Restore source pixels; B1 confidence >=0.50]
    S --> M[Shared motion using host capture timestamps]
    M --> A[Matching live calibration; angular rates]
    A --> F[Freshness check; withhold stale observation and angle]
    F --> W[Read-only local browser preview and JSONL]
```

The capture thread continuously replaces one pending frame. Inference takes the
latest available frame after each result; it never drains an accumulating
Python queue. Sequence gaps report skipped frames. Motion uses elapsed time
between consumed captures, including skipped frames, rather than nominal
30 FPS. BoT-SORT association resets after a gap exceeding 500 ms; logical B1
remains the operator's single-ball assumption. Numeric tracker IDs are not
physical identity proof.

Capture timestamps are host monotonic read-completion times. Sensor exposure,
USB transport and driver buffering precede those timestamps and are unmeasured.
The default 500 ms freshness limit applies to this host frame age. Old results
lose usable selected-target, pixel speed and angular fields, including when the
camera stalls or the browser disconnects. This prevents indefinite reuse of an
old angle. It does not increase detection throughput or establish a control
latency guarantee. No actuator is connected by this implementation.

The live path warms TensorRT before opening capture, limits OpenCV and BLAS
threading, omits output video encoding, and serves a small read-only preview.
`--port 0` also omits preview JPEG encoding. Timing records distinguish inference
with device copies, preprocessing, and tracking/motion/geometry.

## Identify the USB capture mode before opening it

On the Nano, connect the device and run:

```bash
ls -l /dev/video* /dev/v4l/by-id/*
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
```

If the utility is missing, install the distribution's `v4l-utils` package.
Use the device node and advertised width/height/FPS/format, which may differ
from the examples below. An HDMI capture card is normally a V4L2 USB device;
HDMI on the Nano itself is a display output, not this capture path.

A basic device-index test needs no assumed format:

```bash
cd ~/toad_desktop
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u realtime.py \
  --engine models/yolo26n_640x384.engine --device 0 \
  --records results/live-usb-001.jsonl
```

Choose a new records filename each run. The runner refuses to overwrite it.
The default preview is loopback **http://127.0.0.1:8878**. To view from the
computer, open a separate tunnel without disturbing the desktop-parity viewer:

```bash
ssh -F ~/.ssh/toad_nano_config -N \
  -L 127.0.0.1:8878:127.0.0.1:8878 toad-nano
```

The read-only page displays the latest processed image, B1 confidence, skipped
frames, host age, processing time, pixel speed and calibrated yaw rate. It marks
paced video simulation explicitly. It has no start/stop or motor endpoint.

For a device confirmed to advertise **MJPEG 1280x720 at 30 FPS**, this explicit
GStreamer example bounds the appsink queue:

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u realtime.py \
  --engine models/yolo26n_640x384.engine \
  --pipeline 'v4l2src device=/dev/video0 ! image/jpeg,width=1280,height=720,framerate=30/1 ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false' \
  --records results/live-mjpeg-001.jsonl
```

The old Nano has GStreamer 1.14.5, so the example uses its `drop` property rather
than newer `leaky-type`. OpenCV 4.1.1 on this board was verified to include both
GStreamer and V4L2 support. The default V4L2 path preserves the driver's buffer setting. The separate
`preview_capture.py` experiment reports that one V4L2 buffer halves receive FPS
on a UGREEN 15389 at 1080p60 MJPG on the laptop. On the Nano 2GB (2026-11-11),
the card delivers 60 FPS but OpenCV's CPU MJPEG decode takes a median 35.6 ms at
1080p, so reads run at about 28 FPS and the driver's default four buffers stay
full. `scripts/measure_timer_latency.py` (laptop screen timer, Nano read path of
`realtime.py`, minimum-RTT clock offset; laptop display latency included) measured
screen-to-arrival medians of 234.6 ms with the default buffers (29.4 FPS),
169.9 ms with 2 (28.9 FPS), 160.9 ms with 1 (20.1 FPS) and 135.3 ms at 1280x720
with 2 (60.1 FPS). `start_gh5_live.sh` therefore requests two buffers
(`TOAD_CAPTURE_BUFFERS`, 0 restores the driver default). 720p is not adopted:
the angular calibration and ROI scale assume 1920x1080.
`--capture-buffers` is an explicit request; the metadata records the value the driver reports. The explicit appsink bounds
its own queue; other capture/decoder buffering still requires physical testing.
NVIDIA's hardware decoding/conversion can be evaluated after the card's exact
format is known; these examples use the compatible software JPEG decoder and
do not claim zero-copy or hardware JPEG acceleration.

Sources: [NVIDIA L4T accelerated GStreamer guide](https://docs.nvidia.com/jetson/l4t/Tegra%20Linux%20Driver%20Package%20Development%20Guide/accelerated_gstreamer.html),
[GStreamer appsink queue behavior](https://gstreamer.freedesktop.org/documentation/application-development/advanced/pipeline-manipulation.html).

## Calibration for the live source

A different USB camera needs its own lens calibration. The GH5 through a capture
card needs calibration validated against that exact HDMI mode, focal/focus state,
crop and stabilization. Existing photo-to-file bindings are not automatically
applied to live capture. Pixel tracking works without calibration; yaw rate
correctly remains unavailable until a matching artifact is explicitly supplied.

Use a validated project calibration artifact with its exact identifiers:

```bash
python3 -u realtime.py --engine models/yolo26n_640x384.engine --device 0 \
  --calibration calibrations/live.json --focal-mm 12 \
  --capture-mode YOUR_VERIFIED_MODE --records results/live-calibrated-001.jsonl
```

The runner rejects a mismatching focal length, capture-mode identifier or image
dimensions. This measured path stays separate from the explicit approximate photo pathway
below. Keep zoom fixed for either fixed-calibration mode.

## Reproduce the candidate evaluation

Export on the computer with ONNX dependencies in an isolated target directory:

```bash
PYTHONPATH=/tmp/toad_jetson_export_deps YOLO_AUTOINSTALL=false \
  .venv/bin/python scripts/prepare_nano_realtime.py
scp -F ~/.ssh/toad_nano_config results/nano_realtime/*.onnx \
  results/nano_realtime/*.export.json toad-nano:toad_desktop/models/
```

Build each engine on the actual Nano, one at a time; the 2GB shared memory is
insufficient for competing builder/inference jobs:

```bash
python3 -u build_engine.py --onnx models/yolo26n_640x384.onnx \
  --engine models/yolo26n_640x384.engine --height 384 --width 640 \
  --imgsz 640 --workspace-mib 128
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u benchmark_realtime.py \
  --engine models/yolo26n_640x384.engine \
  --video videos/P1014364.desktop_ffv1.avi --output results/n640-evaluation
```

The benchmark processes every frame and reports steady throughput after the
first 10 frames as well as full wall time. It is a model/pipeline ceiling on this
input, not live-camera latency. `realtime.py --simulate-video PATH` instead
plays a file at its nominal source rate through the one-frame capture slot and
reports actual skipped frames and stale results. The two experiments answer
different questions. The real USB camera remains necessary for end-to-end
latency, lighting, motion-blur and target-size verification.

## Optional target region and less expensive background motion

`--roi` enables a bounded detector crop around the last observed B1 center,
expanded using its source-pixel velocity and box size. It scans the whole frame
at least every 750 ms and falls back to whole-frame acquisition after a 500 ms
observation gap. All detections are restored into the full resized tracker image
before BoT-SORT; camera motion compensation sees the full image, not a moving
crop. Motion and calibration always use source coordinates. This policy can
recover small balls at 640 input width, but can also lose a fast ball outside the
region. Cropping changes model context and confidence; the 0.50 gate is preserved.

The separate `botsort_realtime.json` keeps BoT-SORT's association/Kalman/score
settings and sparse optical-flow compensation, but caps background corners at
200 instead of 1000 and uses downscale 4 instead of 2. These are optional Nano
resource settings read only by the standalone Processor. Desktop settings and
the fidelity viewer remain unchanged. Reduced background information can make
camera-motion compensation less reliable; compare the measured outputs before
choosing this setting. To select it, add:

```bash
--roi --tracker-config botsort_realtime.json
```

A benchmark processing every source frame gives a useful quality reference.
At a lower live inference rate, the crop policy sees larger time gaps and more
motion between observations, so the paced-video test is also required. Offline
coverage must not be presented as coverage achieved on skipped live frames.

## Coordinate with capture validation

The independent `scripts/preview_capture.py` and
`scripts/measure_capture_latency.py` validate the GH5 II / HDMI-to-USB input.
Keep those capture tests separate from model benchmarking. Their confirmed
V4L2 mode can be passed unchanged to the Nano runner, for example:

```bash
--device /dev/video4 --fourcc MJPG --size 1920x1080 --fps 60
```

This is parameter syntax, not a claim that `/dev/video4` or this mode exists on
the Nano. The runner sets FOURCC before size/FPS, preserves driver buffers by
default, and records negotiated properties. The one-frame application slot is
independent of the driver's buffer pool. Match the confirmed camera/card mode
and focal state before preparing a live calibration binding.

## Confirmed GH5 handoff: fixed 12mm, 1080p60 MJPG

The user confirmed the original GH5 remains fixed at 12mm. The capture handoff
in the parent directory, `the_toad_capture_handoff_2026-11-03.md`, identifies a
UGREEN 15389 / MacroSilicon 2b89:5389 USB 3.0 card. On the **laptop**, MJPG
1920x1080 at 60 FPS receives approximately 60 FPS. `/dev/video4` is that laptop's
image node; `/dev/video5` is metadata. Neither node number is a Nano assignment.
The camera is in video mode with a full 16:9 image and HDMI information overlays
disabled. Exposure is automatic; stabilization/focus/crop equivalence to photos
is unvalidated. Photo mode's pillarboxed 4:3 image must not be substituted.

The handoff's MJPG flashing-screen experiment measured a 250.2 ms median over
20 transitions. This includes display/compositor latency as well as the camera,
HDMI, card, USB and decoding on the laptop. It is not a measured Nano latency;
its upstream camera/card contribution must not be ignored when tuning feedback.
The latest-frame slot only prevents additional application queue growth.

After moving the card to the Nano and confirming its image node, the prepared
entry point uses those capture settings and the explicit 12mm approximation:

```bash
cd ~/toad_desktop
bash start_gh5_live.sh /dev/videoX
```

Replace `/dev/videoX` with the confirmed Nano image node. Do not open it while
the independent capture test still owns it. The startup script requests MJPG
before 1920x1080/60 and preserves driver buffers. The runner checks actual image
dimensions against the requested size and records negotiated properties.

The script explicitly selects `photo_12mm.json`, declares fixed 12mm and applies
the **assumed center crop + resize** to the actual received dimensions. The
result remains `photo_estimate`, with source fit provenance, 24mm measured board
squares, assumed crop, effective K/distortion, declared capture mode and a hash.
It does not assert validated HDMI intrinsics. The preview labels available rates
as approximate. `--photo-profile` is mutually exclusive with measured
`--calibration`; it also requires explicit `--focal-mm`, `--photo-mapping` and
`--capture-mode`. A profile/focal mismatch or a later dimension change is rejected.
No photo assumption is selected automatically by the generic runner.

## Automatic UGREEN selection

`python3 capture_devices.py` lists sysfs camera nodes without opening them.
`python3 capture_devices.py --select-ugreen` selects exactly one node whose USB
ancestor is VID:PID `2b89:5389` and whose V4L2 index is 0. Metadata nodes and other
cameras are excluded; zero or multiple matches produce an actionable error.
Node discovery does not verify format support or signal quality.

`bash start_gh5_live.sh` now defaults to this automatic selection. You can still
supply a verified path explicitly. Missing devices are rejected before TensorRT
loading, and the script does not take over a camera owned by another process.
On the last check the Nano had no `/dev/video*` nodes and no UGREEN USB device,
so physical Nano capture/inference verification is pending connection of the card.
The independent laptop capture scripts remain unchanged.

## Physical GH5 input verified after USB 3.0 reconnection

At 17:48 EST the actual UGREEN card was connected directly on the Nano's USB
3.0 branch, negotiated at **5000 Mb/s**, and identified as `/dev/video0`.
During a 22-second signal check, snapshots at 5 and 10 seconds showed the UGREEN
standby screen, while those at 15 and 20 seconds showed the actual GH5 desk
scene. This is an observation from this handoff, not a fixed handshake timeout.

The live runner is now processing the actual GH5 input. MJPG 1920x1080/60 is
reported by the driver; under full inference load, the sampled capture thread
received approximately **28.20 frames/s** and inference published approximately
**8.10 results/s** over a 300-result window. Processing median was 116.48 ms;
host age at result completion was 134.90 ms median / 151.37 ms p95. The camera,
HDMI, USB and driver latency before read completion remains unmeasured here.
The scene contained desk objects and no basketball; this throughput does not
establish tracking quality or the rate when a target region and angular output
are active.

The actual browser check passed LIVE CAPTURE mode, advancing frame sequence,
1920x1080 source geometry, explicit fixed-12mm approximate photo binding and the
0.50 B1 gate, with no JavaScript errors. No basketball observation was present
during the check, and angular output correctly remained unavailable with
`no_selected_observation`. The Nano inference process remains running; open
**http://127.0.0.1:8878** through the prepared tunnel to view it. Run
`pgrep -af realtime.py` before starting anything else, to avoid opening the
camera twice. The sample process can be stopped by sending SIGINT to its
confirmed PID; it is not installed as a boot service.

[Physical run measurement and browser evidence](measurements/2026-11-03-nano-realtime/physical-gh5-live.json)
records the exact mode, engine/runtime hashes and timing scope. Raw source
screenshots remain in ignored `results/nano-live-usb/`.

Current physical latency/frame-rate and screen-ball investigation: [measured stages and limits](live-latency-and-detection.md). The preview now uses sequence-based long polling.

For basketball photographs on screens, see [the optional input-filter experiment and live limits](screen-ball-input.md). Normal startup keeps detector smoothing disabled.

## Performance headroom audit

At 20:49 EST the board reported MAXN mode 0, CPU0 at 1479 MHz with a 1479 MHz
allowed maximum, and GPU at 921.6 MHz with a 921.6 MHz allowed/available maximum.
These match the [NVIDIA Nano MAXN clock caps](https://docs.nvidia.com/jetson/archives/l4t-archived/l4t-3275/Tegra%20Linux%20Driver%20Package%20Development%20Guide/power_management_nano.html).
CPU/GPU temperatures were about 37.5/34–34.5 C. The clock/temperature sample did
not show thermal slowdown, but is not a complete throttling audit. EMC clock
queries were denied, so no verified memory-frequency claim is made.

RAM use was 1792/1972 MB, with about 2384 MB swap occupied. Three subsequent
`vmstat` samples had zero swap-in/out. Occupied swap therefore does not prove
continuous runtime swap thrashing. One CPU core was near 100% while others had
headroom. GR3D samples varied (including zero and 83–99%), so the whole GPU is
not claimed to be continuously saturated. The live log reported 7.79 cumulative
results/s and a rolling processing median around 121 ms.

The implementation has already used TensorRT/FP16-enabled tactics, reduced
GMC work, a smaller model input, latest-frame capture, fixed redundant resizing
and new-frame preview delivery. Remaining work includes verifying more efficient
capture decoding/conversion, input preparation and memory transfers, and
potential CPU/GPU overlap. These are engineering opportunities, not measured
speedups. The power mode is already high; simply selecting MAXN again does not
establish an additional large gain.

For this engine's measured approximately 71 ms inference-with-copies service
time, ideal removal of every other operation would yield about 14 results/s.
That arithmetic describes the current engine/timing assumption, not a universal
hardware limit. Reaching 30 FPS would require materially reducing inference
itself or changing the workload, in addition to pipeline work.

[Read-only audit](measurements/2026-11-03-nano-headroom/report.json) records the
values and caveats. No power/clock/service settings were changed.
