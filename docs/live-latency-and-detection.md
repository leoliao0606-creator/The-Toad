# Live GH5 latency, frame rate and intermittent screen-ball detection

Follow-up: [original-frame diagnosis, optional smoothing and direct-screen latency](screen-ball-input.md) now resolves the detector-score boundary and improves live selection. The baseline measurements below remain historical evidence.

The physical test uses GH5 II at the user-declared fixed 12mm setting, UGREEN
15389 on Nano USB 3.0 (5000 Mb/s), MJPG 1920x1080 requested at 60 FPS,
YOLO26s TensorRT 640x384, optional target region and the lighter BoT-SORT GMC.
B1 selection remains **0.50** and the detector gate remains **0.10**.
The photo-to-HDMI calibration remains an explicit unvalidated approximation.

## Results and boundaries

A 180-result steady window measured **29.00 received source frames/s** and
**7.96 processed results/s** under full live load. The driver advertising 60 FPS
is not proof that Python receives 60 FPS. Most of the read-call CPU cost was in
MJPEG retrieval/decoding/conversion, rather than the driver dequeue call.

| Stage | Median | 95th percentile | What it measures |
| --- | ---: | ---: | --- |
| Driver `grab()` | 0.030 ms | 0.037 ms | Dequeue/wait call; USB wire latency is not isolated |
| `retrieve()` | 33.17 ms | 38.66 ms | MJPEG decoding, conversion/copy in this OpenCV backend |
| Latest-frame queue wait | 18.10 ms | 34.41 ms | Read completion to starting this consumed frame |
| Resize / tensor preparation | 27.56 ms | 29.80 ms | Full-image tracking preparation and detector tensor |
| TensorRT + device copies | 71.37 ms | 73.11 ms | Synchronous engine and host/device transfers |
| Detector postprocess | 7.17 ms | 8.30 ms | Global top-300 and class filtering |
| BoT-SORT | 9.68 ms | 11.64 ms | Association/Kalman and reduced optical-flow compensation |
| Motion / geometry | 0.39 ms | 0.47 ms | This window has no selected ball, so geometry is mostly a gate |
| Preview encoding/publication | 6.04 ms | 6.59 ms | JPEG/base64 and latest-packet publication |
| HTTP/JSON excluding server wait | 11.65 ms | 15.17 ms | Browser instrumented request via the existing SSH tunnel |
| Response parsed to rAF | 1.80 ms | 12.74 ms | Image decode/draw and callback scheduling, not LCD scanout |

Capture and inference run on separate threads. These independently measured
medians are **not additive**. Processing itself has a 116.69 ms median; host
read completion to processing completion is 135.89 ms median / 152.80 ms p95.
The capture timestamp precedes the optional probe work, so queue age includes
that work. The final probe decimates to 80x45 before grayscale conversion, about
0.061 ms/frame in a separate Nano microbenchmark. An initial `INTER_AREA` probe
cost about 17.61 ms/frame, slowed capture, and was replaced before this window.

![Independently measured stages and display frame rates](images/nano-live-latency-stages.png)

The initial browser fetched a packet then waited a fixed 200 ms. It displayed
only **4.67 distinct frames/s**, although the Nano processed about 8 results/s.
Sequence-based long polling now waits for a new frame and returns immediately
when it is published. The final browser test displayed **8.00 distinct frames/s**.
Read completion to browser animation-frame callback improved from **241.80 ms**
median / 303.31 ms p95 to **155.01 ms** median / 172.30 ms p95.

Refresh the live page at **http://127.0.0.1:8878** to load the new browser code.
The age calculation subtracts the server's long-poll wait from the conservative
request-duration allowance. Image pixels and telemetry still update together.
The freshness watchdog continues running while requests wait or stall.

These are instrumented **headless Chrome** results on the computer through the
same SSH tunnel, not direct measurements of the user's browser, compositor or
physical panel. Host/Nano clock alignment uses minimum-RTT HTTP exchanges;
clock asymmetry and browser evaluation timing leave a few milliseconds of
uncertainty. The browser callback occurs before physical screen scanout.

## Upstream optical reference

Two 20-transition optical experiments changed the laptop screen slowly between
black and white while the live Nano process kept running. The camera was aimed
at desk objects, so it saw **reflected screen illumination**, not the screen
directly. The final low-overhead experiment measured:

| Reflected-light response reference | Median | p95 |
| --- | ---: | ---: |
| Screen submit to Nano read completion | 363.82 ms | 392.79 ms |
| Screen submit to first processing completion showing the change | 535.71 ms | 597.19 ms |
| Screen submit to first preview-ready result showing the change | 541.42 ms | 602.70 ms |

All 20 changes were observed. The cross-device clock exchange had a 9.51 ms
minimum RTT before and 6.80 ms after; the midpoint method's maximum half-RTT
bound is approximately 4.75 ms, with 0.10 ms estimated offset drift.

These are **references**, not a precise direct-screen glass-to-display result.
They include laptop display/compositor, reflected illumination and automatic
exposure response, camera/HDMI, USB/driver buffering and MJPEG decode. Those
upstream components cannot be split by software timers alone. Panel scanout at
the receiving browser is also not measured. Do not add these optical medians
to independent stage medians and call the result measured end-to-end latency.

A repeat with the camera held on the flashing screen is still needed for the
intended direct-screen test. The earlier laptop-only 250.2 ms experiment used a
different capture/processing environment and is not the current Nano latency.

## Why the ball screenshot matters

The user's screenshot is a live capture of a basketball photograph on a laptop
screen. A saved 640x360 preview from that scene was replayed through the actual
Nano engine with the same preprocessing. Its highest sports-ball score was
**0.658417**; native YOLO26s at 640 gave **0.658966**, with matching localization.
The model export/backend is therefore capable of detecting this saved sample.
The same saved image at 960 scored only 0.177750: merely raising resolution does
not guarantee a higher score for this display-photograph scene.

![Actual Nano static replay, not a substituted live result](images/nano-static-detection-replay.png)

Original live records around capture sequence 7742 (range 7242–8242) contain
**281 processed observations, only 6 selected**. This confirms severe intermittent
selection, not a continuously locked ball. The original records did not save
raw detector scores or the corresponding full-resolution images, so they cannot
prove whether a particular missed frame fell below the model gate, below the
selection gate or was discarded by tracker association.

New telemetry records `raw_max_ball_score`, `before_tracker`, `after_tracker`,
model observations and the actual crop. The page now distinguishes **Raw ball
score** from **Selected confidence**. A raw score is diagnostic, not a selected
observation or proof that a ball is present. Neither confidence threshold was
lowered to make this test pass.

During the subsequent instrumented capture, the camera had moved back to desk
objects. Five original 1080p PNG controls showed no screen basketball and gave
consistent Nano/native scores around 0.048–0.076. These controls verify backend
agreement but cannot reproduce the missing basketball observation. Exact live
miss cause and a reliable detection fix remain pending a steady view of the
screen ball (or a real basketball) while original-frame diagnostics are saved.
No claim of fixed live detection is made from static replay alone.

## Reproduce

The current profiled Nano process uses the existing live command plus:

```bash
--profile-capture --diagnostics-dir results/live-diagnostic-grab
```

It saves five original PNG/JSON pairs during initial processing. To request one
additional original frame without restarting, create the request marker on Nano:

```bash
touch ~/toad_desktop/results/live-diagnostic-grab/request
```

The original frame and exact detector/tracker/selector telemetry are written as
`capture-SEQUENCE.png` and `.json`, then the marker is removed. `--probe-image`
performs a one-time static raw-model probe before opening capture and writes a
`.probe.json`; it does not change live tracker state.

On the computer:

```bash
.venv/bin/python scripts/profile_nano_browser.py \
  --output results/browser-new-measurement
.venv/bin/python scripts/measure_nano_optical_latency.py \
  --output results/optical-new-measurement
```

The optical command briefly replaces the laptop screen with slow black/white
transitions. Keep the GH5 aimed at that screen for a direct-screen measurement.
The optional read-only probe is loopback-only with host checks; it keeps bounded
capture/result rings. Normal capture does not enable it automatically.

[Complete measurement report](measurements/2026-11-03-live-latency/report.json)
preserves stage windows, before/after browser timing, optical limits, model
scores and source/runtime hashes. Raw frames/probe grids remain ignored in
`results/nano-live-diagnostics/`. Full tests: **344 passed**; `pip check` and
bundle hash validation passed. No motor outputs were introduced.

## Desktop GPU comparison on the same captured GH5 pixels

A later prewarmed native desktop GPU run used the six original 1920x1080 GH5
PNGs captured during the screen test. It cycled the preloaded frames, measured
200 iterations per resolution after 20 warmup frames, synchronized CUDA in the
project backend, and included actual desktop two-panel JPEG encoding.

Hardware: NVIDIA RTX PRO 2000 Blackwell Generation Laptop GPU; Python 3.13.5,
PyTorch 2.9.1+cu128, OpenCV 4.14.0. Native YOLO26s and full desktop BoT-SORT
settings are used, with confidence 0.10 and B1 threshold 0.50. Optional screen
smoothing was not applied in this baseline, and no camera or web server was
opened by the measurement.

| Desktop input width | Model + BoT-SORT median / p95 | Resize through two-panel JPEG median / p95 |
| --- | ---: | ---: |
| 640 | 6.26 / 7.24 ms | 10.47 / 11.77 ms |
| 960 | 9.76 / 10.82 ms | 12.47 / 13.69 ms |

Compute-only mean throughput was 93.95 / 79.36 FPS respectively. This excludes
acquisition/decode and HTTP/browser, so it is not physical camera throughput.
The cached, repeated frames also do not validate moving-ball tracking quality;
no-ball geometry can be much cheaper than an active angular estimate.

Combined with the earlier **250.2 ms** laptop capture optical median, a
prewarmed latest-frame implementation with new-frame UI delivery would be
expected around **0.3 seconds**, roughly **270–350 ms** as an engineering range,
not a confidence interval or a new measured total. The capture reference includes
the stimulus display/compositor. Actual settings, buffering and viewer scheduling
can change the result. The card remains on the Nano; full local-camera
end-to-end latency has not been remeasured in this comparison.

Switching hardware speeds up execution. The same weights can still assign a
low score to the photographed display ball; the input-filter/detection findings
remain applicable. Current measurements do not claim local inference alone
solves the detection-quality problem.

[Desktop compute and estimate report](measurements/2026-11-03-desktop-live-compute/report.json)
contains model/frame/config hashes and scope. Reproduce with
`scripts/measure_desktop_live_compute.py --output results/new-desktop-compute`.
