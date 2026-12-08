# Basketball photograph on a display: live input investigation

A newly captured original 1920x1080 GH5 frame contains the basketball photograph
on the laptop display. The actual Nano YOLO26s/640 raw sports-ball maximum is
**0.0214507**; native desktop YOLO26s/640 on the identical original pixels gives
**0.0214365**. The candidate gate is 0.10, so this observation disappears before
BoT-SORT. It cannot be rescued by target association or angular calibration.
At 960 the desktop score is still only 0.0391. Export, class index and threshold
propagation are consistent on this source frame.

The photograph contains a visible fine display/camera interference pattern.
The following controlled changes keep weights, class and confidence gates fixed:

| Same original source frame | Desktop score |
| --- | ---: |
| Original 640-wide model image | 0.0214 |
| Model-image Gaussian smoothing, sigma 1.0 px | 0.4476 |
| Sigma 1.5 px | 0.6031 |
| Sigma 2.0 px | 0.6163 |
| Sigma 3.0 px | 0.4655 |

Changing gamma did not solve this sample. Neither moving to a central crop nor
raising resolution solved it. YOLO26n/640 scored 0.7749 on this one frame, but
only 4 of seven subsequent same-frame controls exceeded 0.50; changing to the
smaller model is not established as a reliable general solution.

Seven original-frame controls compare original and smoothed model inputs:

| Source sequence | Original | Sigma 1.5 | Sigma 2.0 |
| --- | ---: | ---: | ---: |
| 10830 | 0.021 | 0.603 | 0.616 |
| 13034 | 0.413 | 0.670 | 0.652 |
| 13897 | 0.167 | 0.568 | 0.593 |
| 13933 | 0.239 | 0.545 | 0.516 |
| 13973 | 0.105 | 0.611 | 0.616 |
| 14013 | 0.188 | 0.442 | 0.480 |
| 14052 | 0.229 | 0.384 | 0.445 |

These are native-model confidence controls on captured source pixels, not
labeled accuracy or a guarantee for real basketball scenes. They support
sensitivity to fine spatial texture/context in this screen image. They do not
prove a universal moire detector or calibrate the model's confidence.

![Same source image, original and smoothed model inputs](images/nano-screen-smoothing-control.png)

## Optional detector-only smoothing

`realtime.py --detector-blur-sigma 2` enables Gaussian smoothing after resizing
and before RGB tensor preparation. Padding remains unchanged. The image passed
to optical flow/BoT-SORT is unmodified, source coordinates and K are unchanged,
and the preview stays unblurred. Both detector confidence 0.10 and B1 selection
confidence 0.50 remain unchanged. The page labels the active smoothing value.

The option defaults to **0**, preserving normal real-scene processing. It can
remove useful small-object detail, so the screen experiment must not silently
become a universal preprocessing requirement. Start the GH5 screen test with:

```bash
cd ~/toad_desktop
TOAD_DETECTOR_BLUR_SIGMA=2 bash start_gh5_live.sh
```

Normal default processing is still `bash start_gh5_live.sh`, with smoothing off.
Use a new run only after stopping the current camera owner.

## Full-frame crop fast path

A separate performance defect appeared when the expanded target crop covered
the full source image. It was still marked `target_region`, causing two full
resizes: one for full-image tracking and another identical detector resize.
The region policy now returns `full_frame` when the crop equals the full image.
This preserves image geometry and detector pixels while avoiding redundant
work. A regression test covers the large-target case. It does not explain the
0.021 detector score; it explains part of the extra preprocessing time after a
large target is acquired.

## Live verification and limits

The first sigma-1.5 live browser sample selected B1 in 96 of 100 polls and
showed actual approximate angular output. That short sample overestimated
longer-run stability: a later 180-frame JSONL window selected 98 frames and
processed approximately 6.79 results/s. Repeated polls are not independent
source observations. These limitations are retained rather than interpreting
one screenshot as proof of continuous tracking.

The final sigma-2.0 configuration and full-frame fast path are measured in the
accompanying report. Do not infer world angular velocity or ball spin from the
camera-relative approximate bearing rate. Missing observations still withhold
usable numeric angular output. No motor commands are produced.

## Final measured configuration

The final live test uses **sigma 2.0 px**, the full-frame fast path, unchanged
weights and unchanged 0.10/0.50 gates. A window beginning after the first confirmed
original screen-ball frame, before smoothing, selected 45 of 1467 observations
(3.1%). After the direct-screen flash test ended, a filtered 180-frame stable
window selected **106 frames (58.9%)**, with 84 available approximate angular
rates. It processed **7.34 results/s** and received approximately **31.70 decoded
source frames/s**. These are different live windows, not paired-frame accuracy.
The paired controls above support the filtering effect independently.

Processing median is **128.62 ms** (p95 132.95 ms), with **40.62 ms** input
preparation, **71.01 ms** inference/copies and **16.80 ms** postprocess/tracking/
geometry. Read completion to processing completion is **144.31 ms** median;
preview encoding/publication adds about **6.43 ms**. Smoothing and active motion
work cost additional time versus the previous no-ball/no-smoothing baseline.

![Actual final live observation with smoothing explicitly labeled](images/nano-screen-live.png)

The final browser observation showed actual B1, a selected score above 0.50,
pixel velocity and approximate angular rate without JavaScript errors. The
first short sigma-2.0 browser sample selected only 32/100 polls, while the later
JSONL window selected 106/180 actual frames. This variability is retained in the
report. The feature **improves detection but does not establish stable continuous
tracking**. A real-ball dataset, camera settings and broader validation remain
necessary before treating it as a reliable tracking system.

The active process remains in screen-test mode. To reproduce after stopping it:

```bash
TOAD_DETECTOR_BLUR_SIGMA=2 bash ~/toad_desktop/start_gh5_live.sh
```

[Full same-frame controls and physical-run evidence](measurements/2026-11-03-screen-ball/report.json)
include alternative model/head experiments, live-window boundaries and hashes.
The full suite passed **346 tests**, with 13 runtime tests, `pip check` and bundle
hash validation also passing.

## Direct-screen latency follow-up

With the GH5 held on the laptop display, 20 slow black/white transitions were
measured while the final Nano inference kept running. Saved baseline images
were visually checked to confirm the actual screen occupied the measured area,
replacing the earlier reflected-light-only reference.

| Screen submission to… | Median | p95 |
| --- | ---: | ---: |
| Source read of the first consumed changed frame | 421.72 ms | 481.98 ms |
| First processing completion showing the change | 567.31 ms | 623.71 ms |
| First preview-ready result showing the change | 573.18 ms | 629.58 ms |
| Local client receipt of that result | 580.40 ms | 645.47 ms |
| Local JPEG decode completed | 581.21 ms | 646.28 ms |

All 20 transitions were observed. Minimum clock-exchange RTTs were 6.20/6.15 ms,
with a half-RTT bound of approximately **3.10 ms**. This measures the actual
processed-preview chain, including the stimulus display/compositor and camera,
HDMI, USB/driver, decoding and model pipeline. It does **not** remove stimulus
panel delay, measure the earliest changed raw camera frame, or measure final
browser/LCD scanout. In particular, 421.72 ms must not be called isolated camera
latency: the first consumed frame can skip earlier captured frames.

Reproduce from the computer while the live runner owns the camera:

```bash
.venv/bin/python scripts/measure_nano_preview_latency.py \
  --output results/new-direct-screen-test
```

This command briefly displays slow black/white transitions on the laptop screen
and restores the original basketball display when the window closes. It reads
the existing preview and does not create another camera owner or GPU context.
