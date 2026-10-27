# Selected-target image motion: 2026-10-27

These are development checks on the Linux/NVIDIA laptop, not a tracking-accuracy benchmark. No physical speed, hidden-ball ground truth or camera-to-result latency was measured.

## Real recording replay

Processed the first 270 frames of GH5 II `good_clip.mp4` with YOLO26s + BoT-SORT sports-ball settings, CUDA device 0, 960-wide preprocessing and 10 timing-warmup frames. Target track 49 was chosen to exercise an existing trajectory; this does not establish persistent identity or automatic reacquisition.

| Motion status | Frames |
| --- | --- |
| Unavailable / waiting for this track | 195 |
| Warming up | 2 |
| Observed | 48 |
| Predicted | 14 |
| Expired | 11 |

The motion stage averaged **0.131 ms**, with **0.319 ms p95**, over the 260 post-warmup frames. This includes unavailable frames and is not a measurement of the complete pipeline or physical velocity accuracy. Full-precision timing, source/model/config/module hashes, resolved noise settings and environment are retained in [replay](replay/summary.json).

The archived timing CSV uses LF line endings; its numeric values are unchanged from the original local log.

```bash
python -m toad_vision.benchmark --video ../test_footage_1/good_clip.mp4 --config configs/yolo26s_ball_botsort.json --device 0 --target-id 49 --output results/my_ball_motion --max-frames 270 --warmup 10 --overlay
```

## Controlled missing observations

Replayed the earlier ball-detection log, withholding track 49's observations on source frames 210-229. All 20 frames had logged detector references before withholding. This simulates missing detector output; the ball can still be visible in the previews.

The estimator produced **14 predictions**, then **6 expired frames** after the 500 ms horizon. For the 14 valid predictions, mean distance from the withheld detector center was **121.01 source pixels**; maximum was **209.59 pixels** in the 3840 x 2160 recording. These are detector-reference errors, not independently measured ball-position errors. They demonstrate that forecasts can drift considerably; they do not establish reliable occlusion handling.

See [controlled-gap provenance and full-precision results](controlled_gap/validation.json). The [operation guide](../../motion-and-occlusion.md) gives the repeatable command and explains units, warmup, reset behavior, camera-motion effects and limitations.

## Browser validation

The real viewer was checked in headless Chrome with the recorded run and fresh CUDA processing. Checks cover old logs without motion, observed velocity, explicit prediction/Lost/no-yaw, expiry clearing, playback-speed independence and manual reset. Responsive layouts were checked at 320, 800 and 1600 pixels. This is Linux browser validation; no actual Windows/Mac or MPS execution is claimed.

Frame logs, annotated video, paired previews and browser screenshots remain local in the ignored `results/motion_2026-10-27/` directory. The controlled-gap previews are examples of deliberately withheld detections, not photographs of fully hidden balls. Predictions remain separate from actual detections and cannot become controller targets.
