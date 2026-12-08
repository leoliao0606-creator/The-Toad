# Image velocity and short ball-detection gaps

## Use the viewer

Choose **Run model**, a sports-ball model and an available device, then **Load**. Pause and click the ball on the right if it has not been selected. Play or step forward through at least three observed frames.

The two sports-ball configurations use [single-ball selection](single-ball-tracking.md): the highest-confidence ball observation at or above **0.50** belongs to **B1**, even when its backend T ID changes or is absent. The inspector shows `B1 · T43` and `Single ball ≥0.50`. A confidence-qualified observation resumes the same logical ball automatically; this is a scene assumption, not measured reidentification.

The inspector shows estimated image speed, horizontal/vertical velocity and direction. Positive horizontal velocity points right; positive vertical velocity points down. The arrow follows this direction. Its drawn length is capped for readability, so use the numeric values to compare speed. The playback speed menu (**1×**) controls replay and does not change motion estimates. Hover the motion status to see why an estimate is unavailable.

| Motion status | What it means |
| --- | --- |
| Unavailable | No usable selected-target history, or an older saved log without motion data |
| Warming up | Fewer than three actual observations; velocity is withheld |
| Observed | The selected target is detected; velocity is estimated from its recent positions |
| Predicted / not detected | The selected ball is missing; a short motion forecast is displayed |
| Expired | Prediction stopped because the time limit was reached or the center left the frame |

The blue cross and dashed ellipse appear only in the annotated view. The ellipse represents twice the model's position standard deviation: it is **not a measured error bound or calibrated probability**. Gap age counts source-video milliseconds since the last observation. A prediction leaves the main target state **Lost**, `target_found` false, `selected` empty and yaw unavailable. It is never supplied as a controller target.

Person and face targets also get image velocity, but gap prediction is currently limited to sports balls. In single-ball mode, a changing T ID does not reset motion: continuity follows B1 while the actual latest T ID remains in telemetry. A gap exceeding 500 ms or a large position innovation still restarts velocity warmup without changing the logical ball. Loading, clicking/resetting the target or seeking nonsequentially restarts history. Older saved results remain unchanged; use fresh inference or run a new benchmark for the new policy.

## How it works

Velocity describes movement across the original source image:

```text
vx = change in horizontal pixels / elapsed source-video seconds
vy = change in vertical pixels / elapsed source-video seconds
speed = sqrt(vx^2 + vy^2)
```

The implementation uses a four-state constant-velocity Kalman model: horizontal position, vertical position, horizontal velocity and vertical velocity. Actual selected-target centers update it. During a missing observation, it extrapolates from the latest observed state for at most **500 ms**. It does not feed its own forecasts back as observations. See the [OpenCV Kalman reference](https://docs.opencv.org/4.x/dd/d6a/classcv_1_1KalmanFilter.html) for prediction/correction terminology.

The first two distinct observations initialize velocity; a third is required before publishing it. Noise settings scale with source-image size. A large position jump restarts estimation. These are initial, uncalibrated engineering assumptions, recorded with each benchmark; they have not been fitted to basketball ground truth.

`motion.py` estimates motion; `selection.py` decides which actual target is selected; `motion_overlay.py` draws the advisory result. Both interactive processing and benchmark logging use the same estimator. New logs include motion fields and a separate `motion_ms` timing stage, with settings and module hashes in the run manifest.

## What this cannot establish

Camera-relative angular velocity is now computed from the signed velocity vector, its matching filtered position and the local derivative of the undistortion mapping when accepted calibration is supplied. The viewer displays deg/s and rad/s; new benchmark rows store both under `angular_motion`. Scalar speed alone is insufficient. [Operation and implementation](angular-velocity.md) explains the calculation and availability states; the [original plan](plans/2026-11-02-angular-velocity.md) retains the longer derivation. Matching video calibration remains missing for the existing real clips, so their rates remain unavailable. This conversion does not establish world-relative angular velocity or real-camera accuracy.

- A fully hidden ball supplies no new visual observation. A forecast can drift, especially after a bounce, a hand contact or an abrupt direction change. A missing track may also mean a missed detection or a changed ID, rather than physical occlusion.
- Image velocity includes camera movement, zoom and perspective effects. It is not a camera-motion-compensated ball velocity.
- Pixels/second cannot be converted directly into metres/second. Camera intrinsics alone do not supply scene scale or depth. A court-plane mapping only applies to points on that plane; an airborne ball needs additional depth/3D information or validated assumptions. No physical-speed estimate is produced here.
- Detector errors and identity switches can corrupt velocity. A constant-velocity model is an initial baseline; ballistic or multi-motion models remain future experiments, not implemented results.

## Inspect the evidence

The [motion evaluation report](measurements/2026-10-27-motion/README.md) records a real CUDA replay and a controlled observation-gap experiment. Its detector-reference error is not hidden-ball accuracy. Actual occluded-ball position accuracy needs independent annotations or a reference capture.

To repeat a saved ball-detection run with an artificial gap:

```bash
python scripts/evaluate_motion_gap.py --run results/targets_2026-10-25/good_clip__yolo26s_ball_botsort --track-id 49 --gap-start 210 --gap-frames 20 --output results/my_motion_gap
```

This example needs the original local run and GH5 II recording. On another dataset, supply your run, an appropriate trajectory and a range with logged ball observations; use `--video` if the recording moved. The tool verifies the recording hash. It saves model settings, a frame trace, detector-reference errors and paired preview images. The ball may still be visible in these controlled-gap previews because only its logged observations were withheld.
