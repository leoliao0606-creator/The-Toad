# Camera-relative angular velocity

_Implemented 2026-11-02 · fixed capture state · advisory telemetry_

**2026-11-03 update:** the existing 12/60 mm fits now have an explicit [approximate integration path](photo-calibration-estimates.md). All 19 compatible inventory recordings select their own source-hash-bound focal geometry, including explicitly unvalidated interpolation for interior settings such as 27 mm. Crop and constant focal state remain assumptions; outputs stay Approximate. The strict video-calibration path described below keeps its original checks.

The viewer now displays the selected target's **horizontal bearing rate relative to the camera**. A signed reading appears at the bottom of the right-hand animation and in the **Angular velocity** panel. Positive means image right; negative means left. The panel shows degrees/second and radians/second. All rates use source-video time: playing at 0.25× changes animation speed, not the measured rate.

This is the rate at which the target ray sweeps across the camera's view. Camera movement contributes to it. It does not measure target spin, world-relative motion, gimbal shaft speed or metres/second, and it is not a motor command.

![The running browser shows +6.38 deg/s and +0.1113 rad/s for a clearly labeled generated geometry fixture; this is not a measured camera calibration](images/angular-live-synthetic.png)

The screenshot uses a generated trajectory solely to make the new readouts inspectable. Real-video rates require accepted matching calibration.

## Use it in the animation

1. Start `python -m toad_vision.viewer` in the installed environment and open the printed local URL.
2. Select **Run model**, the video, model and device, then **Load**. Saved runs replay their historical results and cannot accept a new calibration.
3. Expand **Calibration** and choose an accepted repository-format calibration JSON for this video's fixed optical state and capture geometry. Focal length and capture-mode fields populate from the artifact; verify them.
4. Confirm that fixed focal length, focus, stabilization and capture mode match this video. This is an operator assertion, not an automatic measurement of the lens state. For an unknown or changing state, leave calibration unapplied.
5. Click **Apply to this video**. Applying pauses the animation and resets velocity warmup. Choose a target on the right if several are present, then play or step forward. After three distinct actual observations, eligible rates become visible.
6. **Clear** removes calibration and pauses/resets warmup. Manual strict calibration is cleared on source/model **Load**. A configured hash-bound photo estimate reapplies on Load unless Clear disabled it in the current process; see [photo-estimate controls](photo-calibration-estimates.md). Nonsequential seeking within the loaded video retains geometry but restarts motion history.

The upload validates the same contract as benchmark file loading: schema version 1, OpenCV pinhole model, finite K/distortion, exact requested focal/mode, at least 10 usable fitting views and corresponding per-view errors. Frame width and height must match exactly. If available, the source's focal metadata snapshot must match too; that snapshot is not per-frame zoom telemetry. Rejected uploads leave the previous valid binding intact. No dimensions, missing fields or insufficient view counts are silently repaired.

**Real-footage limit:** the local 12/60 mm fits have 8/5 usable views at 5184×3888. The current videos are 3840×2160 and their precise capture mapping remains unverified. The strict loader rejects these photo reports. The explicit photo-estimate branch now permits approximate numeric rates under declared mapping/focal assumptions and preserves the real counts. It does not establish validated video calibration or physical angular accuracy. See [photo estimates](photo-calibration-estimates.md), [calibration integration](calibration-integration.md) and the [capture protocol](capture-and-calibration.md).

## What happens to one frame

![Observed source-pixel state is converted through matching calibration into a synchronized angular readout, with missing or unsuitable data withheld](diagrams/angular-runtime.svg)

<details>
<summary>Editable Mermaid source: angular runtime</summary>

<!-- diagram: angular-runtime -->
```mermaid
flowchart TB
    accTitle: Runtime Angular Velocity
    accDescr: An actual selected observation updates the pixel Kalman filter. Matching source-time posterior position and velocity enter a fixed-calibration derivative. Missing observations or invalid geometry produce null rates. The viewer publishes rates with the same displayed frame.
    frame["Decoded frame<br/>source pixels and video time"] --> selected{"Actual selected target?"}
    selected -->|yes| filter["Pixel Kalman update<br/>third observation or later"]
    selected -->|no| empty["No angular rate<br/>forecast stays advisory"]
    filter --> state["Same-time posterior<br/>u, v, vx, vy"]
    calibration["Accepted fixed-state calibration<br/>K, distortion, source geometry"] --> derivative
    state --> derivative["Invert point distortion<br/>local yaw derivative times velocity"]
    derivative --> valid{"Stable finite geometry?"}
    valid -->|no| empty
    valid -->|yes| rate["Signed yaw rate<br/>rad/s and deg/s"]
    rate --> output["Same frame snapshot<br/>animation overlay and sidebar"]
    empty --> output
    rate --> log["New benchmark frame log<br/>angular_motion"]
```

</details>

Detection, target selection, pixel-motion estimation and drawing remain in original source-image coordinates. The image is not fully rectified or resampled. Geometry corrects only the points needed for the angular calculation.

## Calculation and symbols

Ignoring distortion for the derivation, a horizontal camera ray obeys

$$
x=\frac{u-c_x}{f_x},\qquad \theta=\arctan x.
$$

For fixed intrinsics, the chain rule gives

$$
\dot\theta=\frac{1}{1+x^2}\frac{\dot u}{f_x}
=\frac{f_xv_x}{f_x^2+(u-c_x)^2}.
$$

| Symbol | Meaning and units |
| --- | --- |
| $u,v$ | Filtered target center in original source pixels; horizontal right, vertical down |
| $v_x=\dot u,v_y=\dot v$ | Filtered horizontal/vertical velocity, pixels per source-video second |
| $f_x,f_y$ | Calibrated pixel focal lengths in K, pixels; distinct from physical focal length in mm |
| $c_x,c_y$ | Calibrated principal point in K, pixels; need not equal image midpoint |
| $x,y$ | Undistorted normalized ray coordinates, dimensionless |
| $\theta$ | Horizontal camera-relative bearing, radians |
| $\dot\theta$ | Horizontal bearing rate, radians per second |

For example, an ideal synthetic camera with $f_x=1000$ px and $v_x=100$ px/s gives 0.1 rad/s at $u=c_x$, but 0.05 rad/s at $u=c_x+1000$. Equal pixel speeds need not imply equal angular speeds.

For the actual implementation, let $g(u,v;K,d)$ be the inverse point-distortion map, returning normalized $(x,y)$. At fixed K,d,

$$
\theta(u,v)=\operatorname{atan2}(g_x(u,v),1),\qquad
\dot\theta=\frac{\partial\theta}{\partial u}v_x+
\frac{\partial\theta}{\partial v}v_y.
$$

The vertical term matters: radial/tangential distortion can couple image axes. Using only scalar speed or only $v_x$ with distorted pixels would miss that coupling. When K,d change during zoom, additional time derivatives are required; this fixed-state implementation withholds output for a configuration marked `continuous_zoom`.

The geometry helper samples the angular map at 0.5 px and 0.25 px spatial steps, using central differences inside the image and second-order one-sided differences at boundaries. It batch-inverts the points with `cv2.undistortPointsIter` (100 iterations, tolerance 1e-12), checks forward projection residuals against 1e-5 px, and checks derivative agreement (relative tolerance 1e-3, absolute 1e-8). Unstable or nonfinite results are withheld. These are numerical checks, not calibrated physical error bounds. All supported OpenCV pinhole coefficient-vector lengths (4, 5, 8, 12, 14) are covered by synthetic tests.

The filter's posterior position and velocity are from the **same state at the same timestamp**. The existing `motion.center_px` stays the raw observed center; new `filtered_center_px` and `estimate_timestamp_ms` provide the matching posterior for angular conversion. Existing `yaw_error_rad` stays the raw-center ray angle. `angular_motion.bearing_yaw_rad_filtered` is the filtered bearing, so their values can differ without a coordinate error.

In [single-ball mode](single-ball-tracking.md), the filter follows explicit logical target B1 across backend T ID changes. Angular eligibility requires matching logical ID, current T ID, label and timestamp. The single-ball assumption changes association continuity; calibration and observed-state requirements remain in force.

## Availability and recording

| Situation | Angular display and numeric output |
| --- | --- |
| Matching calibration, actual selected observation, warmed-up matching state | Signed observed estimate |
| No accepted calibration | **Uncalibrated**, numeric rates null |
| First two observations, selection change or history reset | **Warming up**, numeric rates null |
| Missing selected target, including a predicted ball | **Unavailable**, numeric rates null |
| Stale/mismatched state, outside-image posterior or unstable distortion inverse | **Unavailable**, reason retained, numeric rates null |
| Processing error or source loading | Prior angular readings cleared |
| Older saved log without angular telemetry | Unavailable; no reconstructed or invented historical rate |

The worker publishes image, selected target, motion and angular result atomically. The browser decodes that image before updating its canvas and readouts, rejects out-of-order revisions, and requires matching angular/frame timestamps plus an actual selected target before showing a number. Paused playback retains the estimate for the displayed video frame.

New benchmark runs use the same conversion and store `angular_motion`: `status`, `reason`, `timestamp_ms`, `reference_frame="camera_relative"`, `method`, filtered bearing, rates in both units, state provenance and calibration ID. `control_eligible` is always false. Conversion time is included in `geometry_ms`; no additional model is run. The encoded benchmark video keeps its existing pixel-motion overlay; angular rates are available in its JSON log and in saved-run browser playback.

Viewer calibration IDs hash canonical uploaded JSON (sorted keys, compact separators, UTF-8); session metadata labels this `hash_scope="canonical_uploaded_json"`. Benchmark IDs remain the SHA-256 of calibration file bytes, recorded in `run.json`. Those hash scopes differ intentionally. Viewer sessions are transient inspection sessions and do not automatically save a benchmark run.

## Inspect and reproduce verification

- [Geometry implementation](../src/toad_vision/geometry.py): inverse distortion and local derivative.
- [Eligibility and telemetry](../src/toad_vision/angular_motion.py): matching observations/state and null-output rules.
- [Viewer integration](../src/toad_vision/viewer_engine.py): calibration binding and frame publication.
- [Synthetic geometry tests](../tests/test_angular_motion.py), [viewer tests](../tests/test_viewer.py) and [benchmark tests](../tests/test_benchmark.py).
- [Verification record](measurements/2026-11-02-angular-runtime/README.md): actual commands, numeric example and browser evidence.

```bash
.venv/bin/python -m pytest -q
.venv/bin/python -m toad_vision.viewer --port 8766
# In another terminal; requires the optional ui-test extra and browser:
.venv/bin/python scripts/check_angular_velocity_ui.py --real-url http://127.0.0.1:8766
```

The browser checker generates a labeled synthetic video and test-only intrinsics, applies them through the actual upload controls, verifies both units and the animated update, checks loss/clear behavior and layouts at 1600/800/360 px. Its optional real-footage check runs YuNet on `close_up_attack.mp4` and verifies that missing calibration produces no numeric angular rate. Generated fixtures and screenshots stay under ignored `results/angular_velocity_review/`.

Independent angular ground truth, a matching real-video calibration and detector/filter error characterization are still needed before claiming physical angular accuracy or controller readiness. The [original plan](plans/2026-11-02-angular-velocity.md) details these experiments and world-motion/zoom extensions.
