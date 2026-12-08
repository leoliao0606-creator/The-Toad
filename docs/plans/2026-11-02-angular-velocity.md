# Plan: calibrated angular velocity from selected-target pixel motion

_2026-11-02 · original implementation proposal and derivation_

**Implementation update:** fixed-state conversion, benchmark telemetry and synchronized viewer readouts are now implemented. See [the delivered behavior, controls and verification](../angular-velocity.md). The sections below retain the original planning perspective; planned future hardware/zoom capabilities are not delivered features. Matching real-video calibration and independent angular ground truth are still missing.

---

## 🎯 1. Outcome and precise meaning

The existing signed image velocity can be transformed into an estimate of the selected target's **camera-relative horizontal bearing rate**, provided that a valid calibration matches the video geometry and the lens state. The first implementation should support fixed focal length and publish radians per source-video second, with degrees/second as a display conversion.

This is the derivative of the target ray's yaw relative to the camera axis. It is distinct from a motor's angular velocity, the target's world-relative bearing rate, the target object's spin, and physical speed in metres/second. Camera intrinsics supply rays, not object depth. For the initial single-axis yaw project, camera-relative bearing rate is the relevant first output; world-motion compensation is a later extension.

The feature should extend the current architecture while preserving target-loss behavior, source-coordinate units and raw observations. It should not replace a missing target with a ball forecast. Published telemetry remains advisory; control eligibility is a separate hardware-integration decision.

## 🔎 2. What the code already provides

| Existing component | Available information | Consequence for this plan |
| --- | --- | --- |
| `video.VideoFrame` | Image, frame ID, timestamp in ms and provenance | Use video time, not playback or processing wall time |
| `selection.TargetSelector` | Actual selected detection or no target; tracking/loss state | No usable angular rate while selected target is missing |
| `motion.TargetMotion` | Signed `velocity_px_s=[vx,vy]` after at least 3 observations | Reuse both components, not scalar `speed_px_s` |
| `motion.center_px` on an observed frame | The latest **raw observed center** | It is not the filter's posterior position |
| `TargetMotion._state` | Internal posterior `[u,v,vx,vy]` | Expose a detached filtered-position/state snapshot explicitly |
| `geometry.Calibration` | Validated K,d, size, focal setting and capture mode | Preserve the existing minimum-view and matching checks |
| `geometry.pixel_to_yaw` | Distorted source pixel → normalized ray → yaw | Reuse its model and sign convention |
| `benchmark.run_benchmark` | Optional matching calibration; selected raw-center yaw; geometry timing | Integrate offline first, preserving existing raw-center yaw |
| Fresh viewer | Pixel motion present, yaw unavailable | Add calibration loading/matching before displaying angular rate |

An important implementation detail is already verified in `motion.py`: observed `center_px` is passed from the raw detection, while `velocity_px_s` is taken from the internal filter state. Evaluating a nonlinear map at that raw center and treating it as the derivative of the same filtered trajectory would silently mix estimates. Introduce `filtered_center_px` or an explicit posterior snapshot; preserve the old field's meaning for existing readers.

The current 12/60 mm fits are 5184×3888 still-photo fits with 8/5 usable views. They do not satisfy the repository's 10-view loading contract and do not establish matching 3840×2160 video geometry, focus or stabilization. See [calibration integration](../calibration-integration.md). Existing footage therefore cannot yet receive a validated measured angular-rate result. Do not insert an assumed FOV, an image-center principal point, or the unvalidated endpoint zoom interpolation as a fallback.

## 📐 3. Mathematical conversion

### 3.1 Fixed pinhole calibration, no distortion

Let `(u,v)` be source-image coordinates, `vx=du/dt` and `vy=dv/dt` in pixels/second. With fixed K, zero skew and no distortion:

$$
x=\frac{u-c_x}{f_x},\qquad\theta=\operatorname{atan2}(x,1).
$$

Differentiate using the chain rule:

$$
\frac{d\theta}{dt}=\frac1{1+x^2}\frac1{f_x}\frac{du}{dt}
=\boxed{\frac{f_x v_x}{f_x^2+(u-c_x)^2}}.
$$

The result is rad/s. Degrees/s is the same value multiplied by $180/\pi$. Positive means motion toward increasing camera-relative yaw, which is image right in the current convention. A leftward velocity must retain its negative sign.

Near the optical axis, `yaw_rate ≈ vx/fx` is a small-angle approximation. It should not be used globally: equal pixel speeds near the image edge and center imply different bearing rates. The scalar image speed loses direction and mixes horizontal/vertical motion, so `speed_px_s/fx` is not a yaw-rate formula.

The following values are **synthetic examples**, not GH5 II measurements:

| Pixel focal length | Offset from optical center | Horizontal velocity | Yaw rate |
| --- | ---: | ---: | ---: |
| 1000 px | 0 px | +100 px/s | +0.100 rad/s = +5.730 deg/s |
| 1000 px | +1000 px | +100 px/s | +0.050 rad/s = +2.865 deg/s |
| 1000 px | 0 px | −100 px/s | −0.100 rad/s = −5.730 deg/s |
| 1000 px | any valid offset | 0 px/s, vertical-only motion | 0 rad/s for this undistorted model |

### 3.2 The general fixed-calibration case includes distortion

Define the image-to-angle function using the exact model already used by the project:

$$
\phi(u,v;K,d)=\arctan\left(U_x(u,v;K,d)\right),
$$

where `U` is `cv2.undistortPoints` without an output projection matrix `P`; its output is dimensionless normalized coordinates.[^1] At fixed K,d:

$$
\boxed{\dot\theta=\frac{\partial\phi}{\partial u}v_x+
\frac{\partial\phi}{\partial v}v_y.}
$$

Both pixel-velocity components matter: radial and tangential distortion can couple vertical image displacement into the horizontal ray. For a constant horizontal ray and changing vertical ray, `u` may move because of distortion; including `vy` cancels the apparent horizontal rate correctly. Do not correct the velocity vector by passing it as a pixel to `undistortPoints`: that function maps positions, not displacement vectors.

For the first implementation, estimate the two derivatives numerically around the **posterior filtered center**, using central differences in the interior:

$$
\phi_u\approx\frac{\phi(u+\epsilon,v)-\phi(u-\epsilon,v)}{2\epsilon},\qquad
\phi_v\approx\frac{\phi(u,v+\epsilon)-\phi(u,v-\epsilon)}{2\epsilon}.
$$

Start with `epsilon=0.5` source pixel and verify stability at 0.25 and 1.0 pixel. Batch the center and stencil positions into one OpenCV call. At a boundary, use a declared one-sided stencil of sufficient accuracy, or return unavailable if a stable in-frame stencil cannot be formed. Do not silently clamp the filtered center or change pixel coordinate systems.

Check finite values and inversion round-trip consistency: project the returned normalized ray forward with K,d and compare to the input. Set the allowed round-trip residual from a numerical/validation budget, not from the training RMS alone. Reject a nonfinite, noninvertible or unstable mapping. If default iterative undistortion fails the numerical budget, evaluate `undistortPointsIter` with explicit convergence criteria and document the measured behavior; do not silently accept a large inverse residual.

An analytic inverse-distortion Jacobian could replace finite differences later after matching the supported OpenCV distortion models. The existing Calibration accepts 4/5/8/12/14 coefficients; a hand-derived five-coefficient shortcut must not silently handle the rational, thin-prism or tilted-sensor variants incorrectly.

### 3.3 Independent cross-check: differences of angles

For the same continuous selected trajectory at video timestamps:

$$
\bar\omega_{i-1,i}=\frac{\phi(u_i,v_i)-\phi(u_{i-1},v_{i-1})}
{(t_i-t_{i-1})/1000}.
$$

This is an **interval-average** estimate, with support `[t_(i-1),t_i]`, not an instantaneous estimate at an unspecified time. Raw position differences amplify detector noise; use it as an independent diagnostic and account for timestamp spacing. A later angle-domain filter can estimate `[theta, theta_dot]` directly if experiments show advantages over transforming the pixel filter.

Do not differentiate formatted UI values or saved rounded degrees. Do not divide the existing px/s velocity by time again. A repeated snapshot/frame adds no observation. Nonpositive or excessive time gaps, target changes, seek discontinuities, source/calibration changes and invalid timestamps clear the angle-difference history.

### 3.4 Zoom changes the equations

Even without distortion, when `fx` and `cx` vary with time:

$$
\boxed{\dot\theta=
\frac{f_x(\dot u-\dot c_x)-(u-c_x)\dot f_x}
{f_x^2+(u-c_x)^2}.}
$$

A fixed world/camera ray can move across pixels due solely to zoom. Using the fixed-K formula during zoom would assign a false angular motion. In the distorted case, the complete chain rule additionally contains derivatives with respect to all changing K,d parameters:

$$
\dot\theta=\phi_u\dot u+\phi_v\dot v+
\nabla_{K,d}\phi\cdot\frac{d(K,d)}{dt}.
$$

Phase 1 therefore remains fixed-focal. The existing `continuous_zoom` rejection must remain. A later phase needs synchronized, validated K(t),d(t), their temporal behavior and a corresponding geometry-aware motion estimator. Merely assigning a focal value to each frame while the pixel filter averages across changing zoom can remain biased; validate that transition explicitly.

### 3.5 Relative bearing rate versus world motion

For an aligned, planar yaw-only situation, with world bearing `beta` and camera yaw `q`:

$$
\theta=\beta-q,\qquad\dot\beta=\dot\theta+\dot q.
$$

A stationary world target appears to move when the camera turns. A tracked target centered by a turning camera can have nearly zero relative bearing rate even while its world bearing changes. Obtaining a world-relative rate needs a time-aligned encoder/IMU or another validated camera-rotation estimate, measured frame alignment and sign. In general 3D motion, rotate vectors between frames rather than adding arbitrary gyro axes. Target/camera translation and unknown depth still affect interpretations of physical motion. No IMU, encoder or actuator is assumed to exist.

## 🧭 4. Proposed data flow and availability rules

![Proposed fixed-focal angular-rate pipeline reuses selected observations and the pixel filter, with matching calibration and a separate advisory output](../diagrams/angular-rate-pipeline.svg)

<details>
<summary>Editable Mermaid source: proposed angular-rate pipeline</summary>

<!-- diagram: angular-rate-pipeline -->
```mermaid
flowchart TB
    accTitle: Proposed Calibrated Angular Rate Pipeline
    accDescr: The proposed geometry path uses a selected observation and a matching filtered position and velocity. Camera-relative angular telemetry stays separate from predictions and control.
    observation["Actual selected source-pixel center<br/>source-video timestamp"] --> filter["Existing pixel Kalman filter"]
    filter --> state["Explicit posterior snapshot<br/>filtered u, v, vx, vy"]
    calibration["Accepted fixed-focal calibration<br/>matched source geometry"] --> gate["Angular availability checks"]
    state --> gate
    observation --> gate
    gate --> geometry["Undistortion Jacobian<br/>position and velocity to yaw rate"]
    geometry --> output["Camera-relative rad/s and deg/s<br/>advisory telemetry, logged provenance"]
    observation --> raw_yaw["Existing observed-center yaw<br/>preserve current semantics"]
    calibration --> raw_yaw
    filter --> forecast["Missing-ball forecast<br/>separate display-only path"]
```

</details>

---

![Availability flow: no selected observation, unsuitable motion, or invalid calibration yields null angular-rate output rather than zero](../diagrams/angular-rate-availability.svg)

<details>
<summary>Editable Mermaid source: angular availability</summary>

<!-- diagram: angular-rate-availability -->
```mermaid
flowchart TB
    accTitle: Angular Rate Availability Decision
    accDescr: Availability requires a real selected target, an observed initialized motion state, matched fixed calibration, and valid numerical geometry. Missing evidence produces null output and a reason.
    selected{"Actual selected target<br/>in tracking state?"} -->|yes| motion{"Motion observed and initialized<br/>finite posterior position and velocity?"}
    selected -->|no| unavailable["Rate null<br/>publish explicit reason"]
    motion -->|no| unavailable
    motion -->|yes| calibration{"Calibration matches source<br/>fixed focal, size and capture mode?"}
    calibration -->|no| unavailable
    calibration -->|yes| numerical{"In-frame state and stable<br/>finite undistortion Jacobian?"}
    numerical -->|no| unavailable
    numerical -->|yes| available["Publish camera-relative rate<br/>control eligibility remains false"]
```

</details>

---

Proposed reason codes include `no_selected_observation`, `warming_up`, `prediction_only`, `calibration_unavailable`, `geometry_mismatch`, `zoom_unvalidated`, `motion_state_outside_frame`, `invalid_numeric_geometry` and `timestamp_discontinuity`. Use `null`, never numeric zero, when unavailable. Zero means a valid estimate of no relative yaw motion.

A fixed-K Jacobian conversion is frame-local, but its velocity is based on temporal history. Ensure source dimensions, target identity, calibration ID and lens state match that history. Changing calibration or source must reset the relevant estimators; do not keep a velocity estimated under an incompatible geometry.

## 🔧 5. File-by-file implementation work

Implement as small increments that can be reviewed and validated separately. The table describes future changes, not code already added by this plan.

| File or boundary | Proposed change | Preservation requirement |
| --- | --- | --- |
| `src/toad_vision/motion.py` | Add detached posterior filtered center/state snapshot; optionally expose full 4×4 covariance with declared state ordering | Keep observed `center_px` as raw observation; keep predictions advisory |
| `src/toad_vision/geometry.py` | Add fixed-calibration point-to-yaw Jacobian and pure position/velocity-to-rate conversion, with input validation and diagnostics | Reuse existing K,d conventions and support all declared distortion-vector lengths |
| New `src/toad_vision/angular_motion.py` | Join availability rules, estimator provenance and optional angle-difference history | Consume selection/motion/calibration; never select or identify targets |
| `src/toad_vision/benchmark.py` | Load/match calibration once; compute angular output after observed motion; include additional timing and artifact metadata | Preserve existing selected raw-center `yaw_error_rad` and unknown physical latency |
| `src/toad_vision/viewer_engine.py` | Later add explicit calibration selection/matching and publish angle/rate with the same frame snapshot | Incompatible geometry and fresh uncalibrated sessions keep null output |
| `viewer_assets/index.html`, `viewer.js` | Add a labeled camera-relative yaw-rate readout, units and unavailable reason | Keep pixel speed separate; clear stale values on load, error and loss |
| `metrics.py` | Aggregate availability and proposed independent rate-error metrics | Availability is not accuracy; interval and instantaneous references stay distinct |
| `tests/test_geometry.py`, `test_motion.py`, `test_benchmark.py`, `test_viewer.py` | Geometry, state/provenance, logging and UI integration regressions | Existing loss/prediction behavior must remain covered |

Use a value/snapshot API rather than reading private `_state` from benchmark or viewer code. Snapshot output must be a copy so external callers cannot mutate filter state. If covariance is exposed, declare state order `(u_px, v_px, vx_px_s, vy_px_s)` and the corresponding covariance units. Do not rename a raw field to imply it was always filtered.

Benchmark and viewer should call the same angular availability/conversion component to avoid separate formulas. Geometry helpers should remain stateless where possible. Only the optional angle-difference diagnostic needs target/time history.

Retain the current frame-image, pose and pixel-motion coordinate contracts. A future whole-frame rectification experiment would instead use K_new and zero distortion for the rectified points; it must not apply original lens correction twice.

## 📦 6. Proposed logging contract and uncertainty

Add an optional `angular_motion` object to each new frame record. An unavailable example is:

```json
{
  "angular_motion": {
    "status": "unavailable",
    "reason": "calibration_unavailable",
    "reference_frame": "camera_relative",
    "method": "fixed_focal_undistortion_jacobian",
    "timestamp_ms": 1000.0,
    "bearing_yaw_rad_filtered": null,
    "yaw_rate_rad_s": null,
    "yaw_rate_deg_s": null,
    "position_source": "pixel_kalman_posterior",
    "velocity_source": "pixel_kalman_posterior",
    "calibration_id": null,
    "model_spread_rad_s": null,
    "control_eligible": false
  }
}
```

This is a proposed schema example; current logs do not contain it. An available record should retain the same source frame timestamp, target track/appearance identity and calibration fingerprint in its frame or manifest context. Log numerical Jacobian settings, round-trip checks and estimator version. A calibration change starts a new compatible segment.

Keep `bearing_yaw_rad_filtered` explicitly separate from the existing `yaw_error_rad`, which uses the raw selected center. The rate represents the filtered state under the calibrated mapping; it need not equal the finite difference of noisy raw-center yaw samples.

Saved logs lacking the new object should show **Unavailable**, not retroactively acquire a rate at display time. A separately named offline reprocessing tool can create a new derivative artifact later, preserving the original logs and identifying any missing filtered state/covariance. Existing saved logs contain raw centers and filtered velocities, so they do not reconstruct the exact original posterior position without replaying the estimator and its configuration.

### Uncertainty interpretation

The current `spread_px` is a heuristic-model position spread, not a velocity standard deviation or independently calibrated confidence bound. Do not divide it by `fx` and label the result as angular-rate uncertainty.

At a fixed position with yaw Jacobian row $J_\theta=[\phi_u,\phi_v]$, a conditional velocity-only approximation is

$$
\sigma_{\omega}^2\approx J_\theta P_{vv}J_\theta^T.
$$

For the full pixel state $s=(u,v,v_x,v_y)$, define $g(s)=\phi_u v_x+\phi_v v_y$ and propagate

$$
\sigma_{\omega}^2\approx J_g P_sJ_g^T,
$$

where the first two components of $J_g$ include spatial derivatives of the yaw Jacobian. Calibration uncertainty adds further terms and correlations. Existing per-parameter calibration standard deviations do not provide the full K,d covariance. Until the noise models and propagation have been validated, either omit rate spread or label it **model spread**, with the conditional assumptions recorded; do not call it a measured error bar. This project's filter uses its own NumPy implementation of standard prediction/update concepts, rather than `cv2.KalmanFilter`.[^2]

Timing should separately record the new conversion stage, for example `angular_geometry_ms`, while keeping the documented overall processing scope consistent. No expected FPS or millisecond budget is asserted by this plan; measure the actual overhead on the portable CPU baseline before evaluating optional acceleration.

## 🧪 7. Validation and acceptance

### 7.1 Formula checks already performed for this plan

[check_formulas.py](../measurements/2026-11-02-angular-rate/check_formulas.py) and [numerical_checks.json](../measurements/2026-11-02-angular-rate/numerical_checks.json) provide reproducible double-precision **synthetic** checks. They verify:

1. The central and off-axis pinhole examples, direction sign and vertical-only zero yaw rate
2. A known yaw-rate ray trajectory projected through radial and tangential distortion
3. Numerical-Jacobian stability for epsilon 0.25/0.5/1.0 source pixel
4. Cancellation of distortion coupling for constant horizontal ray plus vertical motion
5. A known crop and anisotropic resize, transforming K, point and velocity together
6. A fixed ray during changing focal length/principal point, where dynamic compensation returns zero and the fixed-K shortcut gives a false nonzero rate

For these selected well-conditioned fixtures, pinhole error is required below $10^{-7}$ rad/s and the distorted/resize checks below $10^{-6}$ rad/s. Those assertions passed. They are numerical budgets for these fixtures, not real-video accuracy specifications, and do not cover every OpenCV distortion model or image-edge case.

Reproduce from the repository root in the normal environment:

```bash
python docs/measurements/2026-11-02-angular-rate/check_formulas.py
```

The script only checks formulas and writes its adjacent numerical report. It does not implement the production angular-motion component or modify measured calibration artifacts.

### 7.2 Required tests when implementing

| Area | Required case | Expected behavior |
| --- | --- | --- |
| Pinhole math | Center, edgeward offsets, zero and signed motion | Matches analytic derivative |
| Distortion | Supported 4/5/8/12/14-vector models, nonzero vertical component | Agrees with independently projected ray trajectories or rejects invalid inversion |
| Boundaries | Centers near each boundary, filter state outside frame | Defined stable stencil or unavailable; no silent clamping |
| State consistency | Raw center differs from posterior center | Conversion uses the declared posterior snapshot |
| Time | ms-to-seconds, irregular spacing, repeated revisions, reversed time | Correct units; duplicate frames add no observation; discontinuities reset |
| Identity | Explicit reselection, lost ID, ambiguous appearance, new source | No cross-target velocity reuse; no stale rate |
| Missing ball | Predicted/expired motion while selected target is absent | Angular rate null; no usable predicted target |
| Calibration | Missing file, focal/mode/size mismatch, changed artifact | Explicit unavailable/failure consistent with loader contract |
| Zoom | Static ray with changing K; unvalidated continuous zoom | No phase-1 rate during unvalidated zoom |
| Replay/UI | Old logs, seek, load, connection error, multiple revisions | Correct unavailable reason and no stale telemetry |
| Provenance/timing | Config, calibration and code hashes; warmup and stage scopes | Reproducible new result; no sensor-latency claim |

The geometry test may use exact synthetic pixel velocities. End-to-end tests must additionally feed actual noisy sampled observations through TargetMotion and measure its derivative accuracy, transients and smoothing delay. Do not assume a passing pure-geometry tolerance also holds for the pixel filter.

### 7.3 Actual-video validation

First obtain an accepted calibration in the exact fixed video mode. Use a controlled target or time-referenced camera/target motion with an independent bearing/rate reference. An encoder or gyro is useful only after its frame/sign/time alignment and measurement accuracy are established; a nominal motor command is not automatically ground truth.

Measure signed bias, median/p95 absolute rate error, availability, discontinuity/loss behavior and time lag. Ground-truth timestamp/rate uncertainty must be reported, especially when differentiating reference positions. If manual point labels are used, quantify annotation uncertainty and distinguish a smoothed/interval reference from instantaneous angular truth. Choose the task's acceptance tolerance after this reference's accuracy and the control requirements are established; none is invented here.

Check a stationary world target with a stationary camera, then a moving target, then a rotating camera. This separates estimator jitter, target relative motion and camera-motion effects. Treat blur, occlusion, small targets and off-axis observations as distinct conditions. Validate each required focal/mode independently before testing any interpolated zoom model.

## 🔄 8. Delivery sequence and operation

1. **Establish geometry:** acquire enough matching video-mode board views and independent validation; retain fixed focal/focus/stabilization provenance. Preserve the current rejection of the 8/5-view still reports as runtime video calibration.
2. **Expose consistent state:** add detached posterior snapshots and regression coverage; preserve raw center and prediction semantics.
3. **Add pure geometry and availability:** implement the Jacobian conversion and diagnostics; test synthetic rays and every supported model/boundary case.
4. **Integrate offline benchmark:** append explicit angular telemetry and timing/provenance, leaving original logs readable. Run one fixed-mode controlled sequence before comparing algorithms.
5. **Add viewer calibration controls and rate display:** reuse benchmark geometry rules and test loss/seek/loading/old-log behavior. Keep the display labeled camera-relative.
6. **Validate real-rate accuracy and delay:** use the independent reference, report limitations, and only then assess a future gimbal controller.
7. **Consider zoom and world compensation separately:** synchronize a validated K(t),d(t) model and camera-rate measurement before extending the fixed-focal interpretation.

The existing benchmark options already select a calibration, focal length and capture mode. A future implementation can initially compute angular telemetry whenever those options produce accepted geometry; an additional output flag may be useful for cost comparisons, but is not part of the current CLI. Do not present a proposed `--angular-rate` option as already executable.

After meaningful implementation changes, run `.venv/bin/python -m pytest -q`; run `.venv/bin/python -m pip check` if dependencies change. No new dependencies are expected for the proposed mathematical conversion. Reuse the existing CPU/OpenCV/NumPy baseline; benchmark performance before introducing a device-specific path.

The plan's diagrams can be regenerated with the documentation renderer's optional document selection:

```bash
python scripts/render_doc_diagrams.py \
  --document docs/plans/2026-11-02-angular-velocity.md \
  --mermaid-js /path/to/mermaid.min.js \
  --report /tmp/angular-rate-diagrams.json
```

Existing rendered files can be checked without a browser using the same `--document` plus `--check-only`. No physical actuation is part of the formula checks, offline benchmark, viewer work or this plan.

## 📚 9. Decision and references

Proceed with **fixed-focal, camera-relative yaw rate from a consistent pixel-filter state and the calibrated undistortion Jacobian** as the first implementation. Use angle differences as a diagnostic, keep unavailable output explicit, and collect matching video calibration before claiming measured angles or rates on current footage. Handle world-relative motion and continuous zoom as later independently validated extensions.

The current local-change review passed 226 existing tests, JavaScript syntax/DOM-reference checks, the existing documentation SVG/link checks, and real CPU YuNet browser smoke checks at three viewport widths. [Viewer review evidence](../measurements/2026-11-02-viewer-review/README.md) records those results. These existing-software checks and the new synthetic formula checks do not imply that the proposed angular-rate feature has been integrated.

[^1]: OpenCV. *Camera Calibration and 3D Reconstruction*. Pinhole equations, image coordinate conventions and normalized `undistortPoints` behavior: https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html
[^2]: OpenCV. *KalmanFilter class reference*. Standard prediction/correction and state-covariance terminology; The Toad implements the relevant operations in NumPy: https://docs.opencv.org/4.13.0/dd/d6a/classcv_1_1KalmanFilter.html
