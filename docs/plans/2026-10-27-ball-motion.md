# Ball motion and short-gap prediction

Use the subagent-driven-development workflow: independent module implementation, specification review, then quality review. All repository text stays English.

## Scope and contract

Add source-image velocity (px/s) for the selected target and advisory short-gap prediction for a selected sports ball. A constant-velocity Kalman model uses source-video timestamps, independent of inference FPS and playback speed. Prediction cannot reveal a hidden ball or establish physical speed. Camera movement, zoom, depth changes, bounces, contact and abrupt direction changes limit it.

`TargetMotion.update(timestamp_ms, selected, frame_size)` consumes an optional source-coordinate detection dict and `(width, height)`. It returns JSON-safe motion metadata: `status` (`unavailable`, `warming_up`, `observed`, `predicted`, `expired`), `reason`, `center_px`, `velocity_px_s`, `speed_px_s`, `spread_px`, `age_ms`, `track_id`, `identity_id`, `label`, `model`, `coordinate_system`, `prediction_horizon_ms`, `physical_speed_m_s: null`, `control_eligible: false`.

Three observations and a positive time span are required before velocity/prediction. Prediction is limited to sports balls, 500 ms after the last actual observation, and centers inside the source frame. Expired, invalid or insufficient history has no usable velocity/prediction. A changed selected track/identity resets history; the estimator never substitutes another detection. Nonsequential seek, reload, target change/clear reset history. Same-frame pause/refresh does not add a measurement.

`selected`, `target_found`, selection state and yaw remain observation-based. A prediction never becomes a detection, selected target, measured identity or controller input. Saved logs without motion show unavailable; new logs carry motion alongside original detections. Prediction spread is model-derived, not measured error or calibrated probability.

## Tasks

1. Implement `motion.py` and meaningful synthetic tests for known motion, missing data, horizon expiry, target/time/geometry reset, no-frame-rate dependence, frame boundaries and invalid input.
2. Add GUI inspector speed, horizontal/vertical components, direction arrow, prediction state/age and an English explanation. Reuse visual style. Keep playback speed clearly separate from target speed. Older saved logs remain supported.
3. Integrate one shared estimator into fresh viewer processing and benchmark logging. Add prediction/velocity overlay only on annotated views; retain untouched original. Include source/module hashes and settings with new measurements.
4. Test generated sequences with controlled missing observations and real GH5 II ball footage. Controlled omissions test prediction plumbing, not physical occlusion accuracy. Inspect frames; preserve unmeasured accuracy/physical speed/latency as unknown.
5. Complete independent spec and quality reviews, full regression, browser and English/link checks. Update concise operation documentation and report actual evidence. Commit/push with a short English message per the user's established workflow.
