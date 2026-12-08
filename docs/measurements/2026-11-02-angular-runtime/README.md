# Angular-velocity implementation verification

_2026-11-02 · synthetic geometry, software behavior and browser checks; no real-camera angular accuracy claim_

The [feature guide](../../angular-velocity.md) describes the implemented behavior. [review.json](review.json) records a generated-geometry example and a real-video unavailable result. The synthetic intrinsics, fitting-view fields and zero residuals are test fixture values, not measurements or a calibration fit. They are never assigned to real footage.

## Reproduce

From the repository root in the existing environment:

```bash
.venv/bin/python -m pytest -q
node --check src/toad_vision/viewer_assets/viewer.js
.venv/bin/python -m toad_vision.viewer --port 8766
# In a second terminal, with the ui-test extra and a browser installed:
.venv/bin/python scripts/check_angular_velocity_ui.py --real-url http://127.0.0.1:8766
```

The browser checker creates a 640×360, 10 fps generated video with a target moving right at 60 source pixels/second and a controlled missing detection at 1200 ms. Its explicitly synthetic pinhole model has fx=fy=500 px and principal point (320,180). A test backend supplies known boxes: detector accuracy is not under test. The normal viewer worker, HTTP routes, upload controls, geometry code, image synchronization and JavaScript renderers are exercised.

At frame 5 (500 ms), the analytic pinhole expression evaluated on the filter's matching posterior gives **0.1112759644 rad/s**. The numerical derivative publishes **0.1112759583 rad/s**, or **6.3756427715 deg/s**. The animation and sidebar show **+6.38 deg/s**, with **+0.1113 rad/s** in the sidebar. This checks formula and display consistency; it does not bound detector or calibration error.

The UI check also verifies three-observation warmup, changing rates during playback, immediate null rates during the controlled gap despite an advisory ball forecast, clearing calibration and layouts without horizontal overflow at 1600/800/360 px. Browser page errors are collected. Generated videos, JSON fixtures and full screenshots stay in ignored `results/angular_velocity_review/`; the published example is labeled synthetic.

The optional real check runs CPU YuNet on the existing 3840×2160 `close_up_attack.mp4`, chooses a detected face and advances through actual observations. Pixel velocity becomes available while angular rates remain null with `calibration_unavailable`. This verifies honest unavailable behavior on real footage; it does not establish calibrated angular performance. The still-photo fits remain below the existing view-count threshold and do not establish this video's capture geometry.

Unit/integration tests additionally cover analytic central/off-axis/sign behavior, all supported distortion-vector lengths, vertical distortion coupling, boundary derivatives, known crop/resize, nonfinite/noninvertible geometry, posterior snapshots, stale/mismatched states, loss, reset, playback-speed independence, invalid calibration transactions, insufficient real view counts, dimension/focal/zoom mismatches, runtime errors and historical saved logs. See the final test result and environment/source fingerprints in [review.json](review.json).

The test environment is the local Linux development machine; no new dependency was added. CPU-based behavioral tests preserve the portable baseline. No live camera, motor, IMU or hardware controller was exercised.
