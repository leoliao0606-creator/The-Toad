# Existing photo-fit integration verification

_2026-11-03 · approximate geometry under declared assumptions, not measured video angular accuracy_

**Follow-up:** [focal-aware source switching](../2026-11-03-focal-switching/README.md) extends the original one-source binding below to all 19 known compatible recordings and explicitly unvalidated interior focal settings. The results below preserve the original endpoint-integration review.

The user authorized connecting the already-measured 12/60 mm fits. The [delivered behavior](../../photo-calibration-estimates.md) uses an explicit photo-estimate level rather than changing original counts or treating an unknown photo/video mapping as verified. [review.json](review.json) records source-report hashes, unchanged endpoint values, effective geometry, current frame telemetry, test output and browser checks.

## Measured input preservation

```bash
.venv/bin/python scripts/import_photo_calibrations.py --input-root ../calibration_results
```

The profiles preserve actual 8/5 view counts, K, distortion and fitting residuals from the two original JSON reports. Each imported artifact identifies its original report SHA-256. No RAW/photo/video source is added to Git. Original residuals remain in 5184×3888 photo pixels; no transformed RMS is presented as video validation.

The current 3840×2160 source uses an assumed centered crop `[0,486,5184,2916]` followed by scale 20/27. That produces effective fx=13385.7230, fy=13434.6018, cx=1715.7261, cy=1025.9229 for the 60 mm endpoint. This verifies a declared mathematical transform, not the physical camera's capture region. Constant focal length, focus/stabilization correspondence and angular accuracy remain unverified.

## Actual-video/UI checks

```bash
.venv/bin/python -m toad_vision.viewer --port 8766
.venv/bin/python scripts/check_photo_calibration_ui.py
```

The checker first reuses the real single-ball replay check for frames 0–136. It then verifies the configured source-hash binding, actual five-view provenance, expected transformed K, `Approximate`/`≈` labels and numeric units. Frame 136 produces **−5.0494690025 deg/s**, **−0.08812985957 rad/s** from the observed pixel-filter state under those assumptions. Playback advances the frame timestamp and updates the numeric result.

It also checks that a 12 mm profile is rejected for the video's 60 mm metadata snapshot, a mapping change clears prior velocity output, the strict form refuses a photo estimate, Clear removes geometry, selecting the estimate restores it, and reloading reapplies the hash-bound profile. It checks 1600/800/360 px layouts and browser page errors. Generated snapshots and detailed logs remain under ignored `results/photo_calibration_review/`; the feature guide contains a real-frame screenshot with the approximation visible.

The older synthetic angular-UI checker is also run independently to verify the strict measured-calibration path still displays its known values. The optional real unavailable check in that script now explicitly clears and restores a configured photo estimate, preserving its original missing-calibration test purpose.

## Regression checks

```bash
.venv/bin/python -m pytest -q
node --check src/toad_vision/viewer_assets/viewer.js
```

**311 tests passed.** New tests cover measured-value/count preservation, explicit approximate-only loading, strict 10-view enforcement, crop and resize geometry, source residual units, angular labels and control exclusion, wrong source hashes, transactional rejection, focal/zoom guards, automatic reload and Clear. Existing target-loss and single-ball tests continue to pass. No dependency was added.
