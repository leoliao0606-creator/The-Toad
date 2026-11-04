# Focal-aware video switching verification

_2026-11-03 · approximate software geometry, no physical angular accuracy claim_

The original photo integration bound only `close_up_attack.mp4` to its 60 mm endpoint. The user then switched to `fully_tracked_shot.mp4`, whose file metadata records **27 mm**. The running session had no calibration even though ball selection and pixel velocity were available. The old session snapshot is summarized in [review.json](review.json).

The fix registers all **19 compatible inventory recordings** by source filename and SHA-256. Seven recordings use exact measured photo endpoints, and twelve use explicitly unvalidated interior-focal interpolation. The metadata snapshot is assumed constant. Known zoom, missing/invalid focal metadata, incompatible camera/lens metadata and out-of-range focal settings are excluded by the binding generator; unknown recordings never silently inherit another source's geometry.

## Interpolation evidence

At 27 mm, weights 0.6875/0.3125 combine the original photo K and distortion before the assumed center crop/resize. Effective K is approximately:

```text
6106.54849      0       1847.51673
    0       6126.44196  1079.36068
    0          0          1
```

The resulting k1 is −0.02058272343; other endpoint-constrained coefficients stay zero. These are numerical estimates, not measured 27 mm calibration. Direct view count is 0, per-view errors are empty and fitting RMS is null. Actual endpoint counts 8/5, measured source hashes, weights and interpolation method are retained. Strict calibration upload refuses this level, and `control_eligible` remains false.

## Actual checks

```bash
.venv/bin/python -m pytest -q
node --check src/toad_vision/viewer_assets/viewer.js
.venv/bin/python scripts/check_inventory_photo_bindings.py
.venv/bin/python scripts/check_focal_switching_ui.py
```

The inventory checker hashes and decodes all 19 real files, while using a clearly synthetic detection backend to test binding/geometry without model or hardware dependencies. All 19 acquire source-specific approximate geometry and produce numeric angular telemetry for the synthetic observed state. This is not detector performance evidence.

The separate browser checker uses the actual YOLO26s/BoT-SORT ball pipeline on CUDA 0. It loads **60→27→12→27 mm** recordings through normal controls and confirms source-specific geometry and cleared velocity warmup. It then sequentially processes `fully_tracked_shot.mp4` through the user's **frame 146**. The observed pixel velocity is approximately (−247.9446,+351.2855) px/s; the declared 27 mm geometry produces **−2.3078074073 deg/s**, **−0.04027883776 rad/s**. The browser shows Approximate, `≈`, 27 mm interpolated and no measured 27 mm fit error. Layouts at 1600/800/360 px and page errors are checked.

Unit/integration tests additionally cover interpolation formulas, exact endpoint preservation, zero direct views/null RMS, strict-loader rejection, no extrapolation, missing focal metadata, matching image geometry, angular loss rules, camera/lens filtering, actual source switching, Clear isolation and inventory enrichment for explicit `--video` registration. The final test count, code fingerprints, source binding configuration and detailed browser/inventory reports are in review.json. No dependency was added.
