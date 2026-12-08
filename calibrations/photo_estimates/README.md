# Measured still-photo fits for approximate viewer geometry

These profiles preserve the actual endpoint K, distortion, fitting RMS, original image size and view counts from the user's 24 mm chessboard photographs. [photo_12mm.json](photo_12mm.json) has **8 views**; [photo_60mm.json](photo_60mm.json) has **5 views**. The `photo_provenance` fields identify the original report and its SHA-256. No source count or parameter was inflated to satisfy the strict runtime loader.

The files are explicitly `validation_level="photo_estimate"`. They cannot be loaded through the measured-calibration upload or benchmark `--calibration` path. The dedicated viewer adapter must select an unverified photo-to-video mapping, and its angular output remains labeled Approximate. These are not validated video-mode or zoom-dependent calibration artifacts.

Interior focal settings use a separate, in-memory linear K/distortion interpolation with `validation_level="interpolated_photo_estimate"`. It records zero directly measured views and unknown RMS; the 8/5 source counts are kept as endpoint provenance. No new measured calibration file is invented for 27 mm or any other interior setting.

Reproduce the import from the FinalProject sibling reports:

```bash
.venv/bin/python scripts/import_photo_calibrations.py --input-root ../calibration_results
# Also regenerate source-hash bindings for the 19 compatible known recordings:
.venv/bin/python scripts/import_photo_calibrations.py --bind-inventory data/inventory.json
```

The original photographs, RAW files and videos remain outside Git. See [photo-estimate operation and geometry](../../docs/photo-calibration-estimates.md).
