# Angular-rate plan: synthetic formula and diagram checks

_2026-11-02 · mathematical verification only; the runtime angular-rate feature is proposed_

The [implementation plan](../../plans/2026-11-02-angular-velocity.md) derives camera-relative yaw rate from a consistent filtered pixel position and velocity. It separates fixed calibration, distortion, variable zoom, missing targets and camera rotation.

Run the formula checks from the repository root:

```bash
python docs/measurements/2026-11-02-angular-rate/check_formulas.py
```

[numerical_checks.json](numerical_checks.json) records the script hash, NumPy/OpenCV versions, synthetic intrinsics/distortion and eight named checks. Four pinhole examples verify center/off-axis conversion, sign and zero horizontal rate. Further checks cover a known distorted ray trajectory, vertical distortion coupling, crop/anisotropic resize invariance, and a stationary ray during changing focal length/principal point. All assertions passed.

The largest error in the selected distorted-ray/resize numerical checks was below `1e-6 rad/s`; this is a calculation budget for these fixtures, not measured GH5 II or detector accuracy. Existing camera footage was not assigned a newly inferred angular rate. The current still-photo calibration acceptance conditions were preserved.

[diagram_validation.json](diagram_validation.json) records successful Mermaid rendering, accessible SVG metadata and local-link checks for two new diagrams. [browser_checks.json](browser_checks.json) verifies their text bounds in a headless browser. Regenerate or check them with:

```bash
python scripts/render_doc_diagrams.py \
  --document docs/plans/2026-11-02-angular-velocity.md --check-only
```

To regenerate rather than check existing SVGs, replace `--check-only` with `--mermaid-js /path/to/mermaid.min.js`; the measured render used Mermaid 11.12.0 and system Chrome. The [viewer review](../2026-11-02-viewer-review/README.md) separately records the 226 passing existing tests and real CPU/browser smoke checks performed while splitting the pending changes into commits.
