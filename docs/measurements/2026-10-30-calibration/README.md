# Still-image calibration and system-diagram review

_2026-10-30 · documentation and integration review, not a video calibration or control experiment_

---

## 📋 Scope and measured evidence

The user supplied actual calibration photographs in the sibling FinalProject `Calibration` directory and confirmed a measured printed square edge of 24 mm. Earlier workspace work produced separate 12 mm / 60 mm still-image fits. This review inspects how those results relate to the existing The Toad code and supplies a visual explanation for readers unfamiliar with the implementation.

[review.json](review.json) records the source-report hashes, the two K/distortion estimates, fitting and leave-one-view errors, view counts and the exact loader rejection messages. Direct external-file loading rejects the unsupported schema. Explicitly mapping the measured fields still rejects both groups because their actual counts, 8 and 5, are below the existing 10-view contract. No counts or acceptance conditions were changed.

The source photos are 5184×3888 stored JPEG pixels; the existing GH5 II videos are 3840×2160. Video active region, focus/stabilization correspondence, independently held-out accuracy and synchronized zoom state remain unverified. Matching runtime video calibration is therefore unavailable.

## 🎞️ Real-frame figure

The illustration in the [visual guide](../../visual-guide.md) comes from frame 0 of `close_up_attack.mp4` and the existing `results/face_point_selection_demo` row. It uses the current `viewer_engine.render_pair` to render two panels from one decoded frame. No inference was rerun, no saved result was edited, and no photo-derived yaw was assigned to the video. Source/run hashes, the selected box, center and null yaw are in review.json.

The public repository contains the illustrative JPEG, not the original video, board photos or RAW files. The original local recording and saved log are required to reproduce that specific image; generated-fixture tests can still exercise the software without them.

## 🧪 Diagram reproduction and checks

The canonical diagram definitions are Mermaid blocks in [visual-guide.md](../../visual-guide.md) and [calibration-integration.md](../../calibration-integration.md). Rendered SVGs are in `docs/diagrams/`. Each SVG carries an accessible title and description. Reading the SVGs requires no JavaScript or network connection.

To check the already rendered documentation using the normal environment:

```bash
python scripts/render_doc_diagrams.py --check-only
```

To regenerate, install the existing optional UI-test dependency and a Playwright browser, then supply a local Mermaid browser bundle. The measured render used Mermaid 11.12.0, Playwright and system Chrome. For example, after downloading the versioned bundle to a temporary file:

```bash
python -m pip install -e ".[ui-test]"
python -m playwright install chromium

python scripts/render_doc_diagrams.py \
  --mermaid-js /path/to/mermaid.min.js \
  --report /tmp/toad-diagram-check.json
```

Bundle source: [Mermaid 11.12.0 browser distribution](https://cdn.jsdelivr.net/npm/mermaid@11.12.0/dist/mermaid.min.js). If using an existing browser instead of Playwright's downloaded one, pass `--browser-executable /path/to/chrome`.

The renderer checks unique diagram names, Mermaid accessibility annotations, browser parsing/rendering, SVG title/description and local links in the entry documents. The retained [diagram validation](diagram_validation.json) records actual results. Additional software checks and screenshot inspection are recorded in [verification.json](verification.json).

## 📚 Interpretation

The [integration guide](../../calibration-integration.md) explains the existing point-undistortion hook, the whole-frame alternative, schema mapping and capture requirements. The [visual guide](../../visual-guide.md) covers system context, frame/coordinate flow, backend alternatives, target state, motion, browser synchronization and benchmark evidence.

No detector/tracker, viewer control or runtime calibration policy was changed by this documentation review. No hardware was actuated, no live camera pipeline was added and no new accuracy or speed claim was measured. Historical reports dated 2026-10-25 remain historical evidence; current entry documents now distinguish those earlier missing-data statements from the new still-image measurements.
