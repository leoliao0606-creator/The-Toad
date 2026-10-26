# Local smoke measurements

Twelve comparisons: four backends on the first 120 frames of three supplied GH5 II clips. Width 640, OpenCV threads 1, ten timing warmup frames, annotated output enabled. Face backends use CPU; YOLO uses CUDA device 0. See [status and limitations](../../status-2026-10-25.md).

`suite.json` contains all comparison summaries. `comparison.csv` is a compact derived table. Each job directory retains its source/model/tracker/config/code provenance (`run.json`), full summary, environment, and raw timing CSV. Original frame JSONL and overlays remain in the ignored local `results/smoke_2026-10-25/` directories.

`face_point_selection_demo` is an additional API demonstration, excluded from `suite.json` and its comparison table. It chooses a point in the first detected face box. Availability is not ground-truth accuracy.

No independent labels or calibration were supplied. Quality and physical sensor-to-output latency remain null. Whole-process RAM and whole-GPU snapshots must not be interpreted as isolated model memory; suite jobs share one Python process and can retain allocator caches.
