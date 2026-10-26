# Local run artifacts

Each benchmark writes an isolated output directory containing `run.json`, `environment.json`, `frames.jsonl`, `timings.csv`, `summary.json`, and optionally `overlay.mp4`. A failed run records failure where initialization has reached the manifest stage. Existing nonempty run directories are never overwritten.

Raw run artifacts and annotated footage are ignored by Git. Selected machine-readable measurements may be copied to `docs/measurements/` together with the command and measurement scope. Original videos remain outside this repository.
