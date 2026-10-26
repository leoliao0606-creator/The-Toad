# Evaluation methodology

## Separate tasks

| Candidate | Output label | Tracking | Intended experiment |
| --- | --- | --- | --- |
| YuNet | face | Greedy IoU association | Face MVP baseline |
| MediaPipe short-range BlazeFace | face | VIDEO mode plus explicit IoU association | Face MVP alternative |
| YOLO26n | person | ByteTrack | General person baseline |
| YOLO26s | person | BoT-SORT, sparse optical-flow GMC, body ReID disabled | Moving-camera candidate |
| YuNet/SFace | face | Short tracks plus experimental appearance gallery | Reentry/identity hypothesis experiment |
| YOLO26n/s ball configs | sports ball | ByteTrack / BoT-SORT | Basketball-footage ball tracking |

These are candidates, not a measured ranking. Device `auto` resolves to available CUDA, MPS or CPU; record the actual backend device. Windows/macOS compatibility and CI definitions are not evidence of measured runs there. COCO person centers must never be scored against face boxes or treated as face yaw. General person tracking can later provide a search region for a dedicated face detector; this hybrid is not implemented. Camera motion compensation does not provide full IMU stabilization.

## Reproducible replay

Use the same source file, beginning frame, frame count, width, FPS/PTS, precision, device, target, and annotation protocol within each task comparison. Run jobs sequentially to avoid GPU contention. The original baseline configs scale to width 640; newer candidates may use a different explicit width, so match widths before comparison; record face size in pixels and try 960/1280 as a separate experiment. Changes in image size, confidence, tracker thresholds, or ReID require a new run directory.

```bash
python -m toad_vision.benchmark --video "path/to/your_video.mp4" --config configs/yunet.json --output results/yunet_demo --max-frames 120 --warmup 10 --overlay

python scripts/run_suite.py --suite configs/smoke_suite.json --output results/smoke_suite --max-frames 120 --warmup 10 --overlay
```

Auto-selection requires a single associated ID. Multiple candidates produce `ambiguous` and no selected target. `--target-point U V` uses source-resolution pixels; `--target-id N` requests an explicit ID. Once selected, loss clears target/yaw output while retaining the selected hypothesis. Baselines require explicit selection after a changed track ID. YuNet/SFace may reacquire the selected appearance identity on a new track; ambiguous or missing appearance does not fall back to the old track ID. Tracker IDs remain hypotheses: geometric association can still switch the physical person at a crossing, even if the numeric ID stays unchanged.

The supplied smoke suite references the original developer footage; adapt its paths before using it on another computer.

The frame log uses source-resolution coordinates and records source video timestamps, selected state, bbox, center, confidence, optional track and appearance identity IDs, focal length and yaw if measured. Per-frame inference timestamps are rounded to strictly increasing milliseconds for MediaPipe; provenance records source PTS versus FPS fallback. VideoSource does not load full frames into a list.

`run.json` stores source/model/tracker/calibration/annotation hashes, config/options, and status. `environment.json` stores package versions and host/GPU evidence. `frames.jsonl` and `timings.csv` are the raw evidence, with `summary.json` derived from those logs. File SHA-256 reads and cold backend construction are outside per-frame timing.

## Timing scope

- `backend_ms`: synchronized backend inference and association/tracking, including backend-specific preprocessing and output conversion. YOLO detector/tracker walls cannot be separated by this adapter and remain null.
- `decode_ms`, `preprocess_ms`, selection and geometry walls describe their named stages.
- `processing_ms`: decode through JSONL/optional overlay output, excluding timing-CSV serialization, resource samples, cold initialization, hashes, and final reports. It is an offline processing measurement.
- Initial frames remain logged and evaluated but are marked warmup and excluded from steady timing. Keep initialization and warmup evidence when reporting cold behavior.
- `sensor_to_output_latency_ms` remains null for offline footage. Model milliseconds or reciprocal FPS never establish live end-to-end latency. Output encoding on/off changes processing results and must be recorded.
- Process RSS describes this process. GPU memory/utilization/temperature snapshots are shared-device observations, not exclusive model allocation or a sampled peak. Continuous thermal/resource profiling is future work.

## Quality requires independent annotations

Without selected-target ground truth, report detection counts, selected-target availability, loss episodes, and duration only as operational observations. Recall, pixel/angle error and ID-switch counts stay null. Do not choose a winning face model from unannotated detection counts or short timing samples.

Annotation JSON contains one selected subject per labeled frame, in original source pixels. Frame IDs start at zero. Face and person annotations use separate files:

```json
[
  {"frame_id": 0, "visible": true, "bbox": [100, 200, 300, 400], "label": "face", "target_id": "actor_a"},
  {"frame_id": 1, "visible": false, "bbox": null, "label": "face", "target_id": "actor_a"}
]
```

This is a schema example, not an annotation of existing footage. Missing frames are excluded from the denominator. Invisible targets have null boxes. `--annotations path.json` validates box bounds and task labels. Recall requires a selected prediction with matching label and IoU at least 0.5. Center error is conditional on those matches; use recall alongside it to avoid hiding misses. ID switches compare predicted IDs of matched observations for the same annotated subject, including gaps. This selected-target diagnostic is not full multi-object MOTA/IDF1/HOTA.

The current `id_switches` diagnostic compares raw `track_id` values. It does not evaluate the experimental `identity_id` gallery. Counts of appearance IDs, links across tracks, or reacquisition events are observations; they do not establish physical identity accuracy. Face, person and sports-ball labels remain separate tasks.

Once calibration exists, angular quality compares predicted and annotated camera rays. This measures localization error, distinct from the target's angle relative to the camera axis. Fully labeled sequences are needed for loss duration, re-acquisition, occlusion, false selection, and crossing-person analysis.

## Technical sources

- [MediaPipe Python Face Detector](https://developers.google.com/edge/mediapipe/solutions/vision/face_detector/python): Tasks VIDEO API and timestamp requirements.
- [OpenCV YuNet](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet): dedicated face model and OpenCV adapter.
- [Ultralytics YOLO26](https://docs.ultralytics.com/models/yolo26/) and [tracking](https://docs.ultralytics.com/modes/track/): model identifiers and explicit tracker configuration.
- [OpenCV calibration](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html): chessboard fitting and distortion model.
- [PyTorch local installation](https://pytorch.org/get-started/locally/): select a compatible CUDA wheel and verify actual GPU execution.

Official performance figures are not used as local benchmark results.
