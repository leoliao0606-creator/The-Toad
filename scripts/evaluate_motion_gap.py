"""Replay logged detections with a controlled gap; this is not occlusion ground truth."""

import argparse
import copy
import json
import math
from pathlib import Path

import cv2

from toad_vision.benchmark import _code_hashes, sha256_file
from toad_vision.motion import TargetMotion
from toad_vision.viewer_engine import render_pair


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True, help="Run containing frames.jsonl and run.json")
    parser.add_argument("--track-id", type=int, required=True)
    parser.add_argument("--gap-start", type=int, required=True, help="First withheld source frame")
    parser.add_argument("--gap-frames", type=int, default=6)
    parser.add_argument("--video", type=Path, help="Optional relocated source recording")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if min(args.track_id, args.gap_start) < 0 or args.gap_frames < 1:
        parser.error("Track ID/start must be nonnegative; gap length must be positive")
    if args.output.exists() and (not args.output.is_dir() or any(args.output.iterdir())):
        parser.error("Output must be absent or empty")
    manifest = json.loads((args.run / "run.json").read_text())
    source = manifest["source"]
    video = args.video or Path(manifest["source_video"])
    if sha256_file(video) != source["sha256"]:
        parser.error("Recording SHA-256 differs from the detection run")
    rows_path = args.run / "frames.jsonl"
    rows = [json.loads(line) for line in rows_path.read_text().splitlines() if line.strip()]
    end = args.gap_start + args.gap_frames
    references = {}
    for row in rows:
        matches = [d for d in row["detections"] if d.get("track_id") == args.track_id and d.get("label") == "sports ball"]
        if len(matches) == 1:
            references[row["frame_id"]] = matches[0]
    if not all(index in references for index in range(args.gap_start, end)):
        parser.error("Every withheld frame needs exactly one logged sports-ball reference for this track")
    if sum(index < args.gap_start for index in references) < 3:
        parser.error("At least three earlier reference observations are required")
    args.output.mkdir(parents=True, exist_ok=True)
    motion = TargetMotion()
    preview_frames = {args.gap_start - 1, args.gap_start, end - 1, end, end + 2}
    previews, trace, errors = {}, [], []
    counts = {}
    for original in rows:
        index = original["frame_id"]
        reference = references.get(index)
        withheld = args.gap_start <= index < end
        selected = None if withheld else reference
        result = motion.update(original["timestamp_ms"], selected, (source["width"], source["height"]))
        error = None
        if withheld:
            status = result["status"]
            counts[status] = counts.get(status, 0) + 1
            if status == "predicted":
                error = math.dist(result["center_px"], reference["center_px"])
                errors.append(error)
        trace.append({"frame_id": index, "timestamp_ms": original["timestamp_ms"],
                      "observation_withheld": withheld, "motion": result,
                      "detector_reference_center_px": reference["center_px"] if reference else None,
                      "error_vs_detector_reference_px": error})
        if index in preview_frames:
            row = copy.deepcopy(original)
            row.update(selected=selected, motion=result, target_found=selected is not None,
                       state="tracking" if selected is not None else "lost", yaw_error_rad=None)
            if withheld:
                row["detections"] = [d for d in row["detections"] if d.get("track_id") != args.track_id]
            previews[index] = row
    capture = cv2.VideoCapture(str(video))
    try:
        for index, row in previews.items():
            capture.set(cv2.CAP_PROP_POS_FRAMES, index)
            ok, frame = capture.read()
            if not ok:
                raise RuntimeError(f"Cannot decode preview frame {index}")
            pair = render_pair(frame, row, 960)
            (args.output / f"frame-{index:05d}.jpg").write_bytes(pair)
    finally:
        capture.release()
    report = {
        "method": "controlled_detector_observation_gap",
        "source_sha256": source["sha256"], "input_frames_sha256": sha256_file(rows_path),
        "code_sha256": {**_code_hashes(), "scripts/evaluate_motion_gap.py": sha256_file(__file__)},
        "track_id": args.track_id, "gap_start": args.gap_start, "gap_frames": args.gap_frames,
        "motion_estimation": motion.metadata, "gap_status_counts": counts,
        "predicted_reference_frames": len(errors),
        "mean_error_vs_detector_reference_px": sum(errors) / len(errors) if errors else None,
        "max_error_vs_detector_reference_px": max(errors) if errors else None,
        "physical_speed_m_s": None, "occluded_ball_accuracy": None,
        "limitations": [
            "Observations are deliberately withheld; the ball may remain visible in preview images.",
            "Reference centers come from a detector/tracker, not independent physical ground truth.",
            "A track ID does not establish physical identity; camera movement and zoom contribute to image motion.",
            "Prediction spread is model-derived; its noise assumptions are uncalibrated.",
        ],
    }
    (args.output / "validation.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    (args.output / "trace.jsonl").write_text("".join(json.dumps(r, allow_nan=False) + "\n" for r in trace))
    print(json.dumps({k: report[k] for k in ("method", "gap_status_counts", "predicted_reference_frames",
                                           "mean_error_vs_detector_reference_px", "occluded_ball_accuracy")}, indent=2))


if __name__ == "__main__":
    main()
