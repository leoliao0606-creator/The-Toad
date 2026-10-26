"""Operational observations and optional human-labeled selected-target metrics.

    Annotation JSON is a list with one selected target per labeled frame:
    [{"frame_id": 0, "visible": true, "bbox": [x1,y1,x2,y2],
      "label": "face", "target_id": "actor_a"}]

    Boxes use original source-image pixels. Invisible targets require bbox=null.
    Missing annotation frames are excluded, never treated as absent targets.
    Recall requires selected-box IoU >= threshold; center errors are calculated
    on matched visible frames. ID switches count changes of the predicted ID
    between matched observations of the same annotated target, including gaps.
    This is a selected-target diagnostic, not full multi-object MOT evaluation.
"""

import json
import math
from pathlib import Path
from typing import Callable

import numpy as np


def load_annotations(path: str | Path, *, width: int, height: int) -> list[dict]:
    labels = json.loads(Path(path).read_text())
    if not isinstance(labels, list):
        raise ValueError("Annotations must be a JSON list")
    seen = set()
    for row in labels:
        if not isinstance(row, dict):
            raise ValueError("Each annotation must be an object")
        frame_id = row.get("frame_id")
        if isinstance(frame_id, bool) or not isinstance(frame_id, int) or frame_id < 0 or frame_id in seen:
            raise ValueError("Annotation frame_id must be unique and nonnegative")
        seen.add(frame_id)
        if not isinstance(row.get("visible"), bool):
            raise ValueError("Annotation visible must be a boolean")
        if not isinstance(row.get("label"), str) or not row["label"]:
            raise ValueError("Annotation label is required")
        if (not isinstance(row.get("target_id"), (str, int)) or isinstance(row["target_id"], bool)
                or isinstance(row["target_id"], str) and not row["target_id"].strip()):
            raise ValueError("Annotation target_id must identify the selected subject")
        if row["visible"]:
            bbox = row.get("bbox")
            if not isinstance(bbox, list) or len(bbox) != 4:
                raise ValueError("Visible target requires a four-coordinate source-pixel bbox")
            if not all(isinstance(v, (float, int)) and not isinstance(v, bool) and math.isfinite(v) for v in bbox):
                raise ValueError("Bounding-box coordinates must be finite numbers")
            x1, y1, x2, y2 = bbox
            if not 0 <= x1 < x2 <= width or not 0 <= y1 < y2 <= height:
                raise ValueError("Annotation bbox is invalid or outside source image geometry")
        elif row.get("bbox") is not None:
            raise ValueError("Invisible target must have bbox=null")
    return labels


def bbox_iou(first, second) -> float:
    x1, y1 = max(first[0], second[0]), max(first[1], second[1])
    x2, y2 = min(first[2], second[2]), min(first[3], second[3])
    intersection = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    area1 = max(0.0, first[2] - first[0]) * max(0.0, first[3] - first[1])
    area2 = max(0.0, second[2] - second[0]) * max(0.0, second[3] - second[1])
    union = area1 + area2 - intersection
    return intersection / union if union else 0.0


def operational_metrics(rows: list[dict]) -> dict:
    """Availability is an observation and must never be labeled detection recall."""
    found = sum(bool(row["target_found"]) for row in rows)
    current_missing = longest_missing = loss_events = reacquisitions = 0
    ever_found = False
    previous_found = False
    for row in rows:
        present = bool(row["target_found"])
        if present:
            if ever_found and not previous_found:
                reacquisitions += 1
            current_missing = 0
            ever_found = True
        else:
            current_missing += 1
            longest_missing = max(longest_missing, current_missing)
            if previous_found:
                loss_events += 1
        previous_found = present
    return {
        "frames": len(rows), "selected_target_found_frames": found,
        "any_detection_frames": sum(bool(row.get("detections")) for row in rows),
        "mean_detection_count": float(np.mean([len(row.get("detections", [])) for row in rows])) if rows else None,
        "unique_track_ids_observed": len({(item["label"], item["track_id"])
                                          for row in rows for item in row.get("detections", [])
                                          if item.get("track_id") is not None}),
        "selected_target_availability": found / len(rows) if rows else None,
        "longest_missing_run_frames": longest_missing,
        "loss_events": loss_events, "same_selection_reacquisition_events": reacquisitions,
    }


def evaluate_quality(rows: list[dict], annotations: list[dict] | None, *,
                     iou_threshold: float = 0.5,
                     yaw_from_pixel: Callable[[float, float], float] | None = None) -> dict:
    """Return null quality fields when independent human labels are absent."""
    if not 0 < iou_threshold <= 1:
        raise ValueError("IoU threshold must be in (0, 1]")
    result = {"evaluated_frames": 0, "visible_frames": 0, "matched_frames": 0,
              "iou_threshold": iou_threshold, "recall": None,
              "center_error_mean_px": None, "center_error_p95_px": None,
              "yaw_error_mean_abs_rad": None, "id_switches": None,
              "false_positive_invisible_frames": None}
    if annotations is None:
        return result
    by_frame = {row["frame_id"]: row for row in annotations}
    errors, angle_errors = [], []
    last_track_for_identity = {}
    switches = false_positives = 0
    for row in rows:
        label = by_frame.get(row["frame_id"])
        if label is None:
            continue
        result["evaluated_frames"] += 1
        selected = row.get("selected")
        if selected is not None and selected["label"] != label["label"]:
            raise ValueError("Prediction label differs from annotation label; face and person are separate tasks")
        if not label["visible"]:
            false_positives += int(selected is not None)
            continue
        result["visible_frames"] += 1
        if selected is None or bbox_iou(selected["bbox"], label["bbox"]) < iou_threshold:
            continue
        result["matched_frames"] += 1
        center = selected["center_px"]
        target_box = label["bbox"]
        target_center = ((target_box[0] + target_box[2]) / 2, (target_box[1] + target_box[3]) / 2)
        errors.append(math.hypot(center[0] - target_center[0], center[1] - target_center[1]))
        if yaw_from_pixel is not None and row.get("yaw_error_rad") is not None:
            angle_errors.append(abs(row["yaw_error_rad"] - yaw_from_pixel(*target_center)))
        track_id = selected.get("track_id")
        identity = label["target_id"]
        if track_id is not None:
            previous = last_track_for_identity.get(identity)
            if previous is not None and previous != track_id:
                switches += 1
            last_track_for_identity[identity] = track_id
    if result["visible_frames"]:
        result["recall"] = result["matched_frames"] / result["visible_frames"]
    if errors:
        result["center_error_mean_px"] = float(np.mean(errors))
        result["center_error_p95_px"] = float(np.percentile(errors, 95))
    if angle_errors:
        result["yaw_error_mean_abs_rad"] = float(np.mean(angle_errors))
    if result["evaluated_frames"]:
        result["id_switches"] = switches
        result["false_positive_invisible_frames"] = false_positives
    return result
