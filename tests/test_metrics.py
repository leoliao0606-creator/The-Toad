"""Tests use synthetic labels; they are not tracking benchmark results."""

import json

import pytest

from toad_vision.metrics import evaluate_quality, load_annotations, operational_metrics


def record(frame_id, bbox=None, track_id=1, label="face"):
    return {
        "frame_id": frame_id,
        "target_found": bbox is not None,
        "selected": None if bbox is None else {
            "bbox": bbox, "track_id": track_id, "label": label,
            "center_px": [(bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2],
        },
        "yaw_error_rad": None,
    }


def annotation(frame_id, *, visible=True, target_id="actor", label="face"):
    return {"frame_id": frame_id, "visible": visible, "bbox": [10, 10, 30, 30] if visible else None,
            "label": label, "target_id": target_id}


def test_absent_ground_truth_cannot_be_reported_as_recall():
    rows = [record(0, [10, 10, 30, 30]), record(1)]
    assert operational_metrics(rows)["selected_target_availability"] == 0.5
    result = evaluate_quality(rows, None)
    assert result["recall"] is None
    assert result["center_error_mean_px"] is None
    assert result["id_switches"] is None


def test_quality_only_uses_annotated_frames_and_iou_matches():
    rows = [record(0, [10, 10, 30, 30]), record(1, [50, 50, 70, 70]), record(2), record(3)]
    result = evaluate_quality(rows, [annotation(0), annotation(1)])
    assert result["evaluated_frames"] == 2
    assert result["visible_frames"] == 2
    assert result["recall"] == 0.5
    assert result["center_error_mean_px"] == 0
    assert result["yaw_error_mean_abs_rad"] is None


def test_switch_count_is_for_same_ground_truth_identity_only():
    rows = [record(0, [10, 10, 30, 30], 7), record(1),
            record(2, [10, 10, 30, 30], 8), record(3, [10, 10, 30, 30], 9)]
    labels = [annotation(0), annotation(1), annotation(2), annotation(3, target_id="other")]
    assert evaluate_quality(rows, labels)["id_switches"] == 1


def test_person_center_must_never_be_scored_against_a_face_box():
    with pytest.raises(ValueError, match="label"):
        evaluate_quality([record(0, [10, 10, 30, 30], label="person")], [annotation(0)])


def test_invisible_target_false_positive_is_separate_from_recall():
    rows = [record(0), record(1, [10, 10, 30, 30])]
    result = evaluate_quality(rows, [annotation(0, visible=False), annotation(1, visible=False)])
    assert result["recall"] is None
    assert result["false_positive_invisible_frames"] == 1


def test_angular_error_requires_calibration_and_uses_labeled_center():
    rows = [record(0, [12, 10, 32, 30])]
    rows[0]["yaw_error_rad"] = 0.22
    result = evaluate_quality(rows, [annotation(0)], yaw_from_pixel=lambda u, v: u / 100)
    assert result["center_error_mean_px"] == 2
    assert result["yaw_error_mean_abs_rad"] == pytest.approx(0.02)


def test_initial_missing_frames_are_not_reacquisition_events():
    rows = [record(0), record(1, [10, 10, 30, 30]), record(2), record(3, [10, 10, 30, 30])]
    result = operational_metrics(rows)
    assert result["loss_events"] == 1
    assert result["same_selection_reacquisition_events"] == 1


@pytest.mark.parametrize("labels", [
    [annotation(0), annotation(0)],
    [{**annotation(0), "bbox": [30, 10, 10, 30]}],
    [{**annotation(0), "bbox": [0, 0, 101, 20]}],
    [{**annotation(0), "visible": "yes"}],
    [{**annotation(0), "target_id": ""}],
])
def test_invalid_or_ambiguous_annotations_rejected(tmp_path, labels):
    path = tmp_path / "labels.json"
    path.write_text(json.dumps(labels))
    with pytest.raises(ValueError):
        load_annotations(path, width=100, height=100)
