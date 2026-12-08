"""Behavioral checks for source-image motion and advisory ball prediction."""

import importlib.util
import json
import math

import pytest


def target(x=100, y=200, *, track_id=7, identity_id=None, label="sports ball"):
    return {
        "center_px": [x, y],
        "bbox": [x - 5, y - 5, x + 5, y + 5],
        "track_id": track_id,
        "identity_id": identity_id,
        "label": label,
        "confidence": 0.9,
    }


def motion_model(**kwargs):
    assert importlib.util.find_spec("toad_vision.motion") is not None, (
        "The selected-target motion estimator must exist"
    )
    from toad_vision.motion import TargetMotion

    return TargetMotion(**kwargs)


def warm(model, *, label="sports ball", track_id=7, identity_id=None):
    for timestamp in (0, 100, 200):
        result = model.update(timestamp, target(
            100 + 0.1 * timestamp, 200 - 0.05 * timestamp,
            label=label, track_id=track_id, identity_id=identity_id,
        ), (1000, 800))
    return result


def test_initial_output_has_json_safe_explicit_advisory_contract():
    model = motion_model()
    result = model.update(0, None, (1000, 800))
    assert result == {
        "status": "unavailable",
        "reason": "no_selected_target",
        "center_px": None,
        "velocity_px_s": None,
        "speed_px_s": None,
        "spread_px": None,
        "age_ms": None,
        "track_id": None,
        "identity_id": None,
        "label": None,
        "model": "constant_velocity_kalman",
        "coordinate_system": "source_image_pixels",
        "prediction_horizon_ms": 500,
        "physical_speed_m_s": None,
        "control_eligible": False,
    }
    json.dumps(result, allow_nan=False)


def test_three_actual_observations_publish_signed_velocity_in_source_seconds():
    model = motion_model()
    for timestamp in (10, 70):
        result = model.update(timestamp, target(
            100 + timestamp * 0.12, 200 - timestamp * 0.08,
        ), (1000, 800))
        assert result["status"] == "warming_up"
        assert result["velocity_px_s"] is None
        assert result["speed_px_s"] is None
    result = model.update(310, target(137.2, 175.2), (1000, 800))
    assert result["status"] == "observed"
    assert result["center_px"] == [137.2, 175.2]
    assert result["velocity_px_s"] == pytest.approx([120, -80], abs=0.1)
    assert result["speed_px_s"] == pytest.approx(math.hypot(120, 80), abs=0.1)
    assert result["age_ms"] == 0
    assert result["track_id"] == 7
    assert result["identity_id"] is None
    assert all(value > 0 for value in result["spread_px"])
    json.dumps(result, allow_nan=False)


def test_missing_ball_predicts_from_source_time_with_growing_model_spread():
    model = motion_model()
    observed = warm(model)
    predicted = model.update(350, None, (1000, 800))
    assert predicted["status"] == "predicted"
    assert predicted["reason"] == "short_gap_prediction"
    assert predicted["center_px"] == pytest.approx([135, 182.5], abs=0.1)
    assert predicted["velocity_px_s"] == pytest.approx([100, -50], abs=0.1)
    assert predicted["age_ms"] == 150
    assert predicted["track_id"] == 7
    assert predicted["physical_speed_m_s"] is None
    assert predicted["control_eligible"] is False
    assert all(a > b for a, b in zip(predicted["spread_px"], observed["spread_px"]))
    final_prediction = model.update(700, None, (1000, 800))
    assert final_prediction["status"] == "predicted"
    assert final_prediction["age_ms"] == 500
    expired = model.update(701, None, (1000, 800))
    assert expired["status"] == "expired"
    assert expired["reason"] == "observation_gap_exceeded"
    assert expired["age_ms"] == 501
    for field in ("center_px", "velocity_px_s", "speed_px_s", "spread_px"):
        assert expired[field] is None
    assert model.update(900, None, (1000, 800))["status"] == "expired"


def test_logical_ball_id_preserves_motion_across_track_changes_and_missing_ids():
    model = motion_model()
    for i, track_id in enumerate((5, 12, None, 99)):
        selected = {**target(100+10*i, 200, track_id=track_id), "logical_target_id":"B1"}
        result = model.update(i*100, selected, (1000, 800))
    assert result["status"] == "observed"
    assert result["velocity_px_s"] == pytest.approx([100, 0], abs=.1)
    assert result["track_id"] == 99 and result["logical_target_id"] == "B1"
    predicted = model.update(400, None, (1000, 800))
    assert predicted["status"] == "predicted" and predicted["logical_target_id"] == "B1"
    returned = model.update(500, {**target(150, 200, track_id=123), "logical_target_id":"B1"}, (1000, 800))
    assert returned["status"] == "observed" and returned["track_id"] == 123
    changed = model.update(600, {**target(160, 200, track_id=123), "logical_target_id":"B2"}, (1000, 800))
    assert changed["status"] == "warming_up" and changed["reason"] == "target_changed"


@pytest.mark.parametrize("logical", [True, 3, "", " ", "B"*101])
def test_invalid_logical_target_does_not_keep_stale_velocity(logical):
    model = motion_model()
    warm(model)
    with pytest.raises(ValueError, match="Logical target"):
        model.update(300, {**target(), "logical_target_id":logical}, (1000, 800))
    assert model.update(400, None, (1000, 800))["velocity_px_s"] is None


def test_missing_frames_do_not_count_toward_three_actual_observations():
    model = motion_model()
    model.update(0, target(), (1000, 800))
    for timestamp in (10, 50, 100):
        result = model.update(timestamp, None, (1000, 800))
        assert result["status"] == "unavailable"
        assert result["reason"] == "insufficient_observations"
        assert result["center_px"] is None
        assert result["velocity_px_s"] is None
    assert model.update(200, target(120, 190), (1000, 800))["status"] == "warming_up"
    assert model.update(300, target(130, 185), (1000, 800))["status"] == "observed"


def test_non_ball_velocity_is_measured_but_never_predicted():
    model = motion_model()
    assert warm(model, label="face")["status"] == "observed"
    missing = model.update(250, None, (1000, 800))
    assert missing["status"] == "unavailable"
    assert missing["reason"] == "prediction_requires_sports_ball"
    assert missing["age_ms"] == 50
    assert missing["center_px"] is None
    assert missing["velocity_px_s"] is None


def test_prediction_stops_at_source_frame_boundary_until_new_observation():
    model = motion_model()
    for timestamp in (0, 100, 200):
        model.update(timestamp, target(965 + timestamp * .1, 200), (1000, 800))
    assert model.update(300, None, (1000, 800))["status"] == "predicted"
    outside = model.update(400, None, (1000, 800))
    assert outside["status"] == "expired"
    assert outside["reason"] == "predicted_center_outside_frame"
    assert outside["center_px"] is None
    assert outside["velocity_px_s"] is None
    assert model.update(450, None, (1000, 800))["status"] == "expired"


def test_returning_track_after_long_gap_restarts_warmup():
    model = motion_model()
    warm(model)
    restarted = model.update(701, target(170, 165), (1000, 800))
    assert restarted["status"] == "warming_up"
    assert restarted["reason"] == "observation_gap_exceeded"
    assert restarted["velocity_px_s"] is None
    assert model.update(800, target(180, 160), (1000, 800))["status"] == "warming_up"


def test_custom_prediction_horizon_can_only_shorten_the_500_ms_limit():
    model = motion_model(prediction_horizon_ms=100)
    warm(model)
    assert model.update(300, None, (1000, 800))["status"] == "predicted"
    expired = model.update(301, None, (1000, 800))
    assert expired["status"] == "expired"
    assert expired["prediction_horizon_ms"] == 100
    for value in (0, -1, 501, True, float("nan")):
        with pytest.raises(ValueError):
            motion_model(prediction_horizon_ms=value)


@pytest.mark.parametrize("replacement", [
    target(track_id=8),
    target(identity_id=2),
    target(label="face"),
])
def test_changed_selected_target_starts_fresh_instead_of_associating(replacement):
    model = motion_model()
    warm(model)
    result = model.update(300, replacement, (1000, 800))
    assert result["status"] == "warming_up"
    assert result["reason"] == "target_changed"
    assert result["velocity_px_s"] is None
    assert result["track_id"] == replacement["track_id"]
    assert result["identity_id"] == replacement["identity_id"]
    assert result["label"] == replacement["label"]


def test_existing_identity_can_continue_across_a_short_track_id_change():
    model = motion_model()
    warm(model, identity_id=3)
    result = model.update(300, target(130, 185, track_id=91, identity_id=3), (1000, 800))
    assert result["status"] == "observed"
    assert result["velocity_px_s"] == pytest.approx([100, -50], abs=.1)
    assert result["track_id"] == 91
    assert result["identity_id"] == 3
    replaced = model.update(400, target(140, 180, track_id=91, identity_id=4), (1000, 800))
    assert replaced["status"] == "warming_up"


def test_duplicate_timestamps_do_not_add_samples_or_change_an_existing_result():
    model = motion_model()
    first = model.update(0, target(), (1000, 800))
    for _ in range(5):
        assert model.update(0, target(110, 210), (1000, 800)) == first
    assert model.update(100, target(110, 195), (1000, 800))["status"] == "warming_up"
    observed = model.update(200, target(120, 190), (1000, 800))
    assert observed["status"] == "observed"
    assert model.update(200, None, (1000, 800)) == observed
    replacement = model.update(200, target(track_id=99), (1000, 800))
    assert replacement["status"] == "warming_up"
    assert replacement["reason"] == "target_changed"
    assert replacement["track_id"] == 99


def test_backward_timestamp_resets_history_and_accepts_a_new_timeline():
    model = motion_model()
    warm(model)
    restarted = model.update(50, target(105, 197.5), (1000, 800))
    assert restarted["status"] == "warming_up"
    assert restarted["reason"] == "timestamp_reversed"
    assert restarted["velocity_px_s"] is None
    assert model.update(100, target(110, 195), (1000, 800))["status"] == "warming_up"
    assert model.update(150, target(115, 192.5), (1000, 800))["status"] == "observed"


def test_changed_source_geometry_resets_even_at_the_same_timestamp():
    model = motion_model()
    warm(model)
    restarted = model.update(200, target(240, 380), (2000, 1600))
    assert restarted["status"] == "warming_up"
    assert restarted["reason"] == "frame_size_changed"
    assert restarted["velocity_px_s"] is None
    empty = model.update(300, None, (1000, 800))
    assert empty["status"] == "unavailable"
    assert empty["reason"] == "frame_size_changed"
    assert empty["track_id"] is None


def test_explicit_reset_discards_the_previous_target_and_velocity():
    model = motion_model()
    warm(model)
    model.reset()
    cleared = model.update(300, None, (1000, 800))
    assert cleared["status"] == "unavailable"
    assert cleared["track_id"] is None
    assert cleared["center_px"] is None
    assert model.update(400, target(), (1000, 800))["status"] == "warming_up"


def test_model_settings_are_json_safe_reproducible_and_detached():
    model = motion_model()
    settings = model.metadata
    assert settings["model"] == "constant_velocity_kalman"
    assert settings["prediction_horizon_ms"] == 500
    assert settings["min_observations"] == 3
    assert settings["measurement_std_px"] == 2
    assert settings["acceleration_std_px_s2"] == 20
    assert settings["initial_velocity_std_px_s"] == 1000
    assert settings["coordinate_system"] == "source_image_pixels"
    json.dumps(settings, allow_nan=False)
    settings["min_observations"] = 1
    assert model.metadata["min_observations"] == 3


@pytest.mark.parametrize("timestamp", [True, False, -1, float("nan"), float("inf"), "100", None])
def test_invalid_timestamp_raises_and_discards_stale_motion(timestamp):
    model = motion_model()
    warm(model)
    with pytest.raises(ValueError):
        model.update(timestamp, target(), (1000, 800))
    cleared = model.update(300, None, (1000, 800))
    assert cleared["status"] == "unavailable"
    assert cleared["track_id"] is None
    assert cleared["velocity_px_s"] is None


@pytest.mark.parametrize("frame_size", [
    (0, 800), (-1, 800), (True, 800), (1000, float("nan")),
    (1000.5, 800), (1000,), None, (10 ** 400, 800),
])
def test_invalid_geometry_raises_and_discards_stale_motion(frame_size):
    model = motion_model()
    warm(model)
    with pytest.raises(ValueError):
        model.update(300, target(), frame_size)
    assert model.update(400, None, (1000, 800))["status"] == "unavailable"


@pytest.mark.parametrize("updates", [
    {"center_px": [float("nan"), 200]},
    {"center_px": [100, float("inf")]},
    {"center_px": [True, 200]},
    {"center_px": [100]},
    {"center_px": None},
    {"center_px": [1000, 200]},
    {"center_px": [-1, 200]},
    {"bbox": [0, 0, float("inf"), 10]},
    {"bbox": [0, 0, -10, 10]},
    {"label": None},
    {"track_id": True},
    {"identity_id": float("nan")},
    {"confidence": float("nan")},
])
def test_invalid_observation_raises_and_discards_stale_motion(updates):
    model = motion_model()
    warm(model)
    invalid = {**target(), **updates}
    with pytest.raises(ValueError):
        model.update(300, invalid, (1000, 800))
    assert model.update(400, None, (1000, 800))["status"] == "unavailable"


def test_unassociated_selection_cannot_reuse_the_previous_track_history():
    model = motion_model()
    warm(model)
    result = model.update(300, target(track_id=None), (1000, 800))
    assert result["status"] == "unavailable"
    assert result["reason"] == "missing_target_identity"
    assert result["center_px"] is None
    assert result["velocity_px_s"] is None
    assert model.update(400, target(140, 180), (1000, 800))["status"] == "warming_up"


def test_observations_without_track_id_can_use_an_explicit_identity():
    model = motion_model()
    result = warm(model, track_id=None, identity_id=8)
    assert result["status"] == "observed"
    assert result["identity_id"] == 8
    assert result["track_id"] is None


def test_results_do_not_retain_mutable_caller_objects():
    model = motion_model()
    selected = target()
    original = model.update(0, selected, (1000, 800))
    selected["track_id"] = 99
    selected["center_px"][0] = 700
    original["center_px"][0] = 800
    snapshot = model.update(0, target(), (1000, 800))
    assert snapshot["track_id"] == 7
    assert snapshot["center_px"] == [100, 200]
    snapshot["center_px"][0] = 900
    assert model.update(0, target(), (1000, 800))["center_px"] == [100, 200]


def test_stationary_target_and_fractional_video_times_remain_finite():
    model = motion_model()
    for timestamp in (0.25, 40.75, 150.5):
        result = model.update(timestamp, target(), (1000, 800))
        json.dumps(result, allow_nan=False)
    assert result["status"] == "observed"
    assert result["velocity_px_s"] == [0, 0]
    assert result["speed_px_s"] == 0
    predicted = model.update(175.5, None, (1000, 800))
    assert predicted["age_ms"] == 25
    assert predicted["center_px"] == [100, 200]
    json.dumps(predicted, allow_nan=False)


def test_noise_settings_scale_with_source_geometry_and_report_resolved_assumptions():
    for scale in (1, 4):
        model = motion_model()
        for timestamp in (0, 100, 300):
            result = model.update(timestamp, target(
                (100 + timestamp * .1) * scale,
                (200 - timestamp * .05) * scale,
            ), (1000 * scale, 800 * scale))
        assert result["velocity_px_s"] == pytest.approx([100 * scale, -50 * scale], abs=.1)
        settings = model.metadata
        diagonal = math.hypot(1000 * scale, 800 * scale)
        assert settings["measurement_std_px"] == pytest.approx(max(2, diagonal * .002))
        assert settings["acceleration_std_px_s2"] == pytest.approx(max(20, diagonal * .5))
        assert settings["initial_velocity_std_px_s"] == pytest.approx(max(1000, diagonal))
        assert settings["frame_size"] == [1000 * scale, 800 * scale]
        assert settings["noise_assumptions_calibrated"] is False
        json.dumps(settings, allow_nan=False)


def test_clear_same_id_position_jump_restarts_velocity_as_an_unvalidated_heuristic():
    model = motion_model()
    warm(model)
    jumped = model.update(300, target(900, 700), (1000, 800))
    assert jumped["status"] == "warming_up"
    assert jumped["reason"] == "measurement_jump"
    assert jumped["center_px"] == [900, 700]
    assert jumped["velocity_px_s"] is None
    assert jumped["track_id"] == 7
    settings = model.metadata["jump_reset"]
    assert settings["frame_diagonal_fraction"] == .25
    assert settings["innovation_std_multiplier"] == 8
    assert settings["calibrated"] is False
    assert model.update(400, target(890, 695), (1000, 800))["status"] == "warming_up"
    assert model.update(500, target(880, 690), (1000, 800))["velocity_px_s"] == pytest.approx([-100, -50])


def test_prediction_refresh_frequency_cannot_change_later_prediction_or_filter_update():
    direct = motion_model()
    refreshed = motion_model()
    warm(direct)
    warm(refreshed)
    for timestamp in (250, 300, 450, 500):
        refreshed.update(timestamp, None, (1000, 800))
    expected = direct.update(600, None, (1000, 800))
    actual = refreshed.update(600, None, (1000, 800))
    assert actual == expected
    next_target = target(160, 170)
    assert refreshed.update(650, next_target, (1000, 800)) == direct.update(650, next_target, (1000, 800))


def test_numerically_unusable_time_span_raises_without_nonfinite_output_or_stale_state():
    model = motion_model()
    model.update(0, target(), (1000, 800))
    with pytest.raises(ValueError):
        model.update(1e-300, target(101, 200), (1000, 800))
    cleared = model.update(300, None, (1000, 800))
    assert cleared["status"] == "unavailable"
    json.dumps(cleared, allow_nan=False)


@pytest.mark.parametrize("value", [10 ** 400, None, "100"])
def test_invalid_prediction_horizon_consistently_raises_value_error(value):
    with pytest.raises(ValueError):
        motion_model(prediction_horizon_ms=value)
