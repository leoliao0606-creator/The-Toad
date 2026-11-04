import pytest

from toad_vision.selection import TargetSelector, SingleBallSelector, create_selector, is_selected_detection
from toad_vision.types import Detection


def detection(track_id, bbox=(10, 10, 30, 30)):
    return Detection(bbox, 0.9, "face", track_id)


def test_auto_acquires_only_unique_target_and_never_switches():
    selector = TargetSelector()
    assert selector.select([]).state == "waiting"
    assert selector.select([detection(1), detection(2)]).state == "ambiguous"
    assert selector.select([detection(1)]).detection.track_id == 1
    assert selector.select([detection(2)]).state == "lost"
    assert selector.select([detection(2)]).detection is None
    assert selector.select([detection(1), detection(2)]).detection.track_id == 1


def test_explicit_id_waits_for_selected_target():
    selector = TargetSelector(track_id=7)
    assert selector.select([detection(1)]).state == "waiting"
    assert selector.select([detection(7), detection(1)]).state == "tracking"
    assert selector.select([]).state == "lost"
    assert selector.select([detection(8)]).detection is None
    assert selector.select([detection(7)]).state == "tracking"


def test_point_selection_requires_unique_containing_box_then_latches():
    selector = TargetSelector(point=(20, 20))
    assert selector.select([detection(1), detection(2)]).state == "ambiguous"
    assert selector.select([detection(2, (40, 40, 60, 60))]).state == "waiting"
    assert selector.select([detection(1)]).detection.track_id == 1
    assert selector.select([detection(1, (100, 100, 120, 120))]).state == "tracking"


def test_unassociated_detection_cannot_be_selected():
    assert TargetSelector().select([detection(None)]).detection is None


def test_selected_identity_reacquires_a_different_short_track():
    selector = TargetSelector(point=(20, 20))
    first = Detection((10, 10, 30, 30), .9, "face", 1, identity_id=7)
    assert selector.select([first]).state == "tracking"
    assert selector.selected_identity_id == 7
    assert selector.select([]).state == "lost"
    returned = Detection((100, 100, 120, 120), .9, "face", 19, identity_id=7)
    assert selector.select([returned]).detection == returned


def test_missing_or_changed_appearance_identity_does_not_reuse_a_short_track():
    selector = TargetSelector(track_id=1)
    first = Detection((10, 10, 30, 30), .9, "face", 1, identity_id=7)
    selector.select([first])
    for identity in [None, 8]:
        output = selector.select([Detection(first.bbox, .9, "face", 1, identity_id=identity)])
        assert output.state == "lost" and output.detection is None


def test_duplicate_identity_hypotheses_are_ambiguous_after_selection():
    selector = TargetSelector()
    first = Detection((10, 10, 30, 30), .9, "face", 1, identity_id=7)
    selector.select([first])
    duplicate = Detection((100, 100, 120, 120), .9, "face", 2, identity_id=7)
    assert selector.select([first, duplicate]).detection is None


@pytest.mark.parametrize("kwargs", [
    {"point": (float("nan"), 1)}, {"point": (-1, 2)},
    {"track_id": -1}, {"track_id": 1, "point": (1, 1)},
])
def test_invalid_selection_configuration_is_rejected(kwargs):
    with pytest.raises(ValueError):
        TargetSelector(**kwargs)


def ball(track_id, score=.9, bbox=(10, 10, 30, 30)):
    return Detection(bbox, score, "sports ball", track_id)


def test_single_ball_reacquires_new_tracks_and_untracked_observations():
    selector = SingleBallSelector()
    assert selector.select([]).state == "waiting"
    assert selector.select([ball(5, .49)]).state == "waiting"
    first = selector.select([ball(5, .5)])
    assert first.detection.logical_target_id == "B1"
    assert first.detection.track_id == 5
    assert selector.select([]).state == "lost"
    for track_id in (12, None, 39):
        result = selector.select([ball(track_id, .6)])
        assert result.state == "tracking"
        assert result.detection.logical_target_id == "B1"
        assert result.detection.track_id == track_id


@pytest.mark.parametrize("score", [.69, float("nan"), float("inf"), True, -1, 1.01])
def test_single_ball_rejects_low_or_invalid_scores_even_on_previous_track(score):
    selector = SingleBallSelector(.7)
    selector.select([ball(5)])
    result = selector.select([ball(5, score), Detection((10, 10, 30, 30), .99, "face", 12)])
    assert result.state == "lost" and result.detection is None
    assert selector.select([ball(12, .7)]).detection.logical_target_id == "B1"


def test_single_ball_chooses_highest_score_and_only_initial_click_is_spatially_gated():
    selector = SingleBallSelector(.7, point=(20, 20))
    outside = ball(8, .95, (50, 50, 70, 70))
    assert selector.select([outside]).detection is None
    assert selector.select([outside, ball(5, .75)]).detection.track_id == 5
    assert selector.select([outside, ball(5, .75)]).detection.track_id == 8
    assert selector.select([ball(9, .95), outside]).detection.track_id == 8
    assert selector.metadata["identity_basis"] == "operator_single_ball_assumption"
    assert selector.metadata["identity_verified"] is False


@pytest.mark.parametrize("policy", [None, "single_ball", {"mode":"invalid"},
    {"mode":"single_ball", "min_confidence":True}, {"mode":"single_ball", "min_confidence":-.1},
    {"mode":"single_ball", "min_confidence":1.1}, {"mode":"single_ball", "min_confidence":"0.7"},
    {"mode":"single_ball", "min_confidence":float("nan")}])
def test_invalid_single_ball_policy_is_rejected(policy):
    with pytest.raises(ValueError):
        create_selector({"backend":"yolo", "classes":[32], "target_selection":policy})


def test_policy_is_ball_only_and_explicit_requested_track_keeps_strict_semantics():
    policy = {"mode":"single_ball", "min_confidence":.7}
    with pytest.raises(ValueError, match="sports-ball-only"):
        create_selector({"backend":"yolo", "classes":[0], "target_selection":policy})
    selector = create_selector({"backend":"yolo", "classes":[32], "target_selection":policy}, track_id=5)
    selector.select([ball(5)])
    assert selector.select([ball(12)]).detection is None


def test_selection_highlight_distinguishes_untracked_candidates():
    a = {"track_id":None, "label":"sports ball", "bbox":[10, 10, 30, 30]}
    b = {**a, "bbox":[50, 50, 70, 70]}
    assert is_selected_detection(a, {**a, "logical_target_id":"B1"})
    assert not is_selected_detection(b, a)
