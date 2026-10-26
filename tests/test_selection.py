import pytest

from toad_vision.selection import TargetSelector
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
