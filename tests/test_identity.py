import numpy as np
import pytest

from toad_vision.identity import AppearanceGallery
from toad_vision.types import Detection


def face(track_id):
    return Detection((10, 10, 40, 40), .9, "face", track_id)


def test_identity_survives_missing_observations_and_a_new_track_id():
    gallery = AppearanceGallery()
    first = gallery.update([face(1)], [[1., 0.]], timestamp_ms=0)[0]
    assert first.identity_id == 1
    assert gallery.update([], [], timestamp_ms=1000) == []
    returned = gallery.update([face(19)], [[.99, .01]], timestamp_ms=2000)[0]
    assert returned.track_id == 19
    assert returned.identity_id == first.identity_id


def test_different_appearance_creates_a_separate_identity():
    gallery = AppearanceGallery()
    first = gallery.update([face(1)], [[1., 0.]], timestamp_ms=0)[0]
    other = gallery.update([face(2)], [[0., 1.]], timestamp_ms=1)[0]
    assert other.identity_id != first.identity_id


def test_similarity_ambiguity_emits_no_identity():
    gallery = AppearanceGallery(similarity_threshold=.55, ambiguity_margin=.08)
    gallery.update([face(1), face(2)], [[1., 0.], [0., 1.]], timestamp_ms=0)
    uncertain = gallery.update([face(8)], [[1., 1.]], timestamp_ms=1)[0]
    assert uncertain.identity_id is None
    assert gallery.identity_count == 2


def test_simultaneous_contenders_cannot_claim_one_identity():
    gallery = AppearanceGallery()
    gallery.update([face(1)], [[1., 0.]], timestamp_ms=0)
    output = gallery.update([face(8), face(9)], [[1., 0.], [1., 0.]], timestamp_ms=1)
    assert [item.identity_id for item in output] == [None, None]
    assert gallery.identity_count == 1


def test_appearance_is_revalidated_when_a_short_track_is_reused():
    gallery = AppearanceGallery()
    initial = gallery.update([face(1)], [[1., 0.]], timestamp_ms=0)[0]
    changed_person = gallery.update([face(1)], [[0., 1.]], timestamp_ms=1)[0]
    assert changed_person.identity_id != initial.identity_id


@pytest.mark.parametrize("feature", [None, [0., 0.], [float("nan"), 1.], [], [float("inf"), 0.]])
def test_invalid_features_do_not_create_or_preserve_identity(feature):
    gallery = AppearanceGallery()
    output = gallery.update([face(1)], [feature], timestamp_ms=0)[0]
    assert output.identity_id is None
    assert gallery.identity_count == 0


def test_gallery_is_bounded_and_expired_ids_are_not_reused():
    gallery = AppearanceGallery(max_identities=2, max_age_ms=100)
    first = gallery.update([face(1)], [[1., 0., 0.]], timestamp_ms=0)[0]
    second = gallery.update([face(2)], [[0., 1., 0.]], timestamp_ms=1)[0]
    third = gallery.update([face(3)], [[0., 0., 1.]], timestamp_ms=2)[0]
    assert gallery.identity_count == 2
    assert len({first.identity_id, second.identity_id, third.identity_id}) == 3
    returned = gallery.update([face(9)], [[1., 0., 0.]], timestamp_ms=200)[0]
    assert returned.identity_id > third.identity_id
    assert gallery.identity_count == 1


def test_dimension_mismatch_is_unidentified_and_timestamps_are_validated():
    gallery = AppearanceGallery()
    gallery.update([face(1)], [np.array([[1., 0.]])], timestamp_ms=0)
    assert gallery.update([face(2)], [[1., 0., 0.]], timestamp_ms=1)[0].identity_id is None
    with pytest.raises(ValueError, match="timestamp"):
        gallery.update([], [], timestamp_ms=1)
    with pytest.raises(ValueError, match="length"):
        gallery.update([face(1)], [], timestamp_ms=2)


@pytest.mark.parametrize("kwargs", [
    {"similarity_threshold": -1}, {"similarity_threshold": 1.1},
    {"ambiguity_margin": -1}, {"max_identities": 0}, {"max_age_ms": 0},
])
def test_invalid_gallery_configuration_is_rejected(kwargs):
    with pytest.raises(ValueError):
        AppearanceGallery(**kwargs)
