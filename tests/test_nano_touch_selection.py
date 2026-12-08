"""Target selection across asynchronous preview and detector frames."""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'deploy/jetson_nano'))
from realtime import check_touch_capture
from touch_selection import TouchSelection
from vision import COCO_CLASSES, decode_one2one


def detection(left, category=39):
    return {'bbox': [left, 30, left + 40, 90], 'class_id': category, 'label': str(category)}


IMAGE_SIZE = (260, 120)
ORANGE, BLUE = (30, 115, 230), (210, 85, 25)


def frame(*objects):
    image = np.full((IMAGE_SIZE[1], IMAGE_SIZE[0], 3), 55, dtype=np.uint8)
    for box, color in objects:
        x1, y1, x2, y2 = box['bbox']
        image[y1:y2, x1:x2] = color
        image[y1 + 8:y2 - 8:9, x1:x2] //= 2
    return image


def remember(selection, sequence, capture_s, *boxes, colors=(ORANGE, BLUE)):
    selection.remember({'sequence': sequence, 'capture_monotonic_s': capture_s,
                        'timestamp_ms': capture_s * 1000., 'touch_candidates': boxes,
                        'source_size': IMAGE_SIZE}, frame(*zip(boxes, colors)))


def test_touch_capture_accepts_5994_with_the_720p60_preset():
    check_touch_capture(dict(width=1280, height=720, fps=59.94, fourcc='MJPG', buffers=2),
                        (1280, 720), 60., 'MJPG', 2)


@pytest.mark.parametrize('mismatch', [dict(width=640), dict(fps=30.), dict(fourcc='YUYV'), dict(buffers=4)])
def test_touch_capture_rejects_settings_that_differ_from_the_preset(mismatch):
    reported = dict(width=1280, height=720, fps=60., fourcc='MJPG', buffers=2)
    reported.update(mismatch)
    with pytest.raises(RuntimeError, match='did not negotiate'):
        check_touch_capture(reported, (1280, 720), 60., 'MJPG', 2)


def test_generic_decode_keeps_multiple_categories_and_instances():
    output = np.zeros((1, 84, 3), dtype=np.float32)
    output[0, :4, :] = [[30, 60, 100], [50, 50, 50], [30, 30, 30], [40, 40, 40]]
    output[0, 4 + 32, 0] = .9
    output[0, 4 + 39, 1:] = [.8, .75]
    output[0, 4 + 41, 1] = .7
    boxes = decode_one2one(output, (1, 0, 0), 160, 90, confidence=.5, class_id=None)
    assert [d['label'] for d in boxes] == ['sports ball', 'bottle', 'bottle']
    assert len(decode_one2one(output, (1, 0, 0), 160, 90, confidence=.5)) == 1


def test_tap_follows_the_displayed_instance_and_never_outputs_a_missing_target():
    selection = TouchSelection(500.)
    remember(selection, 10, 1.0, detection(0), detection(120))
    remember(selection, 12, 1.1, detection(120), detection(12), colors=(BLUE, ORANGE))
    assert selection.choose(10, 0, 1.2)
    selected, other = detection(20), detection(120)
    target, state = selection.observe(1160., [selected, other], None, frame((selected, ORANGE), (other, BLUE)))
    assert state == 'tracking'
    assert target['bbox'][0] == 20
    assert selection.is_current(target)

    assert selection.observe(1200., [other], None, frame((other, BLUE))) == (None, 'searching')
    assert not selection.is_current(target)
    assert selection.snapshot()['logical_target_id'] == target['logical_target_id']
    assert selection.observe(1220., [other], None, frame((other, BLUE))) == (None, 'searching')
    selection.clear()
    remember(selection, 20, 1.22, detection(120))
    assert selection.choose(20, 0, 1.23)
    new, _ = selection.observe(1240., [other], None, frame((other, ORANGE)))
    assert new['logical_target_id'] != target['logical_target_id']


@pytest.mark.parametrize('category', range(len(COCO_CLASSES)), ids=COCO_CLASSES)
def test_same_object_returns_at_new_location_with_same_id(category):
    picker = TouchSelection(500.)
    initial, distractor, returning = [detection(x, category) for x in (10, 85, 190)]
    remember(picker, 10, 1., initial, distractor)
    assert picker.choose(10, 0, 1.06)
    original, _ = picker.observe(1100., [initial, distractor], None, frame((initial, ORANGE), (distractor, BLUE)))
    assert original is not None
    assert picker.observe(1160., [distractor], None, frame((distractor, BLUE))) == (None, 'searching')
    assert picker.observe(5000., [distractor], None, frame((distractor, BLUE))) == (None, 'searching')
    assert picker.observe(6000., [returning], None, frame((returning, ORANGE)), full_frame=False) == (None, 'searching')
    assert picker.observe(7000., [returning], None, frame((returning, ORANGE))) == (None, 'searching')
    selected, state = picker.observe(7080., [returning], None, frame((returning, ORANGE)))
    assert state == 'tracking'
    assert selected['logical_target_id'] == original['logical_target_id']
    assert selected['bbox'] == returning['bbox']


def test_one_miss_and_capture_stall_keep_the_selected_number():
    target = detection(10)
    image = frame((target, ORANGE))
    picker = TouchSelection(500.)
    remember(picker, 1, 1., target)
    assert picker.choose(1, 0, 1.04)
    initial, _ = picker.observe(1060., [target], None, image)
    assert picker.observe(1100., [], None, frame()) == (None, 'searching')
    assert picker.observe(1140., [target], None, image) == (None, 'searching')
    resumed, state = picker.observe(1180., [target], None, image)
    assert state == 'tracking' and resumed['logical_target_id'] == initial['logical_target_id']
    picker.suspend()
    assert picker.is_current(resumed) is False
    assert picker.snapshot()['logical_target_id'] == initial['logical_target_id']
    assert picker.observe(2000., [target], None, image) == (None, 'searching')
    resumed, _ = picker.observe(2040., [target], None, image)
    assert resumed['logical_target_id'] == initial['logical_target_id']


def test_identical_lookalikes_leave_reacquisition_pending_until_unique():
    target, other = detection(10), detection(150)
    picker = TouchSelection(500.)
    remember(picker, 1, 1., target)
    assert picker.choose(1, 0, 1.04)
    picker.observe(1060., [target], None, frame((target, ORANGE)))
    picker.observe(1100., [], None, frame())
    both = frame((target, ORANGE), (other, ORANGE))
    for time_ms in (1200., 1240., 1280.):
        assert picker.observe(time_ms, [target, other], None, both) == (None, 'searching')
    assert picker.observe(1300., [target], None, frame((target, ORANGE))) == (None, 'searching')
    assert picker.observe(1340., [], None, frame()) == (None, 'searching')
    assert picker.observe(1380., [target], None, frame((target, ORANGE))) == (None, 'searching')


def person_frame(*people):
    """Paint a narrow shirt inside a box whose other pixels can change independently."""
    image = frame(*[(box, surroundings) for box, _, surroundings in people])
    for box, shirt, _ in people:
        x1, y1, _, _ = box['bbox']
        image[y1 + 10:y1 + 36, x1 + 9:x1 + 31] = shirt
        image[y1 + 13:y1 + 35:4, x1 + 9:x1 + 31] //= 2
    return image


def test_person_returns_when_background_and_lower_box_change():
    initial, returning = detection(10, 0), detection(130, 0)
    picker = TouchSelection(500.)
    old_view = person_frame((initial, ORANGE, (35, 35, 35)))
    picker.remember({'sequence': 1, 'capture_monotonic_s': 1., 'timestamp_ms': 1000.,
                     'touch_candidates': [initial], 'source_size': IMAGE_SIZE}, old_view)
    assert picker.choose(1, 0, 1.04)
    first, _ = picker.observe(1060., [initial], None, old_view)
    picker.observe(1120., [], None, frame())
    new_view = person_frame((returning, ORANGE, (235, 235, 235)))
    assert picker.observe(2000., [returning], None, new_view) == (None, 'searching')
    selected, state = picker.observe(2060., [returning], None, new_view)
    assert state == 'tracking'
    assert selected['logical_target_id'] == first['logical_target_id']


def test_known_person_cannot_take_the_selected_number_at_its_old_location():
    initial, other = detection(10, 0), detection(130, 0)
    gray = (105, 105, 105)
    initial_view = person_frame((initial, ORANGE, gray), (other, BLUE, gray))
    picker = TouchSelection(500.)
    picker.remember({'sequence': 1, 'capture_monotonic_s': 1., 'timestamp_ms': 1000.,
                     'touch_candidates': [initial, other], 'source_size': IMAGE_SIZE}, initial_view)
    assert picker.choose(1, 0, 1.04)
    selected, state = picker.observe(1060., [initial, other], None, initial_view)
    assert state == 'tracking'
    new_view = person_frame((initial, BLUE, gray))
    assert picker.observe(1120., [initial], None, new_view) == (None, 'searching')
    assert not picker.is_current(selected)
    assert picker.snapshot()['logical_target_id'] == selected['logical_target_id']


def test_stale_wrong_class_and_ambiguous_taps_are_rejected():
    selection = TouchSelection(500.)
    remember(selection, 1, 1.0, detection(0))
    assert not selection.choose(1, 0, 1.51)
    remember(selection, 2, 1.1, detection(0, category=41))
    assert not selection.choose(1, 0, 1.2)

    selection.clear()
    remember(selection, 3, 2.0, detection(0), detection(30))
    remember(selection, 4, 2.1, detection(14))
    assert not selection.choose(3, 0, 2.2)
