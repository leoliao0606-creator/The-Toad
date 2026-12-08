"""Between-detection ball tracking: template tracker, absorbed detections and the --track-between loop."""
import ast
import importlib.util
import json
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'deploy/jetson_nano'))
from ball_tracker import TemplateTracker  # noqa: E402

spec = importlib.util.spec_from_file_location('nano_realtime_tracker_test', ROOT / 'deploy/jetson_nano/realtime.py')
realtime = importlib.util.module_from_spec(spec)
spec.loader.exec_module(realtime)

RNG = np.random.RandomState(5)
BACKGROUND = cv2.GaussianBlur((RNG.rand(360, 640, 3) * 255).astype(np.uint8), (0, 0), 3)
TEXTURE = cv2.GaussianBlur((RNG.rand(200, 200, 3) * 255).astype(np.uint8), (0, 0), 3)


def ball_frame(cx, cy, radius=40, angle=0., dot=True):
    """Textured, spinning orange ball on a textured background; a white dot marks the centre."""
    frame = BACKGROUND.copy()
    rotated = cv2.warpAffine(TEXTURE, cv2.getRotationMatrix2D((100, 100), angle, 1.), (200, 200))
    patch = cv2.resize(rotated, (2 * radius, 2 * radius)).astype(int)
    patch[:, :, 2] = np.clip(patch[:, :, 2] + 120, 0, 255)
    mask = np.zeros((2 * radius, 2 * radius), np.uint8)
    cv2.circle(mask, (radius, radius), radius, 255, -1)
    x0, y0 = int(round(cx)) - radius, int(round(cy)) - radius
    region = frame[y0:y0 + 2 * radius, x0:x0 + 2 * radius]
    region[mask > 0] = patch.astype(np.uint8)[mask > 0]
    if dot:
        cv2.circle(frame, (int(round(cx)), int(round(cy))), 2, (255, 255, 255), -1)
    return frame


def path(index):
    return 320. + 120. * np.sin(index / 12.), 180. + 40. * np.sin(index / 7.)


def box(cx, cy, radius=40):
    return [cx - radius, cy - radius, cx + radius, cy + radius]


def test_tracks_a_spinning_moving_ball_between_detections():
    tracker = TemplateTracker(template_px=32)
    errors = []
    for index in range(60):
        cx, cy = path(index)
        frame = ball_frame(cx, cy, angle=8. * index)
        if index % 3 == 0:
            tracker.anchor(frame, box(cx, cy), index * 16.7)
            continue
        result = tracker.track(frame, index * 16.7)
        assert result['accepted'], result
        errors.append(np.hypot(result['center_px'][0] - cx, result['center_px'][1] - cy))
    assert np.median(errors) < 2. and max(errors) < 5.


def test_never_starts_without_a_detector_anchor_and_stops_when_it_is_old():
    tracker = TemplateTracker(max_age_ms=100., max_frames=50)
    assert tracker.track(ball_frame(*path(0)), 0.)['reason'] == 'not_anchored'
    tracker.anchor(ball_frame(*path(0)), box(*path(0)), 0.)
    assert tracker.track(ball_frame(*path(1)), 50.)['accepted']
    assert tracker.track(ball_frame(*path(2)), 150.)['reason'] == 'detector_anchor_too_old'


def test_rejects_a_frame_without_the_ball():
    tracker = TemplateTracker()
    tracker.anchor(ball_frame(*path(0)), box(*path(0)), 0.)
    result = tracker.track(BACKGROUND.copy(), 16.7)
    assert not result['accepted'] and result['reason'] in ('low_correlation', 'ambiguous_peak')


def test_detection_of_an_older_frame_shifts_the_newest_estimate():
    tracker = TemplateTracker()
    frames = [ball_frame(*path(i)) for i in range(5)]
    tracker.anchor(frames[0], box(*path(0)), 0.)
    for index in (1, 2, 3):
        assert tracker.track(frames[index], index * 16.7)['accepted']
    # The detector reports frame 1 five pixels to the right of where the tracker had it.
    estimate_1 = dict(tracker.history)[16.7]
    detected = box(estimate_1[0] + 5., estimate_1[1])
    correction = tracker.anchor(frames[1], detected, 16.7)
    assert correction == pytest.approx([5., 0.], abs=.6)
    assert tracker.frames_since_anchor == 2
    assert tracker.history[-1][0] == pytest.approx(3 * 16.7)


def test_flat_patches_and_bad_boxes_do_not_anchor():
    tracker = TemplateTracker()
    tracker.anchor(np.full((100, 100, 3), 90, np.uint8), [10, 10, 60, 60], 0.)
    assert not tracker.anchored
    tracker.anchor(ball_frame(*path(0)), [5, 5, 6, 6], 0.)
    assert not tracker.anchored


class SlowFakeEngine:
    """Detects the white dot (brightest pixel); each inference takes `delay` seconds like the GPU."""
    input_shape = (64, 128)
    delay = 0.

    def __init__(self, path, share=None):
        pass

    def infer(self, tensor):
        time.sleep(self.delay)
        height, width = self.input_shape
        anchors = sum((height // s) * (width // s) for s in (8, 16, 32))
        luminance = tensor[0].sum(axis=0)
        y, x = np.unravel_index(int(np.argmax(luminance)), luminance.shape)
        raw = np.zeros((1, 84, anchors), np.float32)
        raw[0, :4, 0] = [x + .5, y + .5, 14., 14.]
        raw[0, 4 + 32, 0] = .9
        return raw

    def infer_frame(self, frame, crop, tracker_image=True, tracker_shape=None):
        x1, y1, x2, y2 = crop
        region, tensor, transform = realtime.prepare_frame(frame[y1:y2, x1:x2], self.input_shape)
        image = realtime.fit_frame(frame, tracker_shape or self.input_shape) if tracker_image else None
        return self.infer(tensor), image, (region.shape[1], region.shape[0]), transform

    def close(self):
        pass


def processor(pipeline=False):
    realtime.load_sibling('desktop_processor').alias_nano_desktop()
    return realtime.Processor('fake.engine', str(ROOT / 'deploy/jetson_nano/bytetrack_realtime.json'),
                              pipeline=pipeline, gpu_preprocess=True, engine_factory=SlowFakeEngine,
                              ball_tracker=TemplateTracker(template_px=32))


def test_processor_tracker_rows_and_absorbed_detection():
    p = processor()
    try:
        frames = [ball_frame(*path(i), angle=5. * i) for i in range(6)]
        first, _ = p.process(frames[0], 0.)
        assert first['observation_source'] == 'detector' and first['target_found']
        assert first['detector_update']['found'] and first['detector_update']['absorbed'] is False
        job = p.prepare(frames[1], 16.7)        # detector starts on frame 1 ...
        rows = [p.track(frames[i], 16.7 * i)[0] for i in (1, 2, 3)]  # ... while frames 1-3 are tracked
        for index, row in zip((1, 2, 3), rows):
            assert row['observation_source'] == 'tracker' and row['selected']['logical_target_id'] == 'B1'
            assert row['detector_diagnostics']['model_observations'] == []
            assert row['angular_motion']['timestamp_ms'] == row['timestamp_ms'] == pytest.approx(16.7 * index)
            # The fake detector's box is quantised to engine pixels (5.6 source px); the tracker follows it.
            assert np.hypot(*np.subtract(row['selected']['center_px'], path(index))) < 8.
        late, image = p.finish(job, *p.infer_now(job))
        assert late['absorbed'] is True and image is not None
        assert late['detector_update']['absorbed'] and late['detector_update']['correction_px'] is not None
        after = p.track(frames[4], 16.7 * 4)[0]
        assert after['detector_update']['timestamp_ms'] == pytest.approx(16.7)   # reported once, here
        assert p.track(frames[5], 16.7 * 5)[0]['detector_update'] is None
        assert p.track(frames[5], 16.7 * 5) is None                              # never the same time twice
    finally:
        p.close()


def test_processor_lost_ball_stops_tracking():
    p = processor()
    try:
        p.process(ball_frame(*path(0)), 0.)
        empty = BACKGROUND.copy()
        empty[:] = 30          # no bright dot: the fake detector still fires, so blank its score
        SlowFakeEngine_infer = SlowFakeEngine.infer
        SlowFakeEngine.infer = lambda self, tensor: np.zeros_like(SlowFakeEngine_infer(self, tensor))
        try:
            row, _ = p.process(empty, 16.7)
        finally:
            SlowFakeEngine.infer = SlowFakeEngine_infer
        assert row['target_found'] is False and not p.ball_tracker.anchored
        assert p.track(ball_frame(*path(2)), 33.4) is None
    finally:
        p.close()


def test_track_between_live_loop_emits_increasing_frames_at_the_camera_rate(monkeypatch, tmp_path):
    frames = [ball_frame(*path(i), angle=4. * i) for i in range(40)]

    class Capture:
        def __init__(self, *args):
            self.count, self.lock = 0, threading.Lock()
        def isOpened(self):
            return True
        def read(self):
            time.sleep(.012)
            with self.lock:
                self.count += 1
                return (True, frames[self.count - 1].copy()) if self.count <= len(frames) else (False, None)
        def get(self, prop):
            return 0.
        def release(self):
            pass

    SlowFakeEngine.delay = .04
    engine = tmp_path / 'fake.engine'
    engine.write_bytes(b'engine')
    records = tmp_path / 'live.jsonl'
    real = realtime.Processor
    realtime.load_sibling('desktop_processor').alias_nano_desktop()
    monkeypatch.setattr(realtime, 'Processor', lambda *a, **k: real(*a, engine_factory=SlowFakeEngine, **k))
    monkeypatch.setattr(realtime.cv2, 'VideoCapture', Capture)
    monkeypatch.setattr(sys, 'argv', ['realtime.py', '--engine', str(engine), '--tracker-config',
        str(ROOT / 'deploy/jetson_nano/bytetrack_realtime.json'), '--pipeline', 'fake', '--port', '0',
        '--records', str(records), '--pipeline-inference', '--gpu-preprocess', '--track-between',
        '--track-template-px', '32', '--status-interval-s', '0'])
    previous = cv2.getNumThreads()
    try:
        realtime.main()
    finally:
        cv2.setNumThreads(previous)
        SlowFakeEngine.delay = 0.
    lines = [json.loads(line) for line in records.read_text().splitlines()]
    rows = [line for line in lines[1:] if line.get('type') != 'summary']
    sources = [row['observation_source'] for row in rows]
    assert sources.count('tracker') > sources.count('detector') > 0
    sequences = [row['sequence'] for row in rows]
    assert sequences == sorted(set(sequences))                     # one row per frame, in order
    times = [row['timestamp_ms'] for row in rows]
    assert times == sorted(times)
    updates = [row['detector_update'] for row in rows if row.get('detector_update')]
    assert any(update['absorbed'] for update in updates)
    tracker_rows = [row for row in rows if row['observation_source'] == 'tracker']
    assert np.median([row['timings_ms']['total'] for row in tracker_rows]) < 20.
    summary = lines[-1]
    assert summary['type'] == 'summary' and summary['ball_tracking'].get('tracked', 0) == len(tracker_rows)
    assert lines[0]['command_options']['track_between'] is True


def test_tracker_files_keep_python36_syntax():
    for name in ('ball_tracker.py', 'benchmark_ball_tracker.py', 'benchmark_crop_engine.py'):
        ast.parse((ROOT / 'deploy/jetson_nano' / name).read_text(), feature_version=(3, 6))


def test_crop_policy_follows_the_ball_and_rescans_the_full_frame():
    policy = realtime.CropPolicy(scale=2., full_scan_ms=750., max_gap_ms=200.)
    assert policy.choose(0., 640, 360)[1] == 'full_frame'
    policy.observe(0., (300., 150.), (60., 60.), (600., 0.))
    crop, mode = policy.choose(50., 640, 360)
    assert mode == 'tracked_crop' and crop[2] - crop[0] == crop[3] - crop[1] == 120
    assert (crop[0] + crop[2]) / 2. == pytest.approx(330., abs=1.)       # moved by velocity * 50 ms
    policy.observe(-10., (10., 10.), (60., 60.))                          # older estimate: ignored
    assert policy.center == (300., 150.)
    policy.observe(100., (630., 350.), (300., 300.))
    crop, _ = policy.choose(110., 640, 360)
    assert crop == (280, 0, 640, 360)                                     # clamped inside the frame
    assert policy.choose(320., 640, 360)[1] == 'full_frame'               # estimate too old
    policy.observe(330., (300., 150.), (60., 60.))
    assert policy.choose(340., 640, 360)[1] == 'tracked_crop'
    assert policy.choose(1080., 640, 360)[1] == 'full_frame'              # periodic full scan
    policy.observe(1090., (300., 150.), (60., 60.))
    policy.lose()
    assert policy.choose(1100., 640, 360)[1] == 'full_frame'


class CropFakeEngine(SlowFakeEngine):
    """Main engine 64x128; the crop engine (path containing 'crop') 64x64."""
    def __init__(self, path, share=None):
        self.input_shape = (64, 64) if 'crop' in path else (64, 128)
        self.share = share


@pytest.mark.parametrize('pipeline', [False, True])
def test_crop_engine_detects_inside_the_tracked_crop_in_source_coordinates(pipeline):
    realtime.load_sibling('desktop_processor').alias_nano_desktop()
    p = realtime.Processor('main.engine', str(ROOT / 'deploy/jetson_nano/bytetrack_realtime.json'),
                           pipeline=pipeline, gpu_preprocess=True, engine_factory=CropFakeEngine,
                           ball_tracker=TemplateTracker(template_px=32), crop_engine_path='crop.engine',
                           crop_scale=2.5, crop_full_scan_ms=750.)
    rows = []
    try:
        p.warmup()
        for index in range(8):
            frame = ball_frame(*path(index), angle=3. * index)
            if pipeline:
                job = p.prepare(frame, 40. * index)
                p.submit(job)
                row, _ = p.finish(job, *p.collect())
            else:
                row, _ = p.process(frame, 40. * index)
            rows.append(row)
    finally:
        p.close()
    engines = [row['detector_region']['engine'] for row in rows]
    assert engines[0] == 'main' and engines.count('crop') >= 5
    for index, row in enumerate(rows):
        assert row['target_found']
        # Restored from the crop to source pixels within the fake detector's quantisation (5 px).
        assert np.hypot(*np.subtract(row['selected']['center_px'], path(index))) < 8.
        if row['detector_region']['engine'] == 'crop':
            x1, y1, x2, y2 = row['detector_region']['bbox_source_px']
            previous = rows[index - 1]['selected']['bbox']
            side = 2.5 * max(previous[2] - previous[0], previous[3] - previous[1])
            assert x2 - x1 == y2 - y1 == pytest.approx(side, abs=1.) and row['input_shape'] == [64, 64]
            assert row['engine_name'] == 'crop.engine'


def test_crop_engine_requires_gpu_preprocessing():
    with pytest.raises(ValueError, match='crop engine'):
        realtime.Processor('main.engine', str(ROOT / 'deploy/jetson_nano/bytetrack_realtime.json'),
                           engine_factory=CropFakeEngine, crop_engine_path='crop.engine')
