"""GPU letterbox: OpenCV-equivalent resampling tables and identical Processor rows to the CPU path."""
import ast
import importlib.util
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'deploy/jetson_nano'))
import gpu_preprocess  # noqa: E402

spec = importlib.util.spec_from_file_location('nano_realtime_gpu_test', ROOT / 'deploy/jetson_nano/realtime.py')
realtime = importlib.util.module_from_spec(spec)
spec.loader.exec_module(realtime)


def smooth_image(width, height, seed=1):
    rng = np.random.RandomState(seed)
    return cv2.GaussianBlur((rng.rand(height, width, 3) * 255).astype(np.uint8), (0, 0), 2)


@pytest.mark.parametrize('source, out', [((1280, 720), (448, 252)), ((1920, 1080), (448, 252)),
                                         ((517, 301), (448, 261)), ((1000, 500), (256, 128))])
def test_reference_matches_opencv_area_resize_within_one_level(source, out):
    image = smooth_image(*source)
    expected = cv2.resize(image, out, interpolation=cv2.INTER_AREA)
    difference = np.abs(gpu_preprocess.reference_resize(image, out).astype(int) - expected.astype(int))
    assert difference.max() <= 1 and (difference > 0).mean() < .001


@pytest.mark.parametrize('source, out', [((1280, 720), (640, 360)), ((1920, 1080), (640, 360)),
                                         ((1920, 1080), (480, 270))])
def test_integer_scales_use_opencv_block_rounding_exactly(source, out):
    image = smooth_image(*source)
    assert gpu_preprocess.uses_area(source, out) == 2
    np.testing.assert_array_equal(gpu_preprocess.reference_resize(image, out),
                                  cv2.resize(image, out, interpolation=cv2.INTER_AREA))


def test_enlargement_stays_within_one_level_of_opencv():
    image = smooth_image(300, 200)
    assert gpu_preprocess.uses_area((300, 200), (448, 299)) == 0
    difference = gpu_preprocess.reference_resize(image, (448, 299)).astype(int) - \
        cv2.resize(image, (448, 299), interpolation=cv2.INTER_AREA).astype(int)
    assert np.abs(difference).max() <= 1


@pytest.mark.parametrize('ssize, dsize', [(1280, 448), (720, 252), (517, 448), (1919, 640)])
def test_area_weights_cover_each_destination_cell_once(ssize, dsize):
    index, weight = gpu_preprocess.axis_table(ssize, dsize, 1)
    totals = weight[:, 0] + (index[:, 1] - index[:, 0]) * weight[:, 1] + weight[:, 2]
    np.testing.assert_allclose(totals, 1., atol=2e-6)
    assert index.min() >= 0 and index.max() <= ssize - 1


def test_geometry_helpers_match_cpu_letterbox():
    for size in ((1280, 720), (1920, 1080), (300, 517), (640, 360)):
        frame = np.zeros((size[1], size[0], 3), np.uint8)
        image, _, transform = realtime.prepare_frame(frame, (256, 448))
        fitted = gpu_preprocess.fit_size(size[0], size[1], (256, 448))
        assert fitted == (image.shape[1], image.shape[0])
        assert (1.,) + gpu_preprocess.letterbox_offsets(fitted, (256, 448)) == transform


class FakeEngine:
    """Detects the brightest pixel of its input; infer_frame emulates the GPU kernel on the CPU."""
    input_shape = (64, 128)

    def __init__(self, path, share=None):
        self.letterboxed = []

    def infer(self, tensor):
        height, width = self.input_shape
        anchors = sum((height // s) * (width // s) for s in (8, 16, 32))
        luminance = tensor[0].sum(axis=0)
        y, x = np.unravel_index(int(np.argmax(luminance)), luminance.shape)
        raw = np.zeros((1, 84, anchors), np.float32)
        raw[0, :4, 0] = [x + .5, y + .5, 8., 8.]
        raw[0, 4 + 32, 0] = .9
        return raw

    def infer_frame(self, frame, crop, tracker_image=True, tracker_shape=None):
        x1, y1, x2, y2 = crop
        region, tensor, transform = realtime.prepare_frame(frame[y1:y2, x1:x2], self.input_shape)
        self.letterboxed.append(tuple(crop))
        image = realtime.fit_frame(frame, tracker_shape or self.input_shape) if tracker_image else None
        return self.infer(tensor), image, (region.shape[1], region.shape[0]), transform

    def close(self):
        pass


def moving_ball_frames(count=12):
    frames = []
    for index in range(count):
        frame = np.full((360, 640, 3), 40, np.uint8)
        cv2.circle(frame, (200 + 25 * index, 180 + 5 * index), 30, (60, 200, 250), -1)
        cv2.circle(frame, (200 + 25 * index, 180 + 5 * index), 3, (255, 255, 255), -1)
        frames.append(frame)
    return frames


def rows_for(gpu, pipeline, roi):
    desktop = realtime.load_sibling('desktop_processor')
    desktop.alias_nano_desktop()
    processor = realtime.Processor('fake.engine', str(ROOT / 'deploy/jetson_nano/bytetrack_realtime.json'),
                                   roi=roi, pipeline=pipeline, gpu_preprocess=gpu, engine_factory=FakeEngine)
    processor.warmup()
    rows = []
    try:
        for index, frame in enumerate(moving_ball_frames()):
            timestamp = 100. * index
            if pipeline:
                job = processor.prepare(frame, timestamp)
                processor.submit(job)
                row, image = processor.finish(job, *processor.collect())
            else:
                row, image = processor.process(frame, timestamp)
            rows.append((row, image))
    finally:
        processor.close()
    return rows


def comparable(row):
    keep = dict(row)
    for key in ('timings_ms', 'gpu_preprocess', 'pipelined'):
        keep.pop(key)
    return keep


@pytest.mark.parametrize('pipeline', [False, True])
@pytest.mark.parametrize('roi', [False, True])
def test_gpu_path_gives_the_cpu_rows_and_tracker_images(pipeline, roi):
    cpu = rows_for(gpu=False, pipeline=False, roi=roi)
    gpu = rows_for(gpu=True, pipeline=pipeline, roi=roi)
    assert any(row['target_found'] for row, _ in cpu)
    if roi:
        assert any(row['detector_region']['mode'] == 'target_region' for row, _ in cpu)
    for (cpu_row, cpu_image), (gpu_row, gpu_image) in zip(cpu, gpu):
        assert comparable(cpu_row) == comparable(gpu_row)
        np.testing.assert_array_equal(cpu_image, gpu_image)
        assert gpu_row['gpu_preprocess'] is True and gpu_row['pipelined'] is pipeline


def test_gpu_preprocess_rejects_cpu_only_smoothing():
    with pytest.raises(ValueError, match='smoothing'):
        realtime.Processor('fake.engine', str(ROOT / 'deploy/jetson_nano/bytetrack_realtime.json'),
                           detector_blur_sigma=1., gpu_preprocess=True, engine_factory=FakeEngine)


def test_worker_returns_gpu_extras_from_its_own_thread():
    worker = realtime.InferenceWorker('fake.engine', engine_factory=FakeEngine)
    try:
        frame = moving_ball_frames(1)[0]
        raw, image, size, transform = worker.infer_frame(frame, (0, 0, 640, 360))
        assert raw.shape[:2] == (1, 84) and image.shape == (64, 114, 3) and size == (114, 64)
        assert transform == (1., 7, 0)
    finally:
        worker.close()


def test_gpu_files_keep_python36_syntax():
    for name in ('gpu_preprocess.py', 'verify_gpu_preprocess.py', 'trt_runtime.py', 'realtime.py'):
        ast.parse((ROOT / 'deploy/jetson_nano' / name).read_text(), feature_version=(3, 6))
