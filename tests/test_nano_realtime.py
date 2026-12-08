"""Behavioral checks for bounded live capture, geometry and stale telemetry."""
import ast
import importlib.util
from pathlib import Path
import threading
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('nano_realtime_test', ROOT/'deploy/jetson_nano/realtime.py')
realtime = importlib.util.module_from_spec(spec)
spec.loader.exec_module(realtime)


def test_slow_consumer_receives_newest_frame_and_eof_last_packet():
    release = threading.Event()
    done = threading.Event()
    class Capture:
        index = 0
        released = False
        def read(self):
            if self.index == 1:
                release.wait(2)
            if self.index == 5:
                done.set()
                return False, None
            image = np.full((2, 3, 3), self.index, np.uint8)
            self.index += 1
            return True, image
        def release(self):
            self.released = True
    source = Capture()
    reader = realtime.LatestCapture(source)
    try:
        first = reader.get()
        assert first[0] == 0
        release.set()
        assert done.wait(2)
        latest = reader.get(first[0])
        assert latest[0] == 4
        assert latest[2][0,0,0] == 4
        assert reader.get(4) is None
    finally:
        reader.close()
    assert source.released
    assert reader.ended


def test_capture_exception_is_observable_and_source_released():
    class Capture:
        released = False
        def read(self):
            raise RuntimeError('Disconnected')
        def release(self):
            self.released = True
    source = Capture()
    reader = realtime.LatestCapture(source)
    assert reader.get(timeout=2) is None
    reader.close()
    assert reader.error == 'Disconnected' and source.released


def test_letterbox_does_not_stretch_and_tracks_in_unpadded_coordinates():
    frame = np.zeros((360,640,3), np.uint8)
    frame[:,:,2] = 255
    image, tensor, transform = realtime.prepare_frame(frame, (384,640))
    assert image.shape == (360,640,3)
    assert tensor.shape == (1,3,384,640)
    assert transform == (1.,0,12)
    np.testing.assert_allclose(tensor[0,:,0,0],114/255.)
    np.testing.assert_array_equal(tensor[0,:,12,0], [1.,0.,0.])
    portrait, _, transform = realtime.prepare_frame(np.zeros((640,360,3),np.uint8),(384,640))
    assert portrait.shape == (384,216,3)
    assert transform == (1.,212,0)


def test_live_cli_can_allocate_opencv_workers_before_loading_engine(monkeypatch, tmp_path):
    import cv2
    import sys
    import pytest
    previous = cv2.getNumThreads()

    def stop_before_gpu(*args, **kwargs):
        assert cv2.getNumThreads() == 3
        raise RuntimeError('Reached engine with configured CPU workers')

    monkeypatch.setattr(realtime, 'Processor', stop_before_gpu)
    monkeypatch.setattr(sys, 'argv', ['realtime.py', '--engine', 'unused.engine',
        '--pipeline', 'unused', '--records', str(tmp_path/'frames.jsonl'), '--opencv-threads', '3'])
    try:
        with pytest.raises(RuntimeError, match='configured CPU workers'):
            realtime.main()
    finally:
        cv2.setNumThreads(previous)


def test_parallel_preprocessing_preserves_tracker_pixels_and_model_tensor():
    import cv2
    previous = cv2.getNumThreads()
    random = np.random.default_rng(20261104)
    try:
        for shape in ((1080,1920,3),(801,451,3)):
            frame = random.integers(0,256,shape,dtype=np.uint8)
            for sigma in (0.,2.):
                cv2.setNumThreads(1)
                old_image, old_tensor, old_transform = realtime.prepare_frame(frame,(384,640),sigma)
                cv2.setNumThreads(3)
                image, tensor, transform = realtime.prepare_frame(frame,(384,640),sigma)
                np.testing.assert_array_equal(image,old_image)
                np.testing.assert_array_equal(tensor,old_tensor)
                assert transform == old_transform
    finally:
        cv2.setNumThreads(previous)


def test_stall_removes_observation_velocity_and_angle_without_mutating_record():
    row = {'capture_monotonic_s': 100., 'selected': {'logical_target_id':'B1'},
           'target_found': True, 'state':'tracking',
           'motion': {'status':'observed','velocity_px_s':[10.,0.],'speed_px_s':10.},
           'angular_motion': {'status':'available','yaw_rate_deg_s':2.,'yaw_rate_rad_s':.03,
                              'bearing_yaw_rad_filtered':.1}}
    assert realtime.fresh_state(row,100.499,500)['selected'] is not None
    stale = realtime.fresh_state(row,100.501,500)
    assert not stale['fresh'] and stale['selected'] is None
    assert stale['motion']['velocity_px_s'] is None
    assert stale['angular_motion']['yaw_rate_deg_s'] is None
    assert row['angular_motion']['status'] == 'available'


def test_reader_counts_repeated_pictures_and_resets_when_the_picture_changes():
    pictures = [1, 2, 2, 2, 2, 2, 3, 3]
    done = threading.Event()
    seen = []
    class Capture:
        index = 0
        def read(self):
            if self.index == len(pictures):
                done.set()
                return False, None
            image = np.full((200, 300, 3), pictures[self.index], np.uint8)
            self.index += 1
            return True, image
        def release(self):
            pass
    reader = realtime.LatestCapture(Capture())
    try:
        after = -1
        while True:
            packet = reader.get(after, timeout=2)
            if packet is None:
                break
            after = packet[0]
            seen.append((packet[0], packet[3]['repeated_frames']))
            if packet[0] == len(pictures) - 1:
                break
    finally:
        reader.close()
    counts = dict(seen)
    expected = [0, 0, 1, 2, 3, 4, 0, 1]
    assert all(counts[i] == expected[i] for i in counts)
    assert counts[len(pictures) - 1] == 1


def test_frozen_picture_is_not_fresh_and_removes_the_observation():
    row = {'capture_monotonic_s': 100., 'selected': {'logical_target_id': 'B1'},
           'target_found': True, 'state': 'tracking',
           'motion': {'status': 'observed', 'velocity_px_s': [10., 0.], 'speed_px_s': 10.},
           'angular_motion': {'status': 'available', 'yaw_rate_deg_s': 2., 'yaw_rate_rad_s': .03,
                              'bearing_yaw_rad_filtered': .1}}
    frozen = realtime.fresh_state(row, 100.1, 500, frozen=True)
    assert not frozen['fresh'] and frozen['stale_reason'] == 'frozen_frame' and frozen['selected'] is None
    assert frozen['angular_motion']['reason'] == 'frozen_frame'
    assert frozen['angular_motion']['bearing_yaw_rad_filtered'] is None
    assert realtime.fresh_state(row, 100.1, 500)['fresh'] is True
    signature = realtime.frame_signature(np.zeros((1080, 1920, 3), np.uint8))
    assert signature.shape == (17, 29, 3)


def test_driver_timestamp_is_used_only_when_it_is_a_plausible_monotonic_time():
    class Capture:
        def __init__(self, msec):
            self.msec = msec
        def get(self, prop):
            assert prop == realtime.cv2.CAP_PROP_POS_MSEC
            if self.msec is None:
                raise RuntimeError('no property')
            return self.msec
    assert realtime.driver_timestamp(Capture(99950.), 100.) == 99.95      # 50 ms before the read completed
    assert realtime.driver_timestamp(Capture(12345.), 100.) is None       # a file position, not a clock time
    assert realtime.driver_timestamp(Capture(100500.), 100.) is None      # later than the read
    assert realtime.driver_timestamp(Capture(None), 100.) is None


def test_read_timed_reports_the_driver_timestamp():
    class Capture:
        def grab(self):
            return True
        def retrieve(self):
            return True, np.zeros((2, 2, 3), np.uint8)
        def get(self, prop):
            return (realtime.time.monotonic() - .03) * 1000.
    ok, image, arrived, metrics = realtime.read_timed(Capture())
    assert ok and 0. < arrived - metrics['driver_s'] < .1


def test_inference_worker_owns_the_engine_thread_copies_outputs_and_reports_errors():
    built_in = []
    class FakeEngine:
        input_shape = (4, 4)
        def __init__(self, path):
            built_in.append(threading.get_ident())
            self.buffer = np.zeros((1, 2), np.float32)
            self.closed = False
        def infer(self, tensor):
            if tensor is None or np.isnan(tensor).any():
                raise ValueError('bad tensor')
            self.buffer[:] = tensor.sum()   # reusable output buffer, like trt_runtime.Engine
            return self.buffer
        def close(self):
            self.closed = True
    worker = realtime.InferenceWorker('fake.engine', engine_factory=FakeEngine)
    try:
        assert built_in and built_in[0] != threading.get_ident() and worker.input_shape == (4, 4)
        worker.submit(np.ones(3, np.float32))
        first, started, ended = worker.collect()
        second = worker.infer(np.full(3, 2., np.float32))
        assert first[0, 0] == 3. and second[0, 0] == 6. and ended >= started   # first was not overwritten
        worker.submit(np.array([np.nan], np.float32))
        try:
            worker.collect()
            raise AssertionError('error not reported')
        except RuntimeError as error:
            assert 'bad tensor' in str(error)
    finally:
        worker.close()
    assert not worker.thread.is_alive()


def test_pipelined_live_loop_finishes_every_frame_in_order(monkeypatch, tmp_path):
    import json
    import sys
    import time
    cv2 = realtime.cv2

    class Capture:
        def __init__(self, *args):
            self.count, self.lock = 0, threading.Lock()
        def isOpened(self):
            return True
        def read(self):
            time.sleep(.02)
            with self.lock:
                self.count += 1
                return (True, np.full((4, 4, 3), self.count % 250, np.uint8)) if self.count <= 8 else (False, None)
        def get(self, prop):
            return 0.
        def release(self):
            pass

    class Processor:
        class engine:
            input_shape = (4, 4)
        def __init__(self, *args, **kwargs):
            assert kwargs.get('pipeline') is True
            self.flight, self.finished = None, []
        def warmup(self):
            pass
        def prepare(self, frame, timestamp_ms):
            return {'timestamp_ms': timestamp_ms, 'value': int(frame[0, 0, 0]), 'preprocess_ms': 1.}
        def submit(self, job):
            assert self.flight is None
            self.flight = job
        def collect(self):
            job, self.flight = self.flight, None
            return job['value'], 0., .001
        def finish(self, job, raw, started, ended):
            assert raw == job['value']        # the collected result belongs to this job
            self.finished.append(job['value'])
            return {'timestamp_ms': job['timestamp_ms'], 'angular_motion': {'status': 'unavailable'}, 'motion': {},
                    'timings_ms': {'total': 1.}, 'value': job['value']}, None
        def close(self):
            pass

    engine = tmp_path / 'fake.engine'
    engine.write_bytes(b'engine')
    tracker = tmp_path / 'tracker.json'
    tracker.write_text('{}')
    records = tmp_path / 'live.jsonl'
    previous = cv2.getNumThreads()
    monkeypatch.setattr(realtime, 'Processor', Processor)
    monkeypatch.setattr(cv2, 'VideoCapture', Capture)
    monkeypatch.setattr(sys, 'argv', ['realtime.py', '--engine', str(engine), '--tracker-config', str(tracker),
        '--pipeline', 'fake', '--port', '0', '--records', str(records), '--pipeline-inference'])
    try:
        realtime.main()
    finally:
        cv2.setNumThreads(previous)
    lines = [json.loads(line) for line in records.read_text().splitlines()]
    frames = [line for line in lines[1:] if line.get('type') != 'summary']
    values = [f['value'] for f in frames]
    sequences = [f['sequence'] for f in frames]
    assert values and values == sorted(values) and sequences == sorted(sequences)
    assert lines[-1]['type'] == 'summary' and lines[-1]['processed'] == len(frames)
    assert lines[0]['command_options']['pipeline_inference'] is True


def test_runtime_files_keep_python36_syntax():
    for name in ('realtime.py','benchmark_realtime.py','live_preview.py','capture_devices.py','latency_probe.py'):
        ast.parse((ROOT/'deploy/jetson_nano'/name).read_text(),feature_version=(3,6))


def test_region_policy_periodic_full_scan_and_lost_fallback():
    region = realtime.RegionPolicy()
    assert region.choose(0.,960,540)[1] == 'full_frame'
    selected = {'center_px':[480.,270.], 'bbox':[470.,260.,490.,280.]}
    region.observe(0., selected, {'status':'observed','velocity_px_s':[100.,0.]})
    box, mode = region.choose(100.,960,540)
    assert mode == 'target_region'
    assert box[0] <= 490 <= box[2] and box[1] <= 270 <= box[3]
    assert box[2]-box[0] < 960
    assert region.choose(600.,960,540)[1] == 'full_frame'
    region.observe(1340.,selected,{'status':'warming_up'})
    assert region.choose(1350.,960,540)[1] == 'full_frame'
    region.observe(1400., {'center_px':[1.,1.],'bbox':[0.,0.,10.,10.]}, {'status':'warming_up'})
    box, _ = region.choose(1450.,960,540)
    assert box[0] == 0 and box[1] == 0


def test_explicit_gh5_photo_binding_keeps_provenance_and_rejects_mode_size_change(monkeypatch):
    import sys, json
    import pytest
    from toad_vision import geometry, photo_calibration
    monkeypatch.setitem(sys.modules,'nano_desktop.geometry',geometry)
    monkeypatch.setitem(sys.modules,'nano_desktop.photo_calibration',photo_calibration)
    profile = json.loads((ROOT/'calibrations/photo_estimates/photo_12mm.json').read_text())
    with pytest.raises(ValueError,match='focal'):
        realtime.LivePhotoBinding(profile,60.,'center_crop','gh5_hdmi_test')
    binding = realtime.LivePhotoBinding(profile,12.,'center_crop','gh5_hdmi_test')
    calibration, info = binding.resolve(1920,1080)
    assert calibration.is_approximate and calibration.width == 1920
    assert calibration.K[0,0] == pytest.approx(1398.9163980352353)
    assert info['capture_match'] == 'unverified_photo_to_video_assumption'
    assert info['declared_live_capture_mode'] == 'gh5_hdmi_test'
    assert info['photo_provenance']['square_size_mm'] == 24.
    with pytest.raises(ValueError,match='Frame size'):
        binding.resolve(1280,720)


def test_ugreen_discovery_excludes_metadata_and_other_cameras(tmp_path):
    import pytest
    spec = importlib.util.spec_from_file_location('capture_devices_test', ROOT/'deploy/jetson_nano/capture_devices.py')
    devices = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(devices)
    sysfs = tmp_path/'class'
    sysfs.mkdir()
    for number, index, vendor, product in ((4,0,'2b89','5389'), (5,1,'2b89','5389'), (0,0,'1234','5678')):
        usb = tmp_path/('usb%d'%number)
        node = usb/'video4linux'/('video%d'%number)
        node.mkdir(parents=True)
        (usb/'idVendor').write_text(vendor)
        (usb/'idProduct').write_text(product)
        (node/'name').write_text('Capture card')
        (node/'index').write_text(str(index))
        (sysfs/node.name).symlink_to(node)
    found = devices.discover(sysfs)
    assert len(found) == 3
    assert devices.choose_ugreen(found) == '/dev/video4'
    with pytest.raises(ValueError,match='found 0'):
        devices.choose_ugreen([])
    with pytest.raises(ValueError,match='found 2'):
        devices.choose_ugreen(found + [d for d in found if d['ugreen_image_candidate']])


def test_capture_probe_is_bounded_and_matches_source_timestamp():
    import base64
    spec = importlib.util.spec_from_file_location('probe_test', ROOT/'deploy/jetson_nano/latency_probe.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    probe = module.CaptureProbe(capacity=2)
    for sequence in range(3):
        probe.capture(sequence,100.+sequence,np.full((90,160,3),sequence,np.uint8))
    snapshot = probe.snapshot()
    assert [r['sequence'] for r in snapshot['capture_samples']] == [1,2]
    assert snapshot['capture_samples'][-1]['capture_monotonic_s'] == 102.
    assert len(base64.b64decode(snapshot['capture_samples'][-1]['gray_base64'])) == 80*45
    probe.result({'sequence':2,'capture_monotonic_s':102.,'processing_completed_monotonic_s':102.1,
                  'preview_completed_monotonic_s':102.11})
    assert probe.snapshot()['result_samples'][0]['sequence'] == 2


def test_preview_waits_for_new_sequence_then_returns_matching_image(monkeypatch):
    import json, time, urllib.request
    monkeypatch.syspath_prepend(str(ROOT/'deploy/jetson_nano'))
    from live_preview import Preview
    preview = Preview(0,500.)
    address = 'http://127.0.0.1:%d'%preview.server.server_address[1]
    row = {'sequence':7,'capture_monotonic_s':time.monotonic(),'selected':None,
           'motion':{'status':'unavailable'},'angular_motion':{'status':'unavailable'}}
    preview.publish(np.zeros((36,64,3),np.uint8),row)
    done = threading.Event()
    result = {}
    def request():
        try:
            with urllib.request.urlopen(address+'/api/latest?after=7',timeout=2) as response:
                result.update(json.load(response))
        except Exception as error:
            result['error'] = error
        finally:
            done.set()
    worker = threading.Thread(target=request)
    try:
        worker.start()
        assert not done.wait(.1), result
        row.update(sequence=8,capture_monotonic_s=time.monotonic())
        preview.publish(np.full((36,64,3),255,np.uint8),row)
        assert done.wait(2), result
        assert 'error' not in result
        assert result['result']['sequence'] == 8
        assert result['server_wait_ms'] >= 50
    finally:
        preview.close()
        worker.join(timeout=2)


def test_capture_timing_separates_grab_and_decode_without_reading_twice():
    class Capture:
        def grab(self):
            return True
        def retrieve(self):
            return True, np.zeros((36,64,3),np.uint8)
        def read(self):
            raise AssertionError('Do not capture a second frame')
    ok, image, _, metrics = realtime.read_timed(Capture())
    assert ok and image.shape == (36,64,3)
    assert metrics['grab_ms'] >= 0 and metrics['decode_ms'] >= 0
    assert metrics['read_call_ms'] >= metrics['grab_ms'] + metrics['decode_ms'] - 1e-6


def test_optional_detector_smoothing_preserves_tracking_pixels_and_geometry():
    import pytest
    pattern = ((np.indices((360,640)).sum(axis=0)//2)%2*255).astype(np.uint8)
    frame = np.repeat(pattern[:,:,None],3,axis=2)
    original, plain, plain_transform = realtime.prepare_frame(frame,(384,640))
    tracker_image, smoothed, transform = realtime.prepare_frame(frame,(384,640),blur_sigma=1.5)
    np.testing.assert_array_equal(tracker_image,original)
    np.testing.assert_array_equal(frame,original)
    assert transform == plain_transform == (1.,0,12)
    assert np.std(smoothed[0,:,12:372,:]) < np.std(plain[0,:,12:372,:])*.5
    np.testing.assert_array_equal(smoothed[0,:,0,:],plain[0,:,0,:])
    for invalid in (-1.,float('nan'),float('inf'),4.):
        with pytest.raises(ValueError,match='smoothing'):
            realtime.prepare_frame(frame,(384,640),blur_sigma=invalid)


def test_region_covering_full_frame_uses_single_full_frame_preparation():
    region = realtime.RegionPolicy()
    region.choose(0.,1920,1080)
    region.observe(0.,{'center_px':[960.,540.],'bbox':[760.,340.,1160.,740.]},
                   {'status':'observed','velocity_px_s':[0.,0.]})
    box, mode = region.choose(100.,1920,1080)
    assert box == (0,0,1920,1080)
    assert mode == 'full_frame'
