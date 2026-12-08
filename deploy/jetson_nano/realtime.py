"""Bounded latest-frame Nano capture and inference, with optional pan control.

--gimbal dry-run plans pan TARGET lines into the records (gimbal_bridge.py);
observe also reads the real pan angle with the axis disabled and ESTOP latched;
serial enables the axis and sends the active path (gimbal_link.py).

Camera timestamps are host read-completion times, not exposure timestamps.
A paced video is an explicit live-scheduling simulation, not a camera test.
"""
import argparse
from collections import deque
from copy import deepcopy
import json
from hashlib import sha256
import math
from pathlib import Path
import queue
import signal
import sys
import threading
import time

import cv2
import numpy as np


def file_sha256(path):
    digest = sha256()
    with Path(path).open('rb') as file:
        for chunk in iter(lambda: file.read(1024*1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def load_sibling(name):
    """Import a bundle module beside this file, also when loaded by path in tests."""
    import importlib.util
    spec = importlib.util.spec_from_file_location('toad_nano_' + name, str(Path(__file__).with_name(name + '.py')))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def open_bridge(args, gimbal_bridge, config, target_id=None, resume=False):
    """dry-run planner, or observe/serial with the prepared STM32 link."""
    echo = gimbal_bridge.echo_decision if args.gimbal_print else None
    if args.gimbal == 'dry-run':
        print('Gimbal dry-run: planning pan axis {} position and velocity commands ({} active); '
              'no serial port is opened'.format(config.axis, config.path), flush=True)
        return gimbal_bridge.PanBridge(config, echo=echo)
    gimbal_link = load_sibling('gimbal_link')
    log_base = str(args.records)
    if target_id is not None:
        log_base += '.' + target_id
    port = gimbal_link.find_port(args.gimbal_port)
    print('Gimbal {}: preparing axis {} on {} without motion...'.format(args.gimbal, config.axis, port), flush=True)
    link = gimbal_link.open_link(args.gimbal, port, axis=config.axis,
                                 firmware_mode=gimbal_bridge.FIRMWARE_MODE[config.path],
                                 supply_v=args.motor_supply_v, pole_pairs=args.motor_pole_pairs,
                                 allow_weak=args.motor_allow_weak, log_path=log_base + '.motor.jsonl',
                                 command_log_path=log_base + '.commands.jsonl',
                                 gains={'velocity_pi': (args.motor_vel_p, args.motor_vel_i),
                                        'position_p': args.motor_pos_p}, speed_rad_s=args.motor_speed_rad_s,
                                 rate_hz=args.motor_poll_hz, resume=resume)
    try:
        bridge = gimbal_bridge.PanBridge(config, feedback=link.feedback, echo=echo, mode=args.gimbal,
                                         sender=link.sender, sign_check=gimbal_bridge.SignCheck(), link=link)
    except BaseException:
        link.close()
        raise
    print('Gimbal {}: {}'.format(args.gimbal, 'axis stays disabled with ESTOP latched; reading the pan angle only'
          if args.gimbal == 'observe' else 'the {} path will be enabled once a fresh target is available'.format(config.path)
          if target_id is not None else 'the {} path will be ENABLED and SENT when capture starts'.format(config.path)),
          flush=True)
    return bridge


def driver_timestamp(capture, arrived):
    """V4L2 buffer time (CLOCK_MONOTONIC, s) of the frame just read, or None.

    OpenCV's V4L2 backend reports the dequeued buffer's timestamp as CAP_PROP_POS_MSEC. Unlike the
    host read time it excludes MJPEG decode and queue waits (2026-11-11 laptop: frame-interval std
    0.01 ms against 0.60 ms). Files and GStreamer pipelines report stream time, which fails the check.
    """
    try:
        value = capture.get(cv2.CAP_PROP_POS_MSEC) / 1000.
    except Exception:
        return None
    return value if math.isfinite(value) and 0. <= arrived - value <= 1. else None


def read_timed(capture):
    """Time driver grab/wait separately from OpenCV retrieve/decode/conversion."""
    started = time.monotonic()
    if hasattr(capture,'grab') and hasattr(capture,'retrieve'):
        grabbed = capture.grab()
        after_grab = time.monotonic()
        ok, image = capture.retrieve() if grabbed else (False,None)
        arrived = time.monotonic()
        return ok, image, arrived, {'read_call_ms':(arrived-started)*1000.,
            'grab_ms':(after_grab-started)*1000., 'decode_ms':(arrived-after_grab)*1000.,
            'driver_s':driver_timestamp(capture, arrived) if ok else None}
    ok, image = capture.read()
    arrived = time.monotonic()
    return ok, image, arrived, {'read_call_ms':(arrived-started)*1000.,
                                'driver_s':driver_timestamp(capture, arrived) if ok else None}


class LatestCapture:
    """One replaceable frame, with sequence gaps observable by the consumer."""
    def __init__(self, capture, pace_fps=None, probe=None):
        self.capture = capture
        self.pace_fps = pace_fps
        self.probe = probe
        self.condition = threading.Condition()
        self.stop = threading.Event()
        self.packet = None
        self.ended = False
        self.error = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        sequence = 0
        start = time.monotonic()
        previous, repeated = None, 0
        try:
            while not self.stop.is_set():
                ok, image, arrived, capture_metrics = read_timed(self.capture)
                if not ok:
                    break
                signature = frame_signature(image)
                repeated = repeated + 1 if previous is not None and np.array_equal(signature, previous) else 0
                previous = signature
                capture_metrics['repeated_frames'] = repeated
                if self.pace_fps:
                    if self.stop.wait(max(0., start + sequence / self.pace_fps - time.monotonic())):
                        break
                    arrived = time.monotonic()
                if self.probe is not None:
                    self.probe.capture(sequence, arrived, image)
                with self.condition:
                    self.packet = (sequence, arrived, image, capture_metrics)
                    self.condition.notify_all()
                sequence += 1
        except Exception as error:
            self.error = str(error)
        finally:
            self.capture.release()
            with self.condition:
                self.ended = True
                self.condition.notify_all()

    def get(self, after=-1, timeout=.2):
        with self.condition:
            self.condition.wait_for(lambda: self.ended or (self.packet is not None and self.packet[0] > after), timeout)
            return self.packet if self.packet is not None and self.packet[0] > after else None

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2.)


def fit_frame(frame, input_shape):
    """Resize once for full-image tracking without allocating an RGB tensor."""
    height, width = frame.shape[:2]
    target_height, target_width = input_shape
    scale = min(float(target_width) / width, float(target_height) / height)
    size = (max(1, int(round(width * scale))), max(1, int(round(height * scale))))
    return cv2.resize(frame, size, interpolation=cv2.INTER_AREA)


def prepare_frame(frame, input_shape, blur_sigma=0.):
    """Fit any source aspect without stretching; return unpadded tracker image."""
    image = fit_frame(frame, input_shape)
    return prepare_fitted_frame(image,input_shape,blur_sigma)


def prepare_fitted_frame(image, input_shape, blur_sigma=0.):
    """Build the original tensor from an image already fitted for tracking."""
    if not math.isfinite(blur_sigma) or not 0 <= blur_sigma <= 3:
        raise ValueError('Detector smoothing sigma must be finite and in [0,3]')
    detector_image = cv2.GaussianBlur(image,(0,0),blur_sigma) if blur_sigma else image
    target_height, target_width = input_shape
    size = (image.shape[1],image.shape[0])
    left = (target_width - size[0]) // 2
    top = (target_height - size[1]) // 2
    padded = np.full((target_height, target_width, 3), 114, np.uint8)
    padded[top:top + size[1], left:left + size[0]] = detector_image
    tensor = np.ascontiguousarray(padded[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
    tensor /= 255.
    return image, tensor, (1., left, top)


FROZEN_REPEATS = 3  # identical sampled pixels in this many consecutive reads after the first = frozen source


def frame_signature(image):
    """Sparse pixel sample: a live sensor's noise changes it every frame, a frozen card repeats it."""
    return image[::67, ::67].copy()


def capture_properties(capture):
    fourcc = int(capture.get(cv2.CAP_PROP_FOURCC))
    return {'fourcc': ''.join(chr((fourcc >> (8*i)) & 255) for i in range(4)),
            'width': capture.get(cv2.CAP_PROP_FRAME_WIDTH),
            'height': capture.get(cv2.CAP_PROP_FRAME_HEIGHT),
            'fps': capture.get(cv2.CAP_PROP_FPS),
            'buffers': capture.get(cv2.CAP_PROP_BUFFERSIZE)}


def check_touch_capture(properties, size, fps, fourcc, buffers):
    actual_size = properties['width'], properties['height']
    actual_fps, actual_fourcc = properties['fps'], properties['fourcc']
    actual_buffers = properties['buffers']
    print('Touch capture: {:g}x{:g} at {:g} fps ({!r}, {:g} buffers)'.format(
        *actual_size, actual_fps, actual_fourcc, actual_buffers), flush=True)
    if ((size and size != actual_size)
            or (fps and not math.isclose(fps, actual_fps, rel_tol=0., abs_tol=.1))
            or (fourcc and fourcc.upper() != actual_fourcc)
            or (buffers and buffers != actual_buffers)):
        raise RuntimeError('Touch capture did not negotiate the requested camera settings. '
                           'Check the camera HDMI output and the capture-card image node.')


def fresh_state(row, now, max_age_ms, frozen=False):
    """Never leave an old observation or angle usable after capture stalls or the picture freezes.

    frozen: the capture returned the same picture repeatedly (2026-11-11: a uvcvideo URB failure
    left the card repeating one frame; the planner kept seeing the ball 26° right and drove the
    pan into its 85° soft limit).
    """
    result = deepcopy(row)
    age = max(0., (now - result['capture_monotonic_s']) * 1000.)
    result['host_frame_age_ms'] = age
    result['max_age_ms'] = max_age_ms
    result['fresh'] = age <= max_age_ms and not frozen
    if not result['fresh']:
        reason = 'frozen_frame' if frozen else 'stale_frame'
        result.update(selected=None, target_found=False, state='stale', stale_reason=reason)
        result['motion'].update(status='unavailable', reason=reason, velocity_px_s=None, speed_px_s=None)
        result['angular_motion'].update(status='unavailable', reason=reason,
            yaw_rate_deg_s=None, yaw_rate_rad_s=None, bearing_yaw_rad_filtered=None)
    return result


class RegionPolicy:
    """Optional bounded crop with periodic full-frame reacquisition."""
    def __init__(self):
        self.last_global_ms = None
        self.observed_ms = None
        self.center = None
        self.velocity = (0., 0.)
        self.box_size = (0., 0.)

    def choose(self, timestamp_ms, width, height, center_override=None):
        if (self.last_global_ms is None or timestamp_ms-self.last_global_ms >= 750
                or self.observed_ms is None or timestamp_ms-self.observed_ms > 500):
            self.last_global_ms = timestamp_ms
            return (0, 0, width, height), 'full_frame'
        dt = max(0., (timestamp_ms-self.observed_ms)/1000.)
        fraction = min(1., max(.4, 6*self.box_size[0]/width, 6*self.box_size[1]/height,
            .4 + 2*dt*max(abs(self.velocity[0])/width, abs(self.velocity[1])/height)))
        crop_width, crop_height = max(1, int(round(width*fraction))), max(1, int(round(height*fraction)))
        if crop_width == width and crop_height == height:
            self.last_global_ms = timestamp_ms
            return (0,0,width,height), 'full_frame'
        center = center_override if center_override is not None else [self.center[i]+self.velocity[i]*dt for i in (0,1)]
        x = min(width-crop_width, max(0, int(round(center[0]-crop_width/2.))))
        y = min(height-crop_height, max(0, int(round(center[1]-crop_height/2.))))
        return (x, y, x+crop_width, y+crop_height), 'target_region'

    def observe(self, timestamp_ms, selected, motion):
        if selected is None:
            return
        self.observed_ms = timestamp_ms
        self.center = tuple(selected['center_px'])
        self.box_size = (selected['bbox'][2]-selected['bbox'][0], selected['bbox'][3]-selected['bbox'][1])
        self.velocity = tuple(motion['velocity_px_s']) if motion['status']=='observed' else (0.,0.)


def make_ball_tracker(args):
    if not args.track_between:
        return None
    from ball_tracker import TemplateTracker
    return TemplateTracker(template_px=args.track_template_px, min_score=args.track_min_score,
                           max_age_ms=args.track_max_age_ms, gray=args.track_gray)


class LivePhotoBinding:
    """Explicit, fixed-focal photo assumption for this GH5 capture route."""
    def __init__(self, profile, focal_mm, mapping, capture_mode, source_route='GH5 HDMI to USB; mapping unverified'):
        from nano_desktop.geometry import calibration_from_dict
        source = calibration_from_dict(profile, focal_mm, profile.get('capture_mode'), allow_photo_estimate=True)
        if not source.is_approximate or mapping not in ('center_crop','full_frame_resize') or not capture_mode:
            raise ValueError('Photo binding requires an explicit approximate profile, mapping and live mode')
        self.profile, self.mapping, self.capture_mode = profile, mapping, capture_mode
        self.source_route = source_route
        self.calibration, self.info = None, None

    def resolve(self, width, height):
        from nano_desktop.geometry import assert_frame_geometry
        from nano_desktop.photo_calibration import adapt_photo_estimate, canonical_sha256
        if self.calibration is None:
            self.calibration, self.info = adapt_photo_estimate(self.profile, width=width, height=height, mapping=self.mapping)
            self.info = dict(self.info, declared_live_capture_mode=self.capture_mode,
                focal_basis='operator_declared_fixed_focal', source_route=self.source_route)
            self.info['base_photo_adaptation_sha256'] = self.info.pop('sha256')
            self.info.pop('hash_scope', None)
            self.info['sha256'] = canonical_sha256({'photo_profile': self.profile, 'live_binding': self.info})
            self.info['hash_scope'] = 'canonical_photo_profile_and_declared_live_binding'
        assert_frame_geometry(self.calibration, width, height, self.calibration.capture_mode)
        return self.calibration, self.info


class FrameRequest:
    """Letterbox frame[crop] on the GPU, then infer with the main or the crop engine (gpu_preprocess.py)."""
    __slots__ = ('frame', 'crop', 'tracker_image', 'tracker_shape', 'engine')

    def __init__(self, frame, crop, tracker_image=True, tracker_shape=None, engine='main'):
        self.frame, self.crop, self.tracker_image = frame, tuple(int(v) for v in crop), tracker_image
        self.tracker_shape, self.engine = tracker_shape, engine


class CropPolicy:
    """Square detector crop around the predicted ball, for a small crop engine (--crop-engine).

    side = scale x the ball's longer box side (at least min_side, at most the frame's shorter side),
    centred on the newest estimate (detector or tracker) moved by its velocity. A full-frame detection
    with the main engine runs every full_scan_ms, and whenever the newest estimate is older than
    max_gap_ms or the detector lost the ball, so a ball outside the crop is found again.
    """
    def __init__(self, scale=2.5, full_scan_ms=750., max_gap_ms=200., min_side=0):
        if scale < 1.2 or full_scan_ms <= 0 or max_gap_ms <= 0 or min_side < 0:
            raise ValueError('Crop scale must be >= 1.2 and the times positive')
        self.scale, self.full_scan_ms, self.max_gap_ms, self.min_side = scale, full_scan_ms, max_gap_ms, min_side
        self.last_full_ms = self.observed_ms = None
        self.center = self.box_size = None
        self.velocity = (0., 0.)

    def observe(self, timestamp_ms, center, box_size, velocity=(0., 0.)):
        if self.observed_ms is not None and timestamp_ms < self.observed_ms:
            return  # an older detection finishing late; the newer estimate already moved on
        self.observed_ms, self.center = timestamp_ms, tuple(float(v) for v in center)
        self.box_size = tuple(float(v) for v in box_size)
        self.velocity = tuple(float(v) for v in velocity) if velocity is not None else (0., 0.)

    def lose(self):
        self.observed_ms = None

    def choose(self, timestamp_ms, width, height):
        if (self.last_full_ms is None or timestamp_ms - self.last_full_ms >= self.full_scan_ms
                or self.observed_ms is None or timestamp_ms - self.observed_ms > self.max_gap_ms):
            self.last_full_ms = timestamp_ms
            return (0, 0, width, height), 'full_frame'
        side = int(round(min(min(width, height), max(self.min_side, self.scale * max(self.box_size)))))
        dt = max(0., (timestamp_ms - self.observed_ms) / 1000.)
        cx, cy = (self.center[i] + self.velocity[i] * dt for i in (0, 1))
        x = min(width - side, max(0, int(round(cx - side / 2.))))
        y = min(height - side, max(0, int(round(cy - side / 2.))))
        return (x, y, x + side, y + side), 'tracked_crop'


class InferenceWorker:
    """TensorRT engine owned by its own thread, so GPU inference overlaps CPU pre/post-processing.

    trt_runtime.Engine creates its CUDA context in the constructing thread, so the engine is built,
    warmed and used only here. One request may be in flight; results come back in order. The output
    buffer is copied because Engine.infer returns its reusable host buffer.

    A request is a detector tensor or a FrameRequest. A FrameRequest's letterbox runs on the GPU in
    this thread (Engine.infer_frame); its tracker image, detector size and transform are available
    from the last collect() as last_extras.
    """
    def __init__(self, engine_path, engine_factory=None, timeout=120., crop_engine_path=None):
        self.requests, self.results = queue.Queue(maxsize=1), queue.Queue(maxsize=1)
        self.ready, self.error, self.input_shape, self.in_flight = threading.Event(), None, None, 0
        self.crop_input_shape = None
        self.last_extras = None
        self.thread = threading.Thread(target=self._run, args=(engine_path, engine_factory, crop_engine_path),
                                       daemon=True)
        self.thread.start()
        if not self.ready.wait(timeout):
            raise RuntimeError('TensorRT worker did not start within {} s'.format(timeout))
        if self.error:
            raise RuntimeError('TensorRT worker failed: ' + self.error)

    def _run(self, engine_path, engine_factory, crop_engine_path):
        engine = crop = None
        try:
            if engine_factory is None:
                from trt_runtime import Engine as engine_factory
            engine = engine_factory(engine_path)
            self.input_shape = engine.input_shape
            if crop_engine_path:  # same thread and CUDA context as the main engine
                crop = engine_factory(crop_engine_path, share=engine)
                self.crop_input_shape = crop.input_shape
        except Exception as error:
            self.error = str(error)
            for opened in (crop, engine):
                if opened is not None:
                    opened.close()
            self.ready.set()
            return
        self.ready.set()
        try:
            while True:
                request = self.requests.get()
                if request is None:
                    break
                started = time.monotonic()
                extras = None
                try:
                    if isinstance(request, FrameRequest):
                        target = crop if request.engine == 'crop' else engine
                        raw, image, size, transform = target.infer_frame(
                            request.frame, request.crop, request.tracker_image, request.tracker_shape)
                        extras = (image, size, transform)
                    else:
                        raw = engine.infer(request)
                    raw, failure = np.array(raw, copy=True), None
                except Exception as error:
                    raw, failure = None, str(error)
                self.results.put((raw, extras, started, time.monotonic(), failure))
        finally:
            if crop is not None:
                crop.close()
            engine.close()

    def submit(self, tensor):
        if self.in_flight:
            raise RuntimeError('Collect the previous inference first')
        self.in_flight = 1
        self.requests.put(tensor)

    def collect(self, timeout=10.):
        """(raw output, inference start, inference end) of the submitted tensor."""
        if not self.in_flight:
            raise RuntimeError('No inference in flight')
        try:
            raw, extras, started, ended, failure = self.results.get(timeout=timeout)
        except queue.Empty:
            raise RuntimeError('TensorRT inference did not finish within {} s'.format(timeout))
        self.in_flight = 0
        if failure:
            raise RuntimeError('TensorRT inference failed: ' + failure)
        self.last_extras = extras
        return raw, started, ended

    def infer(self, tensor, timeout=10.):
        self.submit(tensor)
        return self.collect(timeout)[0]

    def result_ready(self):
        """True when the request in flight has finished (collect() will not wait)."""
        return bool(self.in_flight) and not self.results.empty()

    def infer_frame(self, frame, crop, tracker_image=True, tracker_shape=None, engine='main'):
        """Same contract as trt_runtime.Engine.infer_frame, run on the worker thread."""
        self.submit(FrameRequest(frame, crop, tracker_image, tracker_shape, engine))
        raw = self.collect()[0]
        return (raw,) + tuple(self.last_extras)

    def close(self):
        if self.thread.is_alive():
            if self.in_flight:
                try:
                    self.collect(timeout=5.)
                except RuntimeError:
                    pass
            self.requests.put(None)
            self.thread.join(timeout=5.)


class Processor:
    """Reuse the desktop single-ball, motion and angular modules on Nano.

    process() = prepare() + inference + finish(). With pipeline=True the engine runs in an
    InferenceWorker: the live loop prepares frame k+1 and finishes frame k-1 while the GPU runs
    frame k (the ROI choice then uses the result from one frame earlier).

    gpu_preprocess=True letterboxes on the GPU (gpu_preprocess.py): prepare() only chooses the crop,
    and the engine returns the tracker image, detector size and transform with the raw output.

    ball_tracker (ball_tracker.TemplateTracker) enables track(): between detections it follows the
    detector's ball in each new frame. A detection that finishes after a newer row was produced is
    "absorbed": it re-anchors the tracker and is reported in the next row's detector_update, but its
    own row is not emitted (the motion filter and the planner need increasing frame times).
    """
    def __init__(self, engine_path, tracker_path, threshold=.5, calibration=None, roi=False, photo_binding=None, detector_blur_sigma=0., flow_roi=False, pipeline=False,
                 gpu_preprocess=False, engine_factory=None, ball_tracker=None, crop_engine_path=None,
                 crop_scale=2.5, crop_full_scan_ms=750., touch_selection=None):
        if engine_factory is None:
            from trt_runtime import Engine as engine_factory
        from tracking import create_tracker
        from nano_desktop.selection import SingleBallSelector
        from nano_desktop.motion import TargetMotion
        if flow_roi and not roi:
            raise ValueError('Target flow proposals require ROI mode')
        if gpu_preprocess and detector_blur_sigma:
            raise ValueError('Detector smoothing runs on the CPU; use it without GPU preprocessing')
        if ball_tracker is not None and flow_roi:
            raise ValueError('Choose target-flow crops or between-detection tracking, not both')
        if crop_engine_path and (not gpu_preprocess or flow_roi):
            raise ValueError('The crop engine needs GPU preprocessing and excludes target-flow crops')
        self.ball_tracker = ball_tracker
        self.touch_selection = touch_selection
        self.last_output_ms = None      # frame time of the newest row produced (detector or tracker)
        self.last_selected = None       # newest detector selection, the identity tracker rows carry
        self.row_constants = None       # per-run fields copied into tracker rows
        self.detector_update = None     # summary of the newest detection, attached to the next row
        self.tracking_counts = {}
        tracker_config = json.loads(Path(tracker_path).read_text())
        self.tracker = create_tracker(tracker_config)
        self.tracker_name = tracker_config['tracker_type']
        self.pipeline = bool(pipeline)
        self.gpu_preprocess = bool(gpu_preprocess)
        self.in_flight_job = None
        self.crop_engine = None
        if self.pipeline:
            self.engine = InferenceWorker(engine_path, engine_factory, crop_engine_path=crop_engine_path)
        else:
            self.engine = engine_factory(engine_path)
            if crop_engine_path:
                try:
                    self.crop_engine = engine_factory(crop_engine_path, share=self.engine)
                except Exception:
                    self.engine.close()
                    raise
        self.crop_engine_name = Path(crop_engine_path).name if crop_engine_path else None
        self.crop_policy = CropPolicy(crop_scale, crop_full_scan_ms) if crop_engine_path else None
        self.engine_name = Path(engine_path).name
        self.selector = SingleBallSelector(threshold)
        self.motion = TargetMotion()
        self.calibration = calibration
        self.photo_binding = photo_binding
        self.calibration_info = None
        self.region = RegionPolicy() if roi else None
        from flow_roi import FlowROI
        self.flow = FlowROI() if flow_roi else None
        self.previous_timestamp = None
        self.detector_blur_sigma = detector_blur_sigma

    def warmup(self):
        height, width = self.engine.input_shape
        zeros = np.zeros((1, 3, height, width), dtype=np.float32)
        # The first inference can take far longer than 10 s right after another CUDA process exits
        # (2026-11-14: "did not finish within 10.0 s" on back-to-back starts).
        self.engine.infer(zeros, timeout=60.) if self.pipeline else self.engine.infer(zeros)
        if self.gpu_preprocess:  # compile the letterbox kernel before capture starts
            self.engine.infer_frame(np.zeros((2*height, 2*width, 3), np.uint8), (0, 0, 2*width, 2*height))
        if self.crop_policy is not None:
            frame = np.zeros((2*height, 2*width, 3), np.uint8)
            if self.pipeline:
                self.engine.infer_frame(frame, (0, 0, height, height), True, self.engine.input_shape, 'crop')
            else:
                self.crop_engine.infer_frame(frame, (0, 0, height, height), True, self.engine.input_shape)

    def prepare(self, frame, timestamp_ms):
        """CPU stage before inference: geometry, ROI choice and the detector tensor."""
        from nano_desktop.geometry import assert_frame_geometry
        height, width = frame.shape[:2]
        if self.photo_binding:
            self.calibration, self.calibration_info = self.photo_binding.resolve(width, height)
        if self.calibration:
            assert_frame_geometry(self.calibration, width, height, self.calibration.capture_mode)
        start = time.monotonic()
        crop, region_mode = (0,0,width,height), 'full_frame'
        flow_image = None
        flow_info = dict(enabled=self.flow is not None,accepted=False,used=False,reason='disabled',propose_ms=0.,seed_ms=0.)
        flow_center = None
        if self.flow:
            flow_image = fit_frame(frame,self.engine.input_shape)
            flow_tick = time.monotonic()
            flow_info.update(self.flow.propose(flow_image,timestamp_ms))
            flow_info['propose_ms'] = (time.monotonic()-flow_tick)*1000.
            if flow_info['accepted']:
                flow_center = [flow_info['center_px'][0]*width/flow_image.shape[1],
                               flow_info['center_px'][1]*height/flow_image.shape[0]]
                flow_info['center_source_px'] = flow_center
        detector_engine = 'main'
        if self.crop_policy is not None and (self.touch_selection is None or self.touch_selection.tracking_id() is not None):
            crop, crop_mode = self.crop_policy.choose(timestamp_ms, width, height)
            if crop_mode == 'tracked_crop':  # restored like any target region, but on the crop engine
                region_mode, detector_engine = 'target_region', 'crop'
        elif self.region and self.touch_selection is None:
            crop, region_mode = self.region.choose(timestamp_ms, width, height,center_override=flow_center)
        flow_info['used'] = flow_center is not None and region_mode == 'target_region'
        if self.gpu_preprocess:
            # The engine letterboxes frame[crop] and, unless target flow already fitted it, returns
            # the tracker image; detector size and transform come back with the raw output.
            image, tensor, transform, detector_size = flow_image, None, None, None
        elif region_mode == 'target_region':
            image = flow_image if flow_image is not None else fit_frame(frame, self.engine.input_shape)
            x1, y1, x2, y2 = crop
            region_image, tensor, transform = prepare_frame(frame[y1:y2,x1:x2], self.engine.input_shape,self.detector_blur_sigma)
            detector_size = (region_image.shape[1], region_image.shape[0])
        else:
            if flow_image is None:
                image, tensor, transform = prepare_frame(frame, self.engine.input_shape,self.detector_blur_sigma)
            else:
                image, tensor, transform = prepare_fitted_frame(flow_image,self.engine.input_shape,self.detector_blur_sigma)
            detector_size = (image.shape[1], image.shape[0])
        return {'timestamp_ms': timestamp_ms, 'width': width, 'height': height, 'crop': crop,
                'region_mode': region_mode, 'image': image, 'tensor': tensor, 'transform': transform,
                'detector_size': detector_size, 'flow_info': flow_info,
                'frame': frame if self.gpu_preprocess else None, 'detector_engine': detector_engine,
                'source_frame': frame if self.ball_tracker is not None or self.touch_selection is not None else None,
                'preprocess_ms': (time.monotonic()-start)*1000.}

    @staticmethod
    def _apply_gpu(job, image, detector_size, transform):
        if job['image'] is None:
            job['image'] = image
        job['detector_size'], job['transform'], job['frame'] = tuple(detector_size), transform, None

    def infer_now(self, job):
        started = time.monotonic()
        if self.gpu_preprocess:
            engine = self.crop_engine if job['detector_engine'] == 'crop' else self.engine
            raw, image, size, transform = engine.infer_frame(job['frame'], job['crop'], job['image'] is None,
                                                             self.engine.input_shape)
            self._apply_gpu(job, image, size, transform)
        else:
            raw = self.engine.infer(job['tensor'])
        return raw, started, time.monotonic()

    def submit(self, job):
        """Pipeline mode: start inference of a prepared job on the worker thread."""
        if self.gpu_preprocess:
            self.engine.submit(FrameRequest(job['frame'], job['crop'], job['image'] is None,
                                            self.engine.input_shape, job['detector_engine']))
        else:
            self.engine.submit(job['tensor'])
        self.in_flight_job = job

    def result_ready(self):
        """Pipeline mode: the submitted job has finished on the GPU."""
        return self.pipeline and self.engine.result_ready()

    def collect(self):
        """Pipeline mode: (raw, inference start, inference end) of the submitted job."""
        result = self.engine.collect()
        job, self.in_flight_job = self.in_flight_job, None
        if self.gpu_preprocess:
            self._apply_gpu(job, *self.engine.last_extras)
        return result

    def finish(self, job, raw, infer_started, infer_ended):
        """CPU stage after inference: decode, track, select, motion and angle; in frame order."""
        from tracking import apply_tracker
        from vision import decode_one2one
        from nano_desktop.types import Detection
        from nano_desktop.angular_motion import estimate_angular_motion
        timestamp_ms, width, height = job['timestamp_ms'], job['width'], job['height']
        crop, region_mode, image = job['crop'], job['region_mode'], job['image']
        transform, detector_size, flow_info = job['transform'], job['detector_size'], job['flow_info']
        # The source timestamps may skip many captured frames. BoT-SORT uses a
        # frame-step model; reset association across long gaps, preserve B1.
        # (Here, not in prepare(), so the reset stays ordered with tracker updates in pipeline mode.)
        if self.previous_timestamp is not None and timestamp_ms - self.previous_timestamp > 500:
            self.tracker.reset()
        self.previous_timestamp = timestamp_ms
        finish_start = time.monotonic()
        picker = self.touch_selection
        category = picker.class_id() if picker is not None else 32
        confidence = self.selector.min_confidence if picker is not None else .1
        detections = decode_one2one(raw, transform, *detector_size, confidence=confidence, class_id=category)
        detector_observations = [dict(d) for d in detections]
        if region_mode == 'target_region':
            x1, y1, x2, y2 = crop
            for detection in detections:
                box = detection['bbox']
                restored = [(box[0]/detector_size[0]*(x2-x1)+x1)/width*image.shape[1],
                            (box[1]/detector_size[1]*(y2-y1)+y1)/height*image.shape[0],
                            (box[2]/detector_size[0]*(x2-x1)+x1)/width*image.shape[1],
                            (box[3]/detector_size[1]*(y2-y1)+y1)/height*image.shape[0]]
                detection['bbox'] = restored
                detection['center_px'] = [(restored[0]+restored[2])/2.,(restored[1]+restored[3])/2.]
        detector_source = [dict(d) for d in detections]
        decoded = time.monotonic()
        sx, sy = float(width) / image.shape[1], float(height) / image.shape[0]
        selected = None
        extra = {}
        if picker is None:
            detections = apply_tracker(self.tracker, detections, image)
            tracked = time.monotonic()
            shared = [Detection(tuple(float(v * s) for v, s in zip(d['bbox'], (sx, sy, sx, sy))),
                        d['confidence'], d['label'], d['track_id']) for d in detections]
            choice = self.selector.select(shared)
            state = choice.state
            if choice.detection:
                d = choice.detection
                selected = dict(bbox=list(d.bbox), center_px=list(d.center), confidence=d.confidence,
                    label=d.label, track_id=d.track_id, identity_id=d.identity_id, logical_target_id=d.logical_target_id)
        else:
            source_boxes = [dict(d, class_id=d.get('class_id', category),
                                 bbox=[v * s for v, s in zip(d['bbox'], (sx, sy, sx, sy))],
                                 center_px=[d['center_px'][0] * sx, d['center_px'][1] * sy])
                            for d in detections]
            tracked_box = None
            if self.ball_tracker is not None and picker.is_current(self.last_selected):
                tracked_box = self.ball_tracker.box_at(timestamp_ms)
            previous_id = picker.tracking_id()
            if job.get('touch_fresh', True):
                selected, state = picker.observe(timestamp_ms, source_boxes, tracked_box, job['source_frame'],
                                                 full_frame=region_mode == 'full_frame')
            else:
                picker.suspend()
                state = 'stale'
            tracked = time.monotonic()
            extra['touch_candidates'] = source_boxes if category is None and region_mode == 'full_frame' else []
            # A return preserves identity but starts new image motion history.
            tracking_id = selected['logical_target_id'] if selected else None
            if previous_id != tracking_id:
                self.motion.reset()
        absorbed = (self.ball_tracker is not None and self.last_output_ms is not None
                     and timestamp_ms <= self.last_output_ms)
        if absorbed:  # a newer tracker row exists: the motion filter only accepts increasing times
            motion = angular = None
        else:
            motion = self.motion.update(timestamp_ms, selected, (width, height))
            angular = estimate_angular_motion(timestamp_ms, selected, motion, self.calibration,
                calibration_id=self.calibration_info['sha256'] if self.calibration_info else None)
            if self.region:
                self.region.observe(timestamp_ms, selected, motion)
        if self.crop_policy is not None:
            if selected is not None:
                box = selected['bbox']
                velocity = motion['velocity_px_s'] if motion and motion.get('status') == 'observed' else None
                self.crop_policy.observe(timestamp_ms, selected['center_px'], (box[2]-box[0], box[3]-box[1]), velocity)
            else:  # the next detection scans the full frame with the main engine
                self.crop_policy.lose()
        if self.ball_tracker is not None:
            anchor_tick = time.monotonic()
            correction = None
            if selected is not None:
                correction = self.ball_tracker.anchor(job['source_frame'], selected['bbox'], timestamp_ms)
                self.last_selected = dict(selected, state=state)
            else:  # the detector lost the ball: no tracking until it finds it again
                self.ball_tracker.reset()
                self.last_selected = None
            job['source_frame'] = None
            self.detector_update = {
                'timestamp_ms': timestamp_ms, 'found': selected is not None, 'absorbed': absorbed,
                'center_px': selected['center_px'] if selected else None,
                'confidence': selected['confidence'] if selected else None,
                'raw_max_ball_score': float(raw[0,36,:].max()),
                'correction_px': correction,
                'correction_norm_px': float(np.hypot(*correction)) if correction is not None else None,
                'anchored': self.ball_tracker.anchored,
                'anchor_ms': (time.monotonic()-anchor_tick)*1000.,
                'inference_ms': (infer_ended-infer_started)*1000.,
                'finished_monotonic_s': time.monotonic()}
        if self.flow and selected is not None:
            box = [v*s for v,s in zip(selected['bbox'],(image.shape[1]/float(width),image.shape[0]/float(height))*2)]
            flow_tick = time.monotonic()
            self.flow.observe(image,timestamp_ms,box)
            flow_info['seed_ms'] = (time.monotonic()-flow_tick)*1000.
        end = time.monotonic()
        inference_ms = (infer_ended-infer_started)*1000.
        self.row_constants = {
            'source_size': [width, height], 'input_shape': list(self.engine.input_shape),
            'engine_name': self.engine_name, 'selection_threshold': self.selector.min_confidence,
            'tracker_name': self.tracker_name, 'optical_flow_roi': dict(flow_info),
            'detector_blur_sigma': self.detector_blur_sigma,
            'calibration': self.calibration_info or (self.calibration.to_dict() if self.calibration else None),
            'pipelined': self.pipeline, 'gpu_preprocess': self.gpu_preprocess, 'control_eligible': False}
        if absorbed:
            return {'absorbed': True, 'timestamp_ms': timestamp_ms, 'detector_update': self.detector_update}, image
        if self.ball_tracker is not None:
            self.last_output_ms = timestamp_ms
        if self.ball_tracker is not None:
            extra.update(observation_source='detector', detector_update=self.detector_update)
            self.detector_update = None
        return dict(extra, **{'timestamp_ms': timestamp_ms, 'state': state, 'selected': selected,
                'target_found': selected is not None, 'motion': motion, 'angular_motion': angular,
                'source_size': [width, height], 'input_shape': list(self._input_shape(job['detector_engine'])),
                'engine_name': self.crop_engine_name if job['detector_engine'] == 'crop' else self.engine_name,
                'selection_threshold': self.selector.min_confidence,
                'tracker_name': self.tracker_name,
                'optical_flow_roi': flow_info,
                'detector_blur_sigma': self.detector_blur_sigma,
                'calibration': self.calibration_info or (self.calibration.to_dict() if self.calibration else None),
                'detector_region': {'mode': region_mode, 'bbox_source_px': list(crop),
                                    'engine': job['detector_engine']},
                'detector_diagnostics': {'raw_max_ball_score': float(raw[0,36,:].max()),
                    'before_tracker': detector_source, 'after_tracker': detections,
                    'model_observations': detector_observations},
                'timings_ms': {'preprocess': job['preprocess_ms'], 'inference_with_copies': inference_ms,
                    'decode': (decoded-finish_start)*1000., 'tracker': (tracked-decoded)*1000.,
                    'motion_geometry': (end-tracked)*1000., 'tracking_motion_geometry': (end-finish_start)*1000.,
                    'total': job['preprocess_ms'] + inference_ms + (end-finish_start)*1000.},
                'pipelined': self.pipeline, 'gpu_preprocess': self.gpu_preprocess,
                'control_eligible': False}), image

    def track(self, frame, timestamp_ms):
        """Between detections: (row, None) for this frame from the tracker, or None.

        The row has the detector row's fields; selected comes from the tracker (observation_source
        'tracker'), motion and angle are updated from it, and detector_diagnostics is empty because
        no detector ran on this frame. None when the tracker has no recent anchor or rejects the match.
        """
        from nano_desktop.angular_motion import estimate_angular_motion
        if self.ball_tracker is None or self.last_selected is None or self.row_constants is None:
            return None
        if self.touch_selection is not None and not self.touch_selection.is_current(self.last_selected):
            return None
        if self.last_output_ms is not None and timestamp_ms <= self.last_output_ms:
            return None
        start = time.monotonic()
        result = self.ball_tracker.track(frame, timestamp_ms)
        self.tracking_counts[result['reason']] = self.tracking_counts.get(result['reason'], 0) + 1
        if not result['accepted']:
            return None
        tracked = time.monotonic()
        height, width = frame.shape[:2]
        selected = {k: v for k, v in self.last_selected.items() if k != 'state'}
        selected.update(bbox=result['bbox'], center_px=result['center_px'], observation_source='tracker',
                        tracker_score=result['score'])
        motion = self.motion.update(timestamp_ms, selected, (width, height))
        angular = estimate_angular_motion(timestamp_ms, selected, motion, self.calibration,
            calibration_id=self.calibration_info['sha256'] if self.calibration_info else None)
        if self.region:
            self.region.observe(timestamp_ms, selected, motion)
        if self.crop_policy is not None:
            self.crop_policy.observe(timestamp_ms, result['center_px'], self.ball_tracker.box_size,
                                     self.ball_tracker.velocity())
        self.last_output_ms = timestamp_ms
        end = time.monotonic()
        row = dict(self.row_constants)
        row.update({'timestamp_ms': timestamp_ms, 'state': self.last_selected['state'], 'selected': selected,
                    'target_found': True, 'motion': motion, 'angular_motion': angular,
                    'observation_source': 'tracker', 'ball_tracking': result,
                    'detector_update': self.detector_update,
                    'detector_region': {'mode': 'between_detections', 'bbox_source_px': None},
                    'detector_diagnostics': {'raw_max_ball_score': None, 'before_tracker': [],
                                             'after_tracker': [], 'model_observations': []},
                    'timings_ms': {'preprocess': 0., 'inference_with_copies': 0., 'decode': 0., 'tracker': 0.,
                                   'between_detections': (tracked-start)*1000.,
                                   'motion_geometry': (end-tracked)*1000.,
                                   'tracking_motion_geometry': (end-start)*1000., 'total': (end-start)*1000.}})
        self.detector_update = None
        return row, None

    def process(self, frame, timestamp_ms):
        job = self.prepare(frame, timestamp_ms)
        return self.finish(job, *self.infer_now(job))

    def _input_shape(self, which):
        if which != 'crop':
            return self.engine.input_shape
        return self.engine.crop_input_shape if self.pipeline else self.crop_engine.input_shape

    def close(self):
        if self.crop_engine is not None:
            self.crop_engine.close()
        self.engine.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=['nano', 'desktop'], default='nano',
                        help='nano: TensorRT engine; desktop: PyTorch YOLO26s + BoT-SORT on this computer (desktop_processor.py)')
    parser.add_argument('--engine', help='TensorRT engine (required for --backend nano)')
    parser.add_argument('--desktop-config', help='Desktop YOLO config; default configs/yolo26s_ball_botsort.json')
    parser.add_argument('--desktop-device', default='0', help='Desktop torch device, e.g. 0 or cpu')
    parser.add_argument('--tracker-config', default='configs/ball_botsort.json')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--device', help='V4L2 index/path, or auto for the UGREEN 2b89:5389 image node')
    source.add_argument('--pipeline', help='Explicit GStreamer pipeline ending in appsink max-buffers=1 drop=true sync=false')
    source.add_argument('--simulate-video', type=Path, help='Paced file; explicitly not a physical camera test')
    parser.add_argument('--size', help='Confirmed V4L2 WIDTHxHEIGHT; otherwise leave driver default')
    parser.add_argument('--fps', type=float, help='Confirmed requested V4L2 frame rate')
    parser.add_argument('--fourcc', help='Confirmed V4L2 format, e.g. MJPG; set before size/FPS')
    parser.add_argument('--capture-buffers', type=int, help='Optional driver buffer request; default preserves driver setting')
    parser.add_argument('--opencv-threads', type=int, choices=(1,2,3,4), default=3,
                        help='CPU workers for resize/blur/GMC; 3 leaves room for the capture thread')
    parser.add_argument('--seconds', type=float, default=0, help='0 runs until interrupted or source ends')
    parser.add_argument('--max-age-ms', type=float, default=500.)
    parser.add_argument('--threshold', type=float, default=.5)
    parser.add_argument('--records', type=Path, required=True, help='New JSONL file, never overwritten')
    parser.add_argument('--roi', action='store_true', help='Experimental target crop; full scan every 750 ms, fallback after 500 ms gap')
    parser.add_argument('--flow-roi', action='store_true', help='Experimental sparse target-flow crop proposal; YOLO still confirms every frame')
    parser.add_argument('--detector-blur-sigma', type=float, default=0., help='Optional model-image Gaussian smoothing, 0 disables; screen-texture experiment')
    geometry = parser.add_mutually_exclusive_group()
    geometry.add_argument('--calibration', type=Path)
    geometry.add_argument('--photo-profile', type=Path, help='Explicit unverified GH5 photo estimate for fixed-focal HDMI input')
    parser.add_argument('--photo-mapping', choices=['center_crop','full_frame_resize'])
    parser.add_argument('--focal-mm', type=float)
    parser.add_argument('--capture-mode')
    parser.add_argument('--port', type=int, default=8878, help='Local preview; 0 disables JPEG/server')
    parser.add_argument('--touch-select', action='store_true', help='Show COCO candidates on the local preview until tapped')
    parser.add_argument('--touch-ui', choices=['browser', 'native'], default='browser',
                        help='Show touch selection in a web browser or a fullscreen GTK window')
    parser.add_argument('--profile-capture', action='store_true', help='Bounded 80x45 grayscale probe for optical latency measurements')
    parser.add_argument('--diagnostics-dir', type=Path, help='Save up to 5 original PNG frames and their observations')
    parser.add_argument('--probe-image', type=Path, help='One static-image model probe before opening capture; writes .probe.json')
    parser.add_argument('--gimbal', choices=['off', 'dry-run', 'observe', 'serial'], default='off',
                        help='dry-run: plan pan TARGET lines, no serial port; observe: read the real pan angle '
                             'with the axis disabled and ESTOP latched; serial: enable the axis and send the active line')
    parser.add_argument('--gimbal-print', action='store_true',
                        help='Print one line per frame: ball confidence, off-centre angle, error, lead and command')
    parser.add_argument('--status-interval-s', type=float, default=1.,
                        help='Print a tracking status line this often (ball, error, angles, lead, rate); 0 prints '
                             'the plain progress line every 10 frames instead')
    parser.add_argument('--pan-figure', choices=('on', 'off'), default='on',
                        help='After a run with a motor log, save <records>.accel.png: commanded and actual pan '
                             'acceleration with angle and velocity (pan_figure.py; needs matplotlib)')
    parser.add_argument('--gimbal-port', default='auto', help='STM32 ST-LINK serial device; auto finds it')
    parser.add_argument('--motor-supply-v', type=float, default=12., help='Actual motor supply voltage for CONFIG')
    parser.add_argument('--motor-pole-pairs', type=int, default=11)
    parser.add_argument('--motor-allow-weak', action='store_true', help='Accept a weak encoder magnet (tested rigs only)')
    parser.add_argument('--motor-pos-p', type=float, default=20., help='Serial: position P (camera-mounted step test)')
    parser.add_argument('--motor-vel-p', type=float, default=1., help='Serial: velocity P')
    parser.add_argument('--motor-vel-i', type=float, default=1., help='Serial: velocity I (8 oscillated with the camera)')
    parser.add_argument('--motor-speed-rad-s', type=float, default=8., help='Serial: firmware LIMIT speed (rad/s)')
    parser.add_argument('--pipeline-inference', action='store_true',
                        help='nano: run TensorRT in a worker thread so the GPU infers frame k while the CPU '
                             'prepares k+1 and finishes k-1 (ROI then uses the result one frame older)')
    parser.add_argument('--track-between', action='store_true',
                        help='nano, with --pipeline-inference: follow the ball in every new frame with a template '
                             'tracker (ball_tracker.py) while the GPU detects; rows come at the camera rate and '
                             'each detection re-anchors the tracker')
    parser.add_argument('--track-template-px', type=int, default=40, help='--track-between: template size (longer side)')
    parser.add_argument('--track-min-score', type=float, default=.6, help='--track-between: minimum correlation')
    parser.add_argument('--track-gray', action='store_true', help='--track-between: correlate grayscale (faster)')
    parser.add_argument('--track-max-age-ms', type=float, default=200.,
                        help='--track-between: no tracker rows once the newest detection is older than this')
    parser.add_argument('--crop-engine', help='nano, with --gpu-preprocess: smaller TensorRT engine for a square crop '
                        'around the predicted ball; the main engine still scans the full frame periodically')
    parser.add_argument('--crop-scale', type=float, default=2.5, help='--crop-engine: crop side / ball size')
    parser.add_argument('--crop-full-scan-ms', type=float, default=750.,
                        help='--crop-engine: a full-frame detection with the main engine at least this often')
    parser.add_argument('--gpu-preprocess', action='store_true',
                        help='nano: resize/letterbox on the GPU (NVRTC kernel, OpenCV INTER_AREA weights) instead of '
                             'cv2.resize + float tensor on the CPU; verify with verify_gpu_preprocess.py')
    parser.add_argument('--motor-poll-hz', type=float, default=30.,
                        help='observe/serial: POS polls per second (1-50); faster polls interpolate '
                             'motor_pan(t_e) more accurately while the pan moves')
    gimbal_bridge = load_sibling('gimbal_bridge')
    gimbal_bridge.add_pan_arguments(parser)
    arm_tracking = load_sibling('arm_tracking')
    arm_tracking.add_arm_arguments(parser)
    args = parser.parse_args()
    desktop = None
    if args.backend == 'nano' and not args.engine:
        parser.error('--backend nano requires --engine')
    if args.touch_select and (args.backend != 'nano' or args.flow_roi or
                              (args.touch_ui == 'browser' and not args.port)):
        parser.error('--touch-select needs the Nano backend, excludes --flow-roi, and needs a port in browser mode')
    if args.touch_ui == 'native' and not args.touch_select:
        parser.error('--touch-ui native requires --touch-select')
    if args.pipeline_inference and args.backend != 'nano':
        parser.error('--pipeline-inference applies to the TensorRT (nano) backend only')
    if args.track_between and (args.backend != 'nano' or not args.pipeline_inference or args.flow_roi):
        parser.error('--track-between needs --backend nano and --pipeline-inference, and excludes --flow-roi')
    if args.crop_engine and (args.backend != 'nano' or not args.gpu_preprocess or args.flow_roi):
        parser.error('--crop-engine needs --backend nano and --gpu-preprocess, and excludes --flow-roi')
    if args.crop_engine and (args.crop_scale < 1.2 or not args.crop_full_scan_ms > 0):
        parser.error('--crop-scale must be >= 1.2 and --crop-full-scan-ms positive')
    if args.gpu_preprocess and args.backend != 'nano':
        parser.error('--gpu-preprocess applies to the TensorRT (nano) backend only')
    if args.gpu_preprocess and args.detector_blur_sigma:
        parser.error('--detector-blur-sigma runs on the CPU; drop it or --gpu-preprocess')
    if args.backend == 'desktop':
        if args.roi or args.flow_roi or args.probe_image:
            parser.error('--backend desktop processes the full frame; --roi, --flow-roi and --probe-image are Nano-only')
        desktop = load_sibling('desktop_processor')
        desktop.alias_nano_desktop()  # photo binding / calibration helpers use the original toad_vision modules
    if args.flow_roi and not args.roi:
        parser.error('--flow-roi requires --roi')
    if not 0 <= args.threshold <= 1 or not math.isfinite(args.max_age_ms) or args.max_age_ms <= 0 or not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('Invalid threshold, age or duration')
    if args.records.exists():
        parser.error('Choose a new records file')
    if not math.isfinite(args.status_interval_s) or args.status_interval_s < 0:
        parser.error('--status-interval-s must be 0 or positive')
    if not math.isfinite(args.detector_blur_sigma) or not 0 <= args.detector_blur_sigma <= 3:
        parser.error('Detector smoothing sigma must be finite and in [0,3]')
    size = None
    if args.size:
        try:
            size = tuple(int(v) for v in args.size.lower().split('x'))
            if len(size) != 2 or min(size) <= 0:
                raise ValueError()
        except ValueError:
            parser.error('--size must be positive WIDTHxHEIGHT')
    if args.fourcc and len(args.fourcc) != 4:
        parser.error('--fourcc must have four characters')
    if args.fps is not None and (not math.isfinite(args.fps) or args.fps <= 0):
        parser.error('--fps must be positive')
    if args.capture_buffers is not None and args.capture_buffers <= 0:
        parser.error('--capture-buffers must be positive')
    if args.device is None and any(v is not None for v in (size,args.fps,args.fourcc,args.capture_buffers)):
        parser.error('V4L2 format options require --device; specify GStreamer caps in --pipeline')
    if args.device is not None:
        if args.device == 'auto':
            from capture_devices import discover, choose_ugreen
            try:
                args.device = choose_ugreen(discover())
            except ValueError as error:
                parser.error(str(error))
        device_path = Path('/dev/video' + args.device) if args.device.isdigit() else Path(args.device)
        if not device_path.exists():
            parser.error('Capture device does not exist: ' + str(device_path))
        print('Capture node: ' + str(device_path), flush=True)
    calibration = None
    if args.calibration:
        if args.focal_mm is None or not args.capture_mode:
            parser.error('Calibration requires explicit --focal-mm and --capture-mode matching the camera')
        from nano_desktop.geometry import load_calibration
        calibration = load_calibration(args.calibration, args.focal_mm, args.capture_mode)
    photo_binding = None
    if args.photo_profile:
        if args.focal_mm is None or not args.photo_mapping or not args.capture_mode:
            parser.error('Photo estimate requires --focal-mm, --photo-mapping and --capture-mode; keep zoom fixed')
        photo_binding = LivePhotoBinding(json.loads(args.photo_profile.read_text()), args.focal_mm,
                                         args.photo_mapping, args.capture_mode)
    elif args.photo_mapping:
        parser.error('--photo-mapping requires --photo-profile')
    pan_config = None
    if args.gimbal != 'off':
        if args.gimbal == 'serial' and args.pan_sign is None:
            parser.error('--gimbal serial requires an explicit --pan-sign (check it first with --gimbal observe)')
        try:
            pan_config = gimbal_bridge.config_from_args(args)
        except ValueError as error:
            parser.error(str(error))
        if args.gimbal == 'serial' and (not 0 < args.motor_speed_rad_s <= 8 or
                                        pan_config.max_rate_rad_s > args.motor_speed_rad_s):
            parser.error('--pan-max-rate-deg-s must not exceed --motor-speed-rad-s (<= 8): '
                         'the board rejects faster rates and the link would ESTOP')
        if not 1 <= args.motor_poll_hz <= 50:
            parser.error('--motor-poll-hz must be 1-50')
        if args.gimbal != 'dry-run' and any(Path(str(args.records) + suffix).exists()
                                            for suffix in ('.motor.jsonl', '.commands.jsonl')):
            parser.error('Choose a new records file; its .motor.jsonl or .commands.jsonl sidecar already exists')
    arm_config = None
    if args.arm != 'off':
        if args.gimbal != 'off':
            parser.error('--arm (three-axis Teensy arm) and --gimbal (one-axis STM32 pan) exclude each other')
        try:
            arm_config = arm_tracking.config_from_args(args)
        except ValueError as error:
            parser.error(str(error))
    cv2.setNumThreads(args.opencv_threads)
    selection = None
    if args.touch_select:
        from touch_selection import TouchSelection
        selection = TouchSelection(args.max_age_ms)
    if args.touch_ui == 'native':
        native = load_sibling('native_preview').NativePreview(selection, args.max_age_ms)
        native.run(lambda: run_live(args, desktop, selection, size, calibration, photo_binding,
                                    gimbal_bridge, pan_config, arm_tracking, arm_config, native=native))
    else:
        # The native window handles these signals through GTK's stop event.
        if pan_config is not None or arm_config is not None:
            signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(128 + signum))
        run_live(args, desktop, selection, size, calibration, photo_binding,
                 gimbal_bridge, pan_config, arm_tracking, arm_config)


def run_live(args, desktop, selection, size, calibration, photo_binding,
             gimbal_bridge, pan_config, arm_tracking, arm_config, native=None):
    if desktop is not None:
        print('Loading desktop PyTorch YOLO backend...', flush=True)
        processor = desktop.DesktopProcessor(args.desktop_config, args.threshold, calibration, photo_binding,
                                             args.detector_blur_sigma, args.desktop_device)
        args.engine, args.tracker_config = str(processor.model_path), str(processor.config_path)  # hashed in metadata
    else:
        print('Loading TensorRT engine...', flush=True)
        processor = Processor(args.engine, args.tracker_config, args.threshold, calibration, roi=args.roi, photo_binding=photo_binding,detector_blur_sigma=args.detector_blur_sigma,flow_roi=args.flow_roi,
                              pipeline=args.pipeline_inference, gpu_preprocess=args.gpu_preprocess,
                              ball_tracker=make_ball_tracker(args), crop_engine_path=args.crop_engine,
                              crop_scale=args.crop_scale, crop_full_scan_ms=args.crop_full_scan_ms,
                              touch_selection=selection)
    reader = None
    capture = None
    preview = native
    bridge = None
    arm = None
    touch_serial = args.touch_select and args.gimbal == 'serial'
    bridge_target = None
    bridge_started = False
    bridge_faulted = False
    motor_segment = 0
    last_preview_s = -math.inf
    last_target_s = None
    pan_metrics = load_sibling('pan_metrics')
    run_metrics = pan_metrics.RunMetrics(name=args.records.name)
    status = pan_metrics.LiveStatus(args.status_interval_s) if args.status_interval_s > 0 else None
    interrupted = False
    try:
        def prepare_touch_bridge():
            nonlocal bridge, motor_segment
            resume = motor_segment > 0
            motor_segment += 1
            bridge = open_bridge(args, gimbal_bridge, pan_config, target_id='touch-{}'.format(motor_segment),
                                 resume=resume)

        if touch_serial:
            prepare_touch_bridge()
        elif pan_config is not None:
            bridge = open_bridge(args, gimbal_bridge, pan_config)
        print('Warming the detector before opening capture...', flush=True)
        processor.warmup()
        if native is not None and native.stopped.is_set():
            return
        if arm_config is not None:  # after the warmup: the TensorRT load stalled serial writes past 0.2 s
            print('Arm {}: {}'.format(args.arm, {'dry-run': 'simulated arm, no serial port',
                  'observe': 'reading the joints; every axis disabled, ESTOP latched',
                  'serial': 'setting up from saved calibrations; the motors enable at the first fresh target'}[args.arm]),
                  flush=True)
            arm = arm_tracking.open_arm(arm_config, args.arm, lambda: processor.calibration, port=args.arm_port,
                                        log_path=str(args.records) + '.arm.csv',
                                        echo=arm_tracking.echo_decision if args.arm_print else None)
            if native is not None and native.stopped.is_set():
                return
            arm.start(wait_for_target=args.arm_wait_for_target)
        if args.probe_image:
            from vision import decode_one2one
            probe_frame = cv2.imread(str(args.probe_image))
            if probe_frame is None:
                raise ValueError('Cannot read --probe-image')
            probe_view, tensor, transform = prepare_frame(probe_frame, processor.engine.input_shape,processor.detector_blur_sigma)
            probe_raw = processor.engine.infer(tensor)
            probe_result = {'image':str(args.probe_image), 'engine':args.engine,
                'engine_sha256':file_sha256(args.engine), 'image_sha256':file_sha256(args.probe_image),
                'raw_max_ball_score':float(probe_raw[0,36,:].max()),
                'detections':decode_one2one(probe_raw,transform,probe_view.shape[1],probe_view.shape[0],confidence=.001)}
            Path(str(args.probe_image)+'.probe.json').write_text(json.dumps(probe_result,indent=2)+'\n')
        pace = None
        if args.device is not None:
            device = int(args.device) if args.device.isdigit() else args.device
            capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
            if args.fourcc:
                capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc.upper()))
            if size:
                capture.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
                capture.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
            if args.fps:
                capture.set(cv2.CAP_PROP_FPS, args.fps)
            if args.capture_buffers:
                capture.set(cv2.CAP_PROP_BUFFERSIZE, args.capture_buffers)
        elif args.pipeline:
            capture = cv2.VideoCapture(args.pipeline, cv2.CAP_GSTREAMER)
        else:
            capture = cv2.VideoCapture(str(args.simulate_video))
            pace = capture.get(cv2.CAP_PROP_FPS)
            if not math.isfinite(pace) or pace <= 0:
                raise ValueError('Simulation video needs a valid frame rate')
        if not capture.isOpened():
            capture.release()
            raise RuntimeError('Cannot open source; check camera, format and GStreamer support')
        properties = capture_properties(capture)
        if args.touch_select and args.device is not None:
            check_touch_capture(properties, size, args.fps, args.fourcc, args.capture_buffers)
        if args.port and native is None:
            from live_preview import Preview
            preview = Preview(args.port, args.max_age_ms, selection=selection)
        probe = None
        if args.profile_capture:
            from latency_probe import CaptureProbe
            probe = CaptureProbe()
            if preview:
                preview.probe = probe
        args.records.parent.mkdir(parents=True, exist_ok=True)
        start = time.monotonic()
        reader = LatestCapture(capture, pace, probe=probe)
        runtime_files = ('realtime.py', 'live_preview.py', 'live_preview.html', 'trt_runtime.py', 'vision.py', 'tracking.py')
        if native is not None:
            runtime_files += ('native_preview.py',)
        after, count, dropped = -1, 0, 0
        costs = deque(maxlen=300)
        completions = deque(maxlen=30)
        with args.records.open('x') as records:
            records.write(json.dumps({'type': 'metadata', 'simulation': pace is not None,
                'backend': args.backend, 'processor_metadata': getattr(processor, 'metadata', None),
                'engine_sha256': file_sha256(args.engine),
                'input_shape': list(processor.engine.input_shape), 'threshold': args.threshold,
                'tracker_config': json.loads(Path(args.tracker_config).read_text()),
                'command_options': {k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()},
                'capture_reported_properties': properties,
                'capture_mode': args.capture_mode, 'focal_mm': args.focal_mm,
                'capture_device': args.device, 'simulation_source': str(args.simulate_video) if args.simulate_video else None,
                'calibration_sha256': file_sha256(args.calibration) if args.calibration else None,
                'photo_profile_sha256': file_sha256(args.photo_profile) if args.photo_profile else None,
                'photo_mapping': args.photo_mapping,
                'runtime': {'python': __import__('platform').python_version(), 'numpy': np.__version__, 'opencv': cv2.__version__},
                'runtime_file_sha256': {name: file_sha256(Path(__file__).with_name(name))
                    for name in runtime_files},
                'capture_timestamp_basis': 'host monotonic after read; exposure/driver buffering unmeasured',
                'max_age_ms': args.max_age_ms, 'roi_enabled': args.roi, 'queue_capacity': 1, 'control_eligible': False,
                'gimbal': bridge.metadata if bridge else {'mode': 'off'},
                'arm': arm.metadata if arm else {'mode': 'off'},
                'gimbal_enable_on_selection': touch_serial}) + '\n')
            run_metrics.metadata = {'command_options': {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()}}
            if bridge and not touch_serial:
                bridge.start()  # observe: begin POS polling; serial: ENABLE, then poll and send
            def close_touch_bridge():
                nonlocal bridge, bridge_target, bridge_started, bridge_faulted
                if bridge is not None:
                    bridge.close()
                    link = getattr(bridge, 'link', None)
                    if link is not None and link.stopped_reason is not None:
                        bridge_faulted = True
                        print('Touch tracking: motor fault latched; start a new run after checking the board.', flush=True)
                    bridge = bridge_target = None
                    bridge_started = False

            def emit(row, image, frame, sequence, arrived, capture_metrics, processing_started, dropped):
                """Freshness, planner, records and preview for one finished frame (both loop modes)."""
                nonlocal count, bridge, bridge_target, bridge_started, last_preview_s, last_target_s
                if native is not None and native.stopped.is_set():
                    return
                row.update(sequence=sequence, capture_monotonic_s=arrived, skipped_frames=dropped,
                           simulation=pace is not None)
                completed = time.monotonic()
                completions.append(completed)
                row['result_rate_hz'] = (len(completions)-1)/(completions[-1]-completions[0]) if len(completions)>1 else None
                repeated = capture_metrics.get('repeated_frames', 0)
                row = fresh_state(row, completed, args.max_age_ms, frozen=repeated >= FROZEN_REPEATS)
                row['capture_repeated_frames'] = repeated
                row['capture_driver_monotonic_s'] = capture_metrics.get('driver_s')
                if selection is not None:
                    if not row['fresh']:
                        selection.suspend()
                        row['touch_candidates'] = []
                    selected = row['selected']
                    if selected is not None and not selection.is_current(selected):
                        row = fresh_state(row, completed, args.max_age_ms, frozen=True)
                        row.update(state='choosing', stale_reason='selection_cleared')
                        selected = None
                    if selected is not None:
                        last_target_s = arrived
                    elif row['fresh'] and 'touch_candidates' in row and selection.class_id() is None:
                        selection.remember(row, frame)
                    row['touch_target'] = selection.snapshot()
                    if touch_serial:
                        target_id = selected['logical_target_id'] if selected else None
                        if bridge_target is not None and bridge_target != target_id:
                            close_touch_bridge()
                        if bridge is not None and target_id is not None and not bridge_started and selection.is_current(selected):
                            bridge.start()
                            bridge_target = target_id
                            bridge_started = True
                if bridge and (not touch_serial or bridge_started):
                    row['gimbal'] = bridge.update(row, time.monotonic())
                if arm:
                    row['arm'] = arm.update(row, time.monotonic(),
                                            target_ok=selection is None or selection.is_current(row['selected']),
                                            idle=selection is not None and row.get('touch_target') is None)
                row['capture_read_ms'] = capture_metrics['read_call_ms']
                row['capture_grab_ms'] = capture_metrics.get('grab_ms')
                row['capture_decode_ms'] = capture_metrics.get('decode_ms')
                row['queue_wait_ms'] = (processing_started-arrived)*1000.
                row['processing_completed_monotonic_s'] = completed
                if preview:
                    if selection is not None and (native is not None or completed - last_preview_s >= 1. / 15.):
                        preview.publish(frame, row)
                        last_preview_s = completed
                    elif selection is None and image is not None:
                        preview.publish(image, row)
                if selection is None:
                    row['preview_completed_monotonic_s'] = time.monotonic()
                    row['preview_encode_publish_ms'] = (row['preview_completed_monotonic_s']-completed)*1000.
                    if probe:
                        probe.result(row)
                records.write(json.dumps(row, allow_nan=False)+'\n')
                records.flush()
                diagnostic_requested = args.diagnostics_dir and (args.diagnostics_dir/'request').is_file()
                if args.diagnostics_dir and (count in (30,60,90,120,150) or diagnostic_requested):
                    args.diagnostics_dir.mkdir(parents=True, exist_ok=True)
                    stem = args.diagnostics_dir / ('capture-%06d'%sequence)
                    cv2.imwrite(str(stem)+'.png', frame)
                    Path(str(stem)+'.json').write_text(json.dumps(row,indent=2)+'\n')
                    if diagnostic_requested:
                        (args.diagnostics_dir/'request').unlink()
                costs.append(row['timings_ms']['total'])
                count += 1
                sample = pan_metrics.frame_sample(row)
                run_metrics.add(sample)
                if status is not None:
                    line = status.add(sample, time.monotonic())
                    if line:
                        print(line, flush=True)
                elif count % 10 == 0:
                    print('Processed {}, skipped {}, {:.2f} results/s, p50 {:.1f}ms, host age {:.1f}ms'.format(
                        count, dropped, count/(time.monotonic()-start), float(np.median(costs)), row['host_frame_age_ms']), flush=True)
            pending = None  # pipeline mode: (job, frame, sequence, arrived, capture_metrics, processing_started, dropped)
            infer_ema = prep_ema = 0.  # pipeline mode: smoothed inference and prepare durations, s
            def finish_frame(job, result, arrived, metrics):
                if selection is not None:
                    job['touch_fresh'] = (time.monotonic() - arrived <= selection.max_age_s
                                          and metrics.get('repeated_frames', 0) < FROZEN_REPEATS)
                return processor.finish(job, *result)

            def finish_pending():
                job, frame_, *meta = pending
                row_, image_ = finish_frame(job, processor.collect(), meta[1], meta[2])
                if not row_.get('absorbed'):  # --track-between: a newer tracker row was already emitted
                    emit(row_, image_, frame_, *meta)
            try:
                while ((native is None or not native.stopped.is_set())
                       and (not args.seconds or time.monotonic()-start < args.seconds)):
                    if touch_serial and bridge_started:
                        now = time.monotonic()
                        if now - last_target_s > selection.max_age_s:
                            selection.suspend()
                            close_touch_bridge()
                        elif selection.tracking_id() != bridge_target:
                            close_touch_bridge()
                    if touch_serial and not bridge_faulted and bridge is None and selection.tracking_id() is not None:
                        prepare_touch_bridge()
                    # --track-between polls so a finished detection is collected and the GPU refilled promptly.
                    packet = reader.get(after, timeout=.004) if args.track_between or selection else reader.get(after)
                    if packet is None:
                        if args.track_between and pending is not None and not processor.result_ready() \
                                and not reader.ended:
                            continue  # GPU still busy and no new frame yet
                        if pending is not None:  # no newer frame: finish the frame in flight now
                            finish_pending()
                            pending = None
                        if reader.ended:
                            if reader.error:
                                raise RuntimeError(reader.error)
                            break
                        if bridge and (not touch_serial or bridge_started):
                            bridge.tick(time.monotonic())  # velocity path: stop when frames stop
                        if arm:
                            arm.tick(time.monotonic())
                        continue
                    sequence, arrived, frame, capture_metrics = packet
                    if size and (frame.shape[1],frame.shape[0]) != size:
                        raise ValueError('Actual source dimensions differ from requested --size')
                    dropped += sequence - after - 1
                    after = sequence
                    processing_started = time.monotonic()
                    if args.track_between:
                        # GPU: detect the newest frame whenever it is free. CPU: finish a ready detection
                        # (re-anchors the tracker), then track this frame and emit it right away.
                        finished = None
                        if pending is not None and processor.result_ready():
                            finished, pending = (pending, processor.collect()), None
                        if pending is None:  # refill the GPU first, then do the CPU work of the finished frame
                            job = processor.prepare(frame, (arrived-start)*1000.)
                            processor.submit(job)
                            pending = (job, frame, sequence, arrived, capture_metrics, processing_started, dropped)
                        if finished is not None:
                            (fjob, fframe, *fmeta), fresult = finished
                            row, image = finish_frame(fjob, fresult, fmeta[1], fmeta[2])
                            if not row.get('absorbed'):
                                emit(row, image, fframe, *fmeta)
                        tracked = processor.track(frame, (arrived-start)*1000.)
                        if tracked is not None:
                            emit(tracked[0], tracked[1], frame, sequence, arrived, capture_metrics,
                                 processing_started, dropped)
                    elif args.pipeline_inference:
                        # CPU: prepare frame k; GPU: frame k runs while the CPU finishes frame k-1.
                        job = processor.prepare(frame, (arrived-start)*1000.)
                        previous, result = pending, None
                        if previous is not None:
                            result = processor.collect()
                            infer_ema = .8*infer_ema + .2*(result[2]-result[1]) if infer_ema else result[2]-result[1]
                        prep_ema = .8*prep_ema + .2*job['preprocess_ms']/1000. if prep_ema else job['preprocess_ms']/1000.
                        processor.submit(job)
                        submitted = time.monotonic()
                        pending = (job, frame, sequence, arrived, capture_metrics, processing_started, dropped)
                        if previous is not None:
                            pjob, pframe, *pmeta = previous
                            row, image = finish_frame(pjob, result, pmeta[1], pmeta[2])
                            emit(row, image, pframe, *pmeta)
                        # Just-in-time grab: read the next frame only when the GPU is about to be free, so the
                        # frame does not age while waiting for it (prepare takes prep_ema before submit).
                        if infer_ema:
                            wait = submitted + infer_ema - prep_ema - .003 - time.monotonic()
                            if wait > 0:
                                time.sleep(min(wait, .2))
                    elif selection is not None:
                        job = processor.prepare(frame, (arrived-start)*1000.)
                        row, image = finish_frame(job, processor.infer_now(job), arrived, capture_metrics)
                        emit(row, image, frame, sequence, arrived, capture_metrics, processing_started, dropped)
                    else:
                        row, image = processor.process(frame, (arrived-start)*1000.)
                        emit(row, image, frame, sequence, arrived, capture_metrics, processing_started, dropped)
            except KeyboardInterrupt:
                # Ctrl+C ends the run like the end of the source: summary and tracking report are still
                # written; the finally block sends ESTOP right after (the frame in flight is dropped).
                interrupted = True
                print('\nStopping (Ctrl+C)...', flush=True)
            if pending is not None and not interrupted and (native is None or not native.stopped.is_set()):
                finish_pending()
                pending = None
            elapsed = time.monotonic()-start
            summary = {'type': 'summary', 'processed': count, 'skipped_frames': dropped, 'wall_seconds': elapsed,
                'interrupted': interrupted,
                'results_per_second': count/elapsed, 'simulation': pace is not None,
                'scope': 'Host read completion to result; not exposure-to-output latency',
                'gimbal': bridge.summary() if bridge else None,
                'arm': arm.summary() if arm else None,
                'ball_tracking': dict(getattr(processor, 'tracking_counts', None) or {}) or None}
            records.write(json.dumps(summary)+'\n')
            print('Processed {} frames in {:.1f} s ({:.1f} results/s), skipped {}{}; records in {}'.format(
                count, elapsed, count/elapsed if elapsed else 0., dropped,
                ', {} pan commands sent'.format(summary['gimbal'].get('sent_commands')) if summary['gimbal'] else '',
                args.records), flush=True)
    finally:
        if arm:
            arm.close()  # glide back to rest, release, ESTOP
        if bridge:
            bridge.close()  # observe/serial: stop threads and send ESTOP before anything else
        if reader:
            reader.close()
        elif capture is not None:
            capture.release()
        if preview:
            preview.close()
        processor.close()
    # After ESTOP and closing the devices: the tracking report of this run.
    if run_metrics.samples:
        try:
            motor_log = Path(str(args.records) + '.motor.jsonl')
            report = run_metrics.summary(pan_metrics.read_motor(str(motor_log)) if motor_log.exists() else None)
            pan_metrics.add_latency(report, args.records)
            pan_metrics.add_smoothness(report, args.records)
            Path(str(args.records) + '.metrics.json').write_text(json.dumps(report, indent=2) + '\n')
            print('\n' + pan_metrics.format_report(report), flush=True)
            print('Saved {}.metrics.json (compare runs: python3 pan_metrics.py results/gh5-live-*.jsonl)'.format(args.records),
                  flush=True)
        except Exception as error:  # the report must never hide how the run ended
            print('Tracking report failed: {}'.format(error), flush=True)
    if args.pan_figure == 'on' and Path(str(args.records) + '.motor.jsonl').exists():
        try:
            figure = load_sibling('pan_figure').save(args.records)
            if figure:
                print('Saved {} (commanded vs actual acceleration; python3 pan_figure.py --help)'.format(figure),
                      flush=True)
        except Exception as error:
            print('Acceleration figure failed: {}'.format(error), flush=True)


if __name__ == '__main__':
    main()
