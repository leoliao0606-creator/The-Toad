"""Laptop processor for realtime.py --backend desktop.

Replaces only the Nano TensorRT / vendored-tracker Processor with the original
toad_vision YOLO backend (PyTorch YOLO26s + ultralytics BoT-SORT, coupled
detection and tracking). Capture, freshness, the pan planner and link, preview
and records stay the realtime.py code. nano_desktop.* is the Nano's Python 3.6
translation of toad_vision, so on the laptop it is aliased to the original
modules and realtime.py's photo binding and calibration helpers resolve to them.

Differences from the Nano processor, recorded in each row:
- no target-region crop or flow ROI (full frame at the config width);
- detection and tracking are one ultralytics call: no separate tracker time and
  no pre-tracker detection list; raw_max_ball_score is the highest reported
  sports-ball confidence at or above the detector threshold, not a raw logit.
"""
import importlib
import json
from pathlib import Path
import sys
import time
import types

import cv2

SHARED_MODULES = ('types', 'geometry', 'selection', 'motion', 'angular_motion', 'photo_calibration')
ROOT = Path(__file__).resolve().parents[2]


def alias_nano_desktop():
    """Point nano_desktop.* at the original toad_vision modules (same objects)."""
    import toad_vision
    sys.modules.setdefault('nano_desktop', toad_vision)
    for name in SHARED_MODULES:
        sys.modules.setdefault('nano_desktop.' + name, importlib.import_module('toad_vision.' + name))


def _resolve(path):
    path = Path(path)
    return path if path.is_absolute() else ROOT / path


class DesktopProcessor(object):
    """Same process() contract and row schema as realtime.Processor."""

    def __init__(self, config_path=None, threshold=.5, calibration=None, photo_binding=None,
                 detector_blur_sigma=0., device='0', backend_factory=None):
        from toad_vision.motion import TargetMotion
        from toad_vision.selection import SingleBallSelector
        self.config_path = _resolve(config_path or 'configs/yolo26s_ball_botsort.json')
        config = json.loads(self.config_path.read_text())
        if config.get('backend') != 'yolo' or config.get('classes') != [32]:
            raise ValueError('Desktop live processing needs the YOLO sports-ball configuration')
        config.update(model=str(_resolve(config['model'])), tracker=str(_resolve(config['tracker'])), device=device)
        self.config = config
        self.width = int(config.get('width', 960))
        if backend_factory is None:
            from toad_vision.backends import create_backend as backend_factory
        self.backend = backend_factory(config)
        self.model_path = Path(config['model'])
        self.engine_name = '{} · PyTorch {} px'.format(self.model_path.name, config.get('imgsz', self.width))
        self.tracker_name = Path(config['tracker']).stem
        self.selector = SingleBallSelector(threshold)
        self.motion = TargetMotion()
        self.calibration = calibration
        self.photo_binding = photo_binding
        self.calibration_info = None
        self.detector_blur_sigma = float(detector_blur_sigma)
        self.previous_timestamp = None
        # realtime.py records engine.input_shape; nominal 16:9 model frame here.
        self.engine = types.SimpleNamespace(input_shape=(int(round(self.width * 9 / 16.)), self.width))
        self.metadata = dict(getattr(self.backend, 'metadata', {}), processor='desktop',
                             config_path=str(self.config_path), source_resize_width=self.width,
                             region_policy='full_frame_only')

    def warmup(self):
        """Load CUDA kernels without touching the tracker or motion state."""
        model = getattr(self.backend, 'model', None)
        if model is not None:
            import numpy as np
            frame = np.zeros(self.engine.input_shape + (3,), dtype=np.uint8)
            model.predict(frame, imgsz=self.config.get('imgsz', self.width), device=self.backend.device,
                          classes=self.config['classes'], verbose=False)

    def _reset_tracker(self):
        trackers = getattr(getattr(getattr(self.backend, 'model', None), 'predictor', None), 'trackers', None)
        for tracker in trackers or ():
            tracker.reset()

    def process(self, frame, timestamp_ms):
        from toad_vision.angular_motion import estimate_angular_motion
        from toad_vision.benchmark import _source_detection
        from toad_vision.geometry import assert_frame_geometry
        height, width = frame.shape[:2]
        if self.photo_binding:
            self.calibration, self.calibration_info = self.photo_binding.resolve(width, height)
        if self.calibration:
            assert_frame_geometry(self.calibration, width, height, self.calibration.capture_mode)
        # Same rule as the Nano: skipped capture frames break BoT-SORT's frame-step model.
        if self.previous_timestamp is not None and timestamp_ms - self.previous_timestamp > 500:
            self._reset_tracker()
        self.previous_timestamp = timestamp_ms
        start = time.monotonic()
        model_frame = cv2.resize(frame, (self.width, int(round(height * self.width / float(width)))),
                                 interpolation=cv2.INTER_AREA)
        if self.detector_blur_sigma > 0:
            model_frame = cv2.GaussianBlur(model_frame, (0, 0), self.detector_blur_sigma)
        prepared = time.monotonic()
        result = self.backend.process(model_frame, timestamp_ms)
        inferred = time.monotonic()
        sx, sy = model_frame.shape[1] / float(width), model_frame.shape[0] / float(height)
        detections = [_source_detection(d, sx, sy) for d in result.detections]
        choice = self.selector.select(result.detections)
        selected = _source_detection(choice.detection, sx, sy) if choice.detection else None
        motion = self.motion.update(timestamp_ms, selected, (width, height))
        angular = estimate_angular_motion(timestamp_ms, selected, motion, self.calibration,
                                          calibration_id=self.calibration_info['sha256'] if self.calibration_info else None)
        end = time.monotonic()
        balls = [d['confidence'] for d in detections if d['label'] == 'sports ball']
        return {'timestamp_ms': timestamp_ms, 'state': choice.state, 'selected': selected,
                'target_found': selected is not None, 'motion': motion, 'angular_motion': angular,
                'source_size': [width, height], 'input_shape': [model_frame.shape[0], model_frame.shape[1]],
                'engine_name': self.engine_name, 'selection_threshold': self.selector.min_confidence,
                'tracker_name': self.tracker_name,
                'optical_flow_roi': {'enabled': False, 'reason': 'desktop_full_frame'},
                'detector_blur_sigma': self.detector_blur_sigma,
                'calibration': self.calibration_info or (self.calibration.to_dict() if self.calibration else None),
                'detector_region': {'mode': 'full_frame', 'bbox_source_px': [0, 0, width, height]},
                'detector_diagnostics': {'raw_max_ball_score': max(balls) if balls else 0.,
                                         'raw_score_basis': 'max_reported_confidence_at_detector_threshold',
                                         'before_tracker': None, 'after_tracker': detections},
                'timings_ms': {'preprocess': (prepared - start) * 1000.,
                               'inference_with_copies': (inferred - prepared) * 1000.,
                               'decode': 0., 'tracker': 0., 'motion_geometry': (end - inferred) * 1000.,
                               'tracking_motion_geometry': (end - inferred) * 1000., 'total': (end - start) * 1000.,
                               'scope': 'inference_with_copies = coupled ultralytics detection + BoT-SORT'},
                'processor': 'desktop', 'control_eligible': False}, model_frame

    def close(self):
        self.backend.close()
