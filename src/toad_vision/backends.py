"""Interchangeable local inference backends with explicit device selection.

Baseline face association uses geometry only. The opt-in YuNet/SFace adapter
adds conservative appearance hypotheses, not guaranteed human identities.
YOLO COCO person boxes and sports-ball boxes are separate tasks from faces.
"""

from dataclasses import replace
import math
from numbers import Integral
from pathlib import Path
import time

import numpy as np

from .types import BackendResult, Detection
from .devices import resolve_torch_device, synchronize_device
from .identity import AppearanceGallery


def _iou(a, b) -> float:
    intersection = max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(
        0.0, min(a[3], b[3]) - max(a[1], b[1]))
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - intersection
    return intersection / union if union > 0 else 0.0


class IoUAssociator:
    """Greedy, one-to-one IoU association with finite missing-frame retention.

    Missing frames emit no predicted boxes. IDs are never reused within a run.
    The default retention is 15 processed frames, not 15 source seconds.
    """

    def __init__(self, iou_threshold: float = 0.3, max_missing: int = 15):
        if not math.isfinite(iou_threshold) or not 0 < iou_threshold <= 1:
            raise ValueError("IoU threshold must be in (0, 1]")
        if not isinstance(max_missing, Integral) or max_missing < 0:
            raise ValueError("Missing-frame retention must be a nonnegative integer")
        self.iou_threshold = iou_threshold
        self.max_missing = max_missing
        self._tracks: dict[int, tuple[Detection, int]] = {}
        self._next_id = 1

    def update(self, detections: list[Detection]) -> list[Detection]:
        pairs = []
        for track_id, (previous, missing) in self._tracks.items():
            for index, detection in enumerate(detections):
                overlap = _iou(previous.bbox, detection.bbox)
                if previous.label == detection.label and overlap >= self.iou_threshold:
                    pairs.append((overlap, track_id, index))
        assigned_tracks, assigned_detections, assignments = set(), set(), {}
        for _, track_id, index in sorted(pairs, reverse=True):
            if track_id not in assigned_tracks and index not in assigned_detections:
                assignments[index] = track_id
                assigned_tracks.add(track_id)
                assigned_detections.add(index)
        updated = {
            track_id: (previous, missing + 1)
            for track_id, (previous, missing) in self._tracks.items()
            if track_id not in assigned_tracks and missing + 1 <= self.max_missing
        }
        output = []
        for index, detection in enumerate(detections):
            track_id = assignments.get(index)
            if track_id is None:
                track_id = self._next_id
                self._next_id += 1
            associated = replace(detection, track_id=track_id)
            updated[track_id] = (associated, 0)
            output.append(associated)
        self._tracks = updated
        return output


def _frame_shape(frame: np.ndarray) -> tuple[int, int]:
    if (not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or
            frame.ndim != 3 or frame.shape[2] != 3 or min(frame.shape[:2]) <= 0):
        raise ValueError("Backend input must be a nonempty uint8 BGR image")
    return frame.shape[1], frame.shape[0]


def _confidence(config: dict) -> float:
    value = float(config.get("confidence", 0.5))
    if not math.isfinite(value) or not 0 <= value <= 1:
        raise ValueError("Confidence must be in [0, 1]")
    return value


def _clipped_detection(box, confidence, label, width, height, track_id=None):
    x1, y1, x2, y2 = (float(v) for v in box)
    if not all(math.isfinite(v) for v in (x1, y1, x2, y2, confidence)):
        return None
    box = (max(0.0, min(width, x1)), max(0.0, min(height, y1)),
           max(0.0, min(width, x2)), max(0.0, min(height, y2)))
    if box[2] <= box[0] or box[3] <= box[1]:
        return None
    return Detection(box, float(confidence), label, track_id)


class _FaceBackend:
    def __init__(self, config: dict):
        self.model_path = Path(config["model"]).resolve()
        self.tracker = IoUAssociator(float(config.get("association_iou", 0.3)),
                                    config.get("max_missing", 15))
        self.metadata = {
            "backend": config["backend"], "model": str(self.model_path),
            "device": "cpu", "label": "face", "association": "greedy_iou",
            "requested_device": config.get("device", "cpu"),
            "confidence": _confidence(config),
            "association_iou": self.tracker.iou_threshold,
            "max_missing": self.tracker.max_missing,
            "identity_verified": False,
        }

    def _result(self, detections, started):
        detected = time.perf_counter()
        tracks = self.tracker.update(detections)
        finished = time.perf_counter()
        return BackendResult(tracks, (detected - started) * 1000,
                             (finished - detected) * 1000)

    def close(self):
        pass


class YuNetBackend(_FaceBackend):
    def __init__(self, config: dict):
        super().__init__(config)
        import cv2
        self.detector = cv2.FaceDetectorYN.create(
            str(self.model_path), "", (640, 360),
            score_threshold=_confidence(config), nms_threshold=0.3, top_k=5000)

    def process(self, frame_bgr: np.ndarray, timestamp_ms: int) -> BackendResult:
        width, height = _frame_shape(frame_bgr)
        started = time.perf_counter()
        self.detector.setInputSize((width, height))
        _, faces = self.detector.detect(frame_bgr)
        detections = []
        if faces is not None:
            for face in faces:
                x, y, w, h = face[:4]
                detection = _clipped_detection((x, y, x + w, y + h), float(face[-1]),
                                               "face", width, height)
                if detection is not None:
                    detections.append(detection)
        return self._result(detections, started)


class YuNetSFaceBackend(YuNetBackend):
    """Opt-in aligned face embeddings with a bounded, memory-only gallery.

    Every eligible face is checked against appearance, even when its trajectory
    ID continues. A small, clipped, or invalid face keeps its detection/track but
    receives no appearance ID. No embedding is serialized in BackendResult.
    """

    def __init__(self, config: dict):
        super().__init__(config)
        import cv2
        self.reid_model_path = Path(config["reid_model"]).resolve()
        self.recognizer = cv2.FaceRecognizerSF.create(
            str(self.reid_model_path), "", cv2.dnn.DNN_BACKEND_OPENCV, cv2.dnn.DNN_TARGET_CPU)
        self.minimum_face_size = config.get("reid_min_face_size", 24)
        if (isinstance(self.minimum_face_size, bool)
                or not isinstance(self.minimum_face_size, Integral) or self.minimum_face_size < 8):
            raise ValueError("ReID minimum face size must be an integer of at least 8 input-image pixels")
        self.minimum_reid_confidence = float(config.get("reid_min_confidence", .7))
        if not math.isfinite(self.minimum_reid_confidence) or not 0 <= self.minimum_reid_confidence <= 1:
            raise ValueError("ReID minimum confidence must be in [0, 1]")
        self.gallery = AppearanceGallery(
            similarity_threshold=float(config.get("identity_similarity", .55)),
            ambiguity_margin=float(config.get("identity_margin", .08)),
            max_identities=config.get("identity_max_entries", 128),
            max_age_ms=config.get("identity_max_age_ms", 300_000),
        )
        self.metadata.update({
            "association": "greedy_iou_with_sface_gallery",
            "reid_model": str(self.reid_model_path),
            "identity_scope": "continuous_backend_session",
            "identity_gallery": "memory_only_first_valid_prototype",
            "identity_similarity": self.gallery.similarity_threshold,
            "identity_margin": self.gallery.ambiguity_margin,
            "identity_max_entries": self.gallery.max_identities,
            "identity_max_age_ms": self.gallery.max_age_ms,
            "identity_age_clock": "source_video_milliseconds",
            "reid_min_face_size": self.minimum_face_size,
            "reid_min_confidence": self.minimum_reid_confidence,
            "identity_verified": False,
            "identity_limitations": "Experimental appearance hypotheses; reentry, profiles, small faces, similar faces and ambiguity can fail.",
            "tracker_timing_scope": "IoU association, face alignment/embedding and gallery association",
        })

    def _feature(self, frame, face):
        import cv2
        x, y, width, height = (float(value) for value in face[:4])
        landmarks = np.asarray(face[4:14]).reshape(5, 2)
        if (min(width, height) < self.minimum_face_size or float(face[-1]) < self.minimum_reid_confidence
                or x < 0 or y < 0 or x + width > frame.shape[1] or y + height > frame.shape[0]
                or not np.isfinite(landmarks).all() or np.any(landmarks < 0)
                or np.any(landmarks[:, 0] >= frame.shape[1]) or np.any(landmarks[:, 1] >= frame.shape[0])
                or float(np.linalg.norm(landmarks[0] - landmarks[1])) < 2):
            return None
        try:
            aligned = self.recognizer.alignCrop(frame, np.asarray(face, np.float32))
            return self.recognizer.feature(aligned)
        except cv2.error:
            return None

    def process(self, frame_bgr: np.ndarray, timestamp_ms: int) -> BackendResult:
        width, height = _frame_shape(frame_bgr)
        started = time.perf_counter()
        self.detector.setInputSize((width, height))
        _, faces = self.detector.detect(frame_bgr)
        detections, face_rows = [], []
        if faces is not None:
            for face in faces:
                x, y, box_width, box_height = face[:4]
                detection = _clipped_detection((x, y, x + box_width, y + box_height),
                                               float(face[-1]), "face", width, height)
                if detection is not None:
                    detections.append(detection)
                    face_rows.append(face)
        detected = time.perf_counter()
        tracks = self.tracker.update(detections)
        features = [self._feature(frame_bgr, face) for face in face_rows]
        identities = self.gallery.update(tracks, features, timestamp_ms=timestamp_ms)
        finished = time.perf_counter()
        return BackendResult(identities, (detected - started) * 1000, (finished - detected) * 1000)

    def close(self):
        self.gallery.clear()


class MediaPipeBackend(_FaceBackend):
    def __init__(self, config: dict):
        super().__init__(config)
        import mediapipe as mp
        self.mp = mp
        self._last_timestamp = -1
        options = mp.tasks.vision.FaceDetectorOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=str(self.model_path)),
            running_mode=mp.tasks.vision.RunningMode.VIDEO,
            min_detection_confidence=_confidence(config))
        self.detector = mp.tasks.vision.FaceDetector.create_from_options(options)

    def process(self, frame_bgr: np.ndarray, timestamp_ms: int) -> BackendResult:
        width, height = _frame_shape(frame_bgr)
        if (not isinstance(timestamp_ms, Integral) or timestamp_ms < 0 or
                timestamp_ms <= self._last_timestamp):
            raise ValueError("MediaPipe VIDEO timestamps must be strictly increasing milliseconds")
        import cv2
        started = time.perf_counter()
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)
        result = self.detector.detect_for_video(image, int(timestamp_ms))
        self._last_timestamp = timestamp_ms
        detections = []
        for face in result.detections:
            box = face.bounding_box
            confidence = max((c.score for c in face.categories), default=0.0)
            detection = _clipped_detection(
                (box.origin_x, box.origin_y, box.origin_x + box.width, box.origin_y + box.height),
                confidence, "face", width, height)
            if detection is not None:
                detections.append(detection)
        return self._result(detections, started)

    def close(self):
        self.detector.close()


class YOLOBackend:
    """Coupled detection/tracking adapter; no invented substage wall times."""

    def __init__(self, config: dict):
        import torch
        from ultralytics import YOLO
        self.model_path = Path(config["model"]).resolve()
        self.tracker_path = Path(config["tracker"]).resolve()
        self.requested_device = config.get("device", "auto")
        self.device = resolve_torch_device(self.requested_device, torch_module=torch)
        self.cuda_device = int(self.device) if self.device.isdecimal() else None
        self.torch = torch
        self.model = YOLO(str(self.model_path))
        self.confidence = _confidence(config)
        self.imgsz = int(config.get("imgsz", 640))
        if self.imgsz <= 0:
            raise ValueError("YOLO image size must be positive")
        self.classes = config.get("classes", [0])
        if (not isinstance(self.classes, list) or not self.classes or
                any(not isinstance(c, Integral) or c < 0 for c in self.classes)):
            raise ValueError("YOLO classes must be a nonempty list of nonnegative class IDs")
        self.metadata = {
            "backend": "yolo", "model": str(self.model_path),
            "tracker": str(self.tracker_path), "device": self.device,
            "requested_device": self.requested_device,
            "classes": self.classes, "imgsz": self.imgsz, "confidence": self.confidence,
            "timing_scope": "coupled_detection_tracking", "identity_verified": False,
        }

    def process(self, frame_bgr: np.ndarray, timestamp_ms: int) -> BackendResult:
        width, height = _frame_shape(frame_bgr)
        synchronize_device(self.device, torch_module=self.torch)
        results = self.model.track(
            source=frame_bgr, tracker=str(self.tracker_path), persist=True,
            classes=self.classes, device=self.device, conf=self.confidence,
            imgsz=self.imgsz, verbose=False, save=False)
        synchronize_device(self.device, torch_module=self.torch)
        detections = []
        for result in results:
            boxes = result.boxes
            if boxes is None:
                continue
            xyxy = boxes.xyxy.cpu().numpy()
            scores = boxes.conf.cpu().numpy()
            labels = boxes.cls.cpu().numpy().astype(int)
            ids = boxes.id.cpu().numpy().astype(int) if boxes.id is not None else [None] * len(xyxy)
            for box, score, class_id, track_id in zip(xyxy, scores, labels, ids):
                detection = _clipped_detection(
                    box, float(score), str(result.names[int(class_id)]), width, height,
                    int(track_id) if track_id is not None else None)
                if detection is not None:
                    detections.append(detection)
        return BackendResult(detections)

    def close(self):
        pass


def create_backend(config: dict):
    """Create an explicitly configured local backend; never download weights."""
    name = config.get("backend")
    constructors = {"yunet": YuNetBackend, "yunet_sface": YuNetSFaceBackend,
                    "mediapipe": MediaPipeBackend, "yolo": YOLOBackend}
    if name not in constructors:
        raise ValueError(f"Unknown backend: {name}")
    model = config.get("model")
    if not model or not Path(model).is_file():
        raise FileNotFoundError(f"Local model file does not exist: {model}")
    if name in ("yunet", "yunet_sface", "mediapipe") and str(config.get("device", "cpu")).lower() not in {"cpu", "auto"}:
        raise ValueError("Face backends currently support CPU only")
    if name == "yunet_sface":
        recognition_model = config.get("reid_model")
        if not recognition_model or not Path(recognition_model).is_file():
            raise FileNotFoundError(f"Local recognition model file does not exist: {recognition_model}")
    if name == "yolo":
        tracker = config.get("tracker")
        if not tracker or not Path(tracker).is_file():
            raise FileNotFoundError(f"Explicit tracker configuration does not exist: {tracker}")
    return constructors[name](config)
