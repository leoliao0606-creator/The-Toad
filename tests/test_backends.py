import numpy as np
import pytest

from toad_vision.backends import IoUAssociator, MediaPipeBackend, YuNetSFaceBackend, create_backend
from toad_vision.identity import AppearanceGallery
from toad_vision.types import Detection


def face(box):
    return Detection(box, 0.8, "face")


def test_iou_association_retains_ids_and_matches_one_to_one():
    tracker = IoUAssociator(iou_threshold=0.2, max_missing=2)
    first = tracker.update([face((0, 0, 20, 20)), face((50, 0, 70, 20))])
    second = tracker.update([face((51, 0, 71, 20)), face((1, 0, 21, 20))])
    assert [d.track_id for d in second] == [first[1].track_id, first[0].track_id]
    split = tracker.update([face((0, 0, 20, 20)), face((0, 0, 20, 20))])
    assert len({d.track_id for d in split}) == 2


def test_iou_missing_tracks_expire_without_reusing_ids():
    tracker = IoUAssociator(iou_threshold=0.2, max_missing=1)
    initial = tracker.update([face((0, 0, 20, 20))])[0].track_id
    assert tracker.update([]) == []
    assert tracker.update([face((0, 0, 20, 20))])[0].track_id == initial
    tracker.update([])
    tracker.update([])
    assert tracker.update([face((0, 0, 20, 20))])[0].track_id != initial


@pytest.mark.parametrize("threshold,missing", [(0, 1), (1.1, 1), (0.2, -1)])
def test_invalid_association_configuration_is_rejected(threshold, missing):
    with pytest.raises(ValueError):
        IoUAssociator(threshold, missing)


def test_unknown_backend_is_rejected_before_importing_optional_packages():
    with pytest.raises(ValueError, match="Unknown backend"):
        create_backend({"backend": "unknown"})


def test_missing_model_cannot_trigger_automatic_download(tmp_path):
    for backend in ("yunet", "mediapipe", "yolo"):
        with pytest.raises(FileNotFoundError, match="model"):
            create_backend({"backend": backend, "model": str(tmp_path / "missing.pt")})


def test_face_backends_reject_cuda_instead_of_silently_falling_back(tmp_path):
    model = tmp_path / "model.onnx"
    model.write_bytes(b"placeholder")
    for backend in ("yunet", "mediapipe"):
        with pytest.raises(ValueError, match="CPU"):
            create_backend({"backend": backend, "model": str(model), "device": "0"})


def test_yolo_requires_existing_explicit_tracker_config(tmp_path):
    model = tmp_path / "model.pt"
    model.write_bytes(b"placeholder")
    with pytest.raises(FileNotFoundError, match="tracker"):
        create_backend({"backend": "yolo", "model": str(model), "tracker": str(tmp_path / "missing.yaml")})


def test_mediapipe_rejects_repeated_or_reversed_video_timestamp_before_inference():
    backend = object.__new__(MediaPipeBackend)
    backend._last_timestamp = 33
    for timestamp in (33, 0, -1, 1.5):
        with pytest.raises(ValueError, match="strictly increasing"):
            backend.process(np.zeros((10, 10, 3), dtype=np.uint8), timestamp)


def test_sface_requires_its_local_recognition_model_before_initializing(tmp_path):
    model = tmp_path / "yunet.onnx"
    model.write_bytes(b"placeholder")
    with pytest.raises(FileNotFoundError, match="recognition"):
        create_backend({"backend": "yunet_sface", "model": str(model), "reid_model": str(tmp_path / "missing.onnx")})


def test_sface_cpu_auto_is_accepted_without_importing_torch(tmp_path, monkeypatch):
    import toad_vision.backends as module
    model = tmp_path / "model.onnx"
    model.write_bytes(b"placeholder")
    marker = object()
    monkeypatch.setattr(module, "YuNetSFaceBackend", lambda config: marker)
    assert module.create_backend({"backend": "yunet_sface", "model": str(model),
                                  "reid_model": str(model), "device": "auto"}) is marker


def mock_sface_backend(face_rows):
    class Detector:
        def __init__(self):
            self.rows = iter(face_rows)

        def setInputSize(self, shape):
            pass

        def detect(self, image):
            return 1, next(self.rows)

    class Recognizer:
        calls = 0

        def alignCrop(self, image, face):
            return image

        def feature(self, image):
            self.calls += 1
            return np.array([[1., 0.]], np.float32)

    backend = object.__new__(YuNetSFaceBackend)
    backend.detector = Detector()
    backend.recognizer = Recognizer()
    backend.tracker = IoUAssociator(max_missing=0)
    backend.gallery = AppearanceGallery()
    backend.minimum_face_size = 24
    backend.minimum_reid_confidence = .7
    return backend


def valid_face_row(width=30):
    return np.array([[10, 10, width, 30, 18, 20, 32, 20, 25, 27, 20, 34, 30, 34, .9]], np.float32)


def test_sface_backend_reassociates_appearance_after_track_expiration():
    backend = mock_sface_backend([valid_face_row(), None, valid_face_row()])
    image = np.zeros((80, 80, 3), np.uint8)
    first = backend.process(image, 0)
    assert backend.process(image, 33).detections == []
    returned = backend.process(image, 66)
    assert first.detections[0].track_id != returned.detections[0].track_id
    assert first.detections[0].identity_id == returned.detections[0].identity_id
    assert returned.detector_ms >= 0 and returned.tracker_ms >= 0


def test_sface_does_not_assign_identity_from_a_tiny_face():
    backend = mock_sface_backend([valid_face_row(width=12)])
    result = backend.process(np.zeros((80, 80, 3), np.uint8), 0)
    assert result.detections[0].track_id is not None
    assert result.detections[0].identity_id is None
    assert backend.recognizer.calls == 0


def test_sface_bad_landmarks_do_not_create_identity():
    row = valid_face_row()
    row[0, 4] = np.nan
    backend = mock_sface_backend([row])
    result = backend.process(np.zeros((80, 80, 3), np.uint8), 0)
    assert result.detections[0].identity_id is None
    assert backend.recognizer.calls == 0
