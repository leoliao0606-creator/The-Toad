"""Generated-video tests verify plumbing, not model quality or hardware speed."""

import json

import cv2
import numpy as np
import pytest

from toad_vision.benchmark import _source_detection, run_benchmark
from toad_vision.types import BackendResult, Detection
from toad_vision.video import VideoSource


class FakeBackend:
    metadata = {"name": "synthetic_test_backend"}

    def process(self, frame_bgr, timestamp_ms):
        return BackendResult([Detection((10, 5, 30, 15), 0.9, "face", 1)])

    def close(self):
        self.closed = True


@pytest.fixture
def video(tmp_path):
    path = tmp_path / "generated.avi"
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 10, (100, 60))
    assert writer.isOpened()
    for value in range(5):
        writer.write(np.full((60, 100, 3), value * 20, dtype=np.uint8))
    writer.release()
    return path


def test_video_source_returns_monotonic_real_timestamps(video):
    with VideoSource(video) as source:
        packets = list(source)
    assert len(packets) == 5
    assert [p.frame_id for p in packets] == list(range(5))
    assert all(b.timestamp_ms > a.timestamp_ms for a, b in zip(packets, packets[1:]))


def test_replay_restores_source_coordinates_and_reports_unknown_quality(video, tmp_path, monkeypatch):
    fake = FakeBackend()
    monkeypatch.setattr("toad_vision.benchmark.create_backend", lambda config: fake)
    output = tmp_path / "result"
    summary = run_benchmark(video, {"backend": "yunet", "width": 50}, output, max_frames=4, warmup=1)
    rows = [json.loads(line) for line in (output / "frames.jsonl").read_text().splitlines()]
    assert rows[0]["selected"]["bbox"] == [20, 10, 60, 30]
    assert rows[0]["selected"]["center_px"] == [40, 20]
    assert all(row["yaw_error_rad"] is None for row in rows)
    assert len(rows) == 4
    assert rows[0]["warmup"] is True
    assert rows[1]["warmup"] is False
    assert summary["timing"]["measured_frames"] == 3
    assert summary["timing"]["video_encoder_finalize_ms"] is None
    assert summary["quality"]["recall"] is None
    assert summary["sensor_to_output_latency_ms"] is None
    assert summary["source"]["sha256"]
    manifest = json.loads((output / "run.json").read_text())
    assert manifest["source"] == summary["source"]
    assert manifest["artifacts"] == summary["artifacts"]
    assert fake.closed


def test_benchmark_logs_ball_motion_without_promoting_predictions_to_targets(video, tmp_path, monkeypatch):
    class BallBackend(FakeBackend):
        def __init__(self):
            self.index = 0

        def process(self, frame_bgr, timestamp_ms):
            index = self.index
            self.index += 1
            x = 10 + 2 * index
            return BackendResult([Detection((x - 2, 10, x + 2, 14), .9, "sports ball", 7)] if index < 3 else [])

    monkeypatch.setattr("toad_vision.benchmark.create_backend", lambda config: BallBackend())
    output = tmp_path / "ball_motion"
    run_benchmark(video, {"backend": "yolo", "width": 50, "classes": [32]}, output, warmup=0, overlay=True)
    rows = [json.loads(line) for line in (output / "frames.jsonl").read_text().splitlines()]
    assert rows[2]["motion"]["velocity_px_s"][0] == pytest.approx(40, abs=8)
    assert rows[3]["motion"]["status"] == "predicted"
    assert rows[3]["target_found"] is False and rows[3]["selected"] is None
    assert rows[3]["yaw_error_rad"] is None and rows[3]["state"] == "lost"
    assert rows[3]["motion"]["physical_speed_m_s"] is None
    assert rows[3]["motion"]["control_eligible"] is False
    manifest = json.loads((output / "run.json").read_text())
    assert "toad_vision/motion.py" in manifest["code_sha256"]
    assert manifest["motion_estimation"]["prediction_horizon_ms"] == 500
    assert (output / "overlay.mp4").is_file()


def test_replay_rejects_existing_nonempty_result_directory(video, tmp_path, monkeypatch):
    monkeypatch.setattr("toad_vision.benchmark.create_backend", lambda config: FakeBackend())
    (tmp_path / "occupied").mkdir()
    (tmp_path / "occupied" / "summary.json").write_text("preserve me")
    with pytest.raises(ValueError, match="empty"):
        run_benchmark(video, {"backend": "yunet"}, tmp_path / "occupied")


def test_missing_video_is_an_error(tmp_path):
    with pytest.raises((FileNotFoundError, ValueError)):
        with VideoSource(tmp_path / "missing.mp4"):
            pass


def test_device_override_and_reid_asset_are_recorded(video, tmp_path, monkeypatch):
    model = tmp_path / "face.onnx"
    reid = tmp_path / "identity.onnx"
    model.write_bytes(b"detector")
    reid.write_bytes(b"identity")
    received = []
    monkeypatch.setattr("toad_vision.benchmark.create_backend", lambda config: received.append(config) or FakeBackend())
    output = tmp_path / "device_override"
    summary = run_benchmark(video, {"backend": "yunet_sface", "model": str(model),
                                   "reid_model": str(reid), "device": "auto"}, output,
                            max_frames=1, device="cpu")
    assert received[0]["device"] == "cpu"
    assert summary["artifacts"]["reid_model"]["sha256"]
    manifest = json.loads((output / "run.json").read_text())
    assert manifest["options"]["device"] == "cpu"


def test_source_coordinates_preserve_separate_appearance_identity():
    detection = Detection((1, 2, 11, 12), .8, "face", 19, identity_id=3)
    restored = _source_detection(detection, .5, .5)
    assert restored["bbox"] == [2, 4, 22, 24]
    assert restored["track_id"] == 19
    assert restored["identity_id"] == 3
