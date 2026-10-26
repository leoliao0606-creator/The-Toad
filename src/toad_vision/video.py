"""Sequential offline decoding with explicit source-video timestamp provenance."""

from dataclasses import dataclass
from pathlib import Path
from time import perf_counter
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class VideoFrame:
    frame_id: int
    image: np.ndarray
    timestamp_ms: float
    timestamp_source: str
    decode_ms: float


class VideoSource:
    """Decode one frame at a time; frame index / FPS is an explicit fallback.

    OpenCV's POS_MSEC is preferred. Some backends omit or repeat timestamps;
    those frames use nominal FPS and record that limitation individually.
    This fallback is unsuitable for precise variable-frame-rate timing.
    """

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.capture = None
        self.frame_id = 0
        self.last_timestamp_ms = -1.0
        self.width = self.height = 0
        self.fps = 0.0
        self.declared_frame_count = 0

    def __enter__(self):
        if not self.path.is_file():
            raise FileNotFoundError(self.path)
        self.capture = cv2.VideoCapture(str(self.path))
        if not self.capture.isOpened():
            self.close()
            raise ValueError(f"Cannot decode video: {self.path}")
        self.width = int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.fps = float(self.capture.get(cv2.CAP_PROP_FPS))
        self.declared_frame_count = int(self.capture.get(cv2.CAP_PROP_FRAME_COUNT))
        if self.width <= 0 or self.height <= 0:
            self.close()
            raise ValueError("Video has no valid image geometry")
        return self

    def __exit__(self, *args):
        self.close()

    def close(self):
        if self.capture is not None:
            self.capture.release()
            self.capture = None

    def __iter__(self):
        return self

    def __next__(self) -> VideoFrame:
        if self.capture is None:
            raise RuntimeError("Open VideoSource with a context manager first")
        start = perf_counter()
        ok, frame = self.capture.read()
        decode_ms = (perf_counter() - start) * 1000
        if not ok:
            raise StopIteration
        if frame.shape[:2] != (self.height, self.width):
            raise ValueError("Source image dimensions changed within the recording")
        timestamp = float(self.capture.get(cv2.CAP_PROP_POS_MSEC))
        timestamp_source = "opencv_pos_msec"
        if not math.isfinite(timestamp) or timestamp < 0 or timestamp <= self.last_timestamp_ms:
            if not math.isfinite(self.fps) or self.fps <= 0:
                raise ValueError("Video supplies neither increasing timestamps nor a usable nominal FPS")
            timestamp = self.frame_id * 1000.0 / self.fps
            timestamp_source = "frame_index_over_nominal_fps"
            if timestamp <= self.last_timestamp_ms:
                raise ValueError("Non-monotonic video timestamps; transcode or use a PTS-aware decoder")
        packet = VideoFrame(self.frame_id, frame, timestamp, timestamp_source, decode_ms)
        self.last_timestamp_ms = timestamp
        self.frame_id += 1
        return packet
