"""Shared backend contracts; all bounding boxes use input-frame pixels."""

from dataclasses import dataclass, field
from typing import Protocol

import numpy as np


@dataclass(frozen=True)
class Detection:
    bbox: tuple[float, float, float, float]
    confidence: float
    label: str
    track_id: int | None = None
    identity_id: int | None = None
    logical_target_id: str | None = None

    @property
    def center(self) -> tuple[float, float]:
        x1, y1, x2, y2 = self.bbox
        return ((x1 + x2) / 2, (y1 + y2) / 2)


@dataclass
class BackendResult:
    detections: list[Detection] = field(default_factory=list)
    detector_ms: float | None = None
    tracker_ms: float | None = None


class Backend(Protocol):
    def process(self, frame_bgr: np.ndarray, timestamp_ms: int) -> BackendResult: ...

    def close(self) -> None: ...
