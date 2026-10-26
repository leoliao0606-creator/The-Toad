"""Explicit, sticky target selection without automatic identity replacement."""

from dataclasses import dataclass
import math
from numbers import Integral

from .types import Detection


@dataclass(frozen=True)
class Selection:
    detection: Detection | None
    state: str


class TargetSelector:
    """Acquire a trajectory, or an opt-in appearance hypothesis when available.

    Association IDs are tracker hypotheses, not verified human identities.
    Without appearance IDs, a changed trajectory requires a fresh selector.
    Once an appearance ID is acquired, a matching hypothesis may reacquire the
    target on a new trajectory. Missing/ambiguous appearance never falls back
    to the old trajectory ID.
    """

    def __init__(self, track_id: int | None = None,
                 point: tuple[float, float] | None = None):
        if track_id is not None and point is not None:
            raise ValueError("Choose either a track ID or a point")
        if track_id is not None and (not isinstance(track_id, Integral) or track_id < 0):
            raise ValueError("Track ID must be a nonnegative integer")
        if point is not None and (len(point) != 2 or not all(
                math.isfinite(v) and v >= 0 for v in point)):
            raise ValueError("Selection point must contain two finite nonnegative coordinates")
        self.selected_id = track_id
        self.selected_identity_id = None
        self._selected_label = None
        self.point = point
        self._acquired = False

    def select(self, detections: list[Detection]) -> Selection:
        if self.selected_identity_id is not None:
            matches = [d for d in detections if d.identity_id == self.selected_identity_id
                       and d.label == self._selected_label]
            if len(matches) == 1:
                self.selected_id = matches[0].track_id
                return Selection(matches[0], "tracking")
            return Selection(None, "lost")

        if self.selected_id is not None:
            matches = [d for d in detections if d.track_id == self.selected_id]
            if len(matches) == 1:
                self._acquired = True
                self.selected_identity_id = matches[0].identity_id
                self._selected_label = matches[0].label
                return Selection(matches[0], "tracking")
            return Selection(None, "lost" if self._acquired else "waiting")

        candidates = [d for d in detections if d.track_id is not None]
        if self.point is not None:
            x, y = self.point
            candidates = [d for d in candidates if
                          d.bbox[0] <= x <= d.bbox[2] and d.bbox[1] <= y <= d.bbox[3]]
        if len(candidates) != 1:
            return Selection(None, "ambiguous" if len(candidates) > 1 else "waiting")
        self.selected_id = candidates[0].track_id
        self.selected_identity_id = candidates[0].identity_id
        self._selected_label = candidates[0].label
        self._acquired = True
        return Selection(candidates[0], "tracking")
