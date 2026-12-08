"""Sticky selection and an explicit, confidence-gated single-ball assumption."""

from dataclasses import dataclass, replace
import math
from numbers import Integral, Real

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

    @property
    def metadata(self):
        return {"mode": "tracked_target", "identity_verified": False}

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


class SingleBallSelector(TargetSelector):
    """Treat eligible ball observations as B1, independent of tracker numbering.

    This is an operator-selected one-ball scene assumption, not visual ReID.
    An optional point gates initial acquisition only. Multiple eligible boxes
    resolve to the highest score, with the previous track winning equal scores.
    """

    def __init__(self, min_confidence=.5, point=None):
        super().__init__(point=point)
        if (isinstance(min_confidence, bool) or not isinstance(min_confidence, Real)
                or not math.isfinite(min_confidence) or not 0 <= min_confidence <= 1):
            raise ValueError("Single-ball min_confidence must be finite and in [0, 1]")
        self.min_confidence = float(min_confidence)

    @property
    def metadata(self):
        return {"mode": "single_ball", "min_confidence": self.min_confidence,
                "logical_target_id": "B1", "candidate_policy": "highest_confidence_per_frame",
                "identity_basis": "operator_single_ball_assumption", "identity_verified": False}

    def select(self, detections: list[Detection]) -> Selection:
        candidates = [d for d in detections if d.label == "sports ball"
                      and isinstance(d.confidence, Real) and not isinstance(d.confidence, bool)
                      and math.isfinite(d.confidence) and self.min_confidence <= d.confidence <= 1]
        if self.point is not None and not self._acquired:
            x, y = self.point
            candidates = [d for d in candidates if d.bbox[0] <= x <= d.bbox[2]
                          and d.bbox[1] <= y <= d.bbox[3]]
        if not candidates:
            return Selection(None, "lost" if self._acquired else "waiting")
        chosen = max(candidates, key=lambda d: (d.confidence, d.track_id == self.selected_id))
        self.selected_id = chosen.track_id
        self._selected_label = chosen.label
        self._acquired = True
        return Selection(replace(chosen, logical_target_id="B1"), "tracking")


def create_selector(config, *, track_id=None, point=None):
    """Keep the assumption opt-in; explicit requested track IDs stay strict."""
    if track_id is not None and point is not None:
        raise ValueError("Choose either a track ID or a point")
    policy = config.get("target_selection", {"mode": "tracked_target"})
    if not isinstance(policy, dict):
        raise ValueError("target_selection must be an object")
    mode = policy.get("mode", "tracked_target")
    if mode == "single_ball":
        if config.get("backend") != "yolo" or config.get("classes") != [32]:
            raise ValueError("single_ball selection requires the YOLO sports-ball-only task")
        selector = SingleBallSelector(policy.get("min_confidence", .5), point=point)
        return TargetSelector(track_id=track_id) if track_id is not None else selector
    if mode != "tracked_target":
        raise ValueError("Unknown target_selection mode")
    return TargetSelector(track_id=track_id, point=point)


def is_selected_detection(item, selected):
    """Match the actual observed box, including candidates with no tracker ID."""
    return (selected is not None and item.get("label") == selected.get("label")
            and item.get("track_id") == selected.get("track_id")
            and item.get("bbox") == selected.get("bbox"))
