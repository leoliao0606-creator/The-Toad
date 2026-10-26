"""Conservative, memory-only appearance associations for a continuous session.

These IDs are similarity hypotheses, not verified identities. An invalid feature,
close competing matches, or simultaneous ambiguity produces no appearance ID.
"""

from dataclasses import dataclass, replace
import math
from numbers import Integral

import numpy as np

from .types import Detection


@dataclass
class _Entry:
    label: str
    feature: np.ndarray
    last_seen_ms: int


class AppearanceGallery:
    """Match normalized features independently of short-lived trajectory IDs.

    The first accepted embedding is kept as an immutable prototype to avoid
    accumulating appearance drift. Capacity and video-time expiration bound
    memory and association lifetime. No features are written to disk.
    """

    def __init__(self, similarity_threshold=.55, ambiguity_margin=.08,
                 max_identities=128, max_age_ms=300_000):
        if not math.isfinite(similarity_threshold) or not 0 < similarity_threshold <= 1:
            raise ValueError("Similarity threshold must be in (0, 1]")
        if not math.isfinite(ambiguity_margin) or not 0 <= ambiguity_margin < 1:
            raise ValueError("Ambiguity margin must be in [0, 1)")
        for name, value in (("max_identities", max_identities), ("max_age_ms", max_age_ms)):
            if isinstance(value, bool) or not isinstance(value, Integral) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        self.similarity_threshold = float(similarity_threshold)
        self.ambiguity_margin = float(ambiguity_margin)
        self.max_identities = int(max_identities)
        self.max_age_ms = int(max_age_ms)
        self._entries: dict[int, _Entry] = {}
        self._next_id = 1
        self._dimension = None
        self._last_timestamp = -1

    @property
    def identity_count(self) -> int:
        return len(self._entries)

    def _normalise(self, value):
        if value is None:
            return None
        try:
            feature = np.asarray(value, dtype=np.float64).reshape(-1)
        except (TypeError, ValueError):
            return None
        if feature.size < 2 or not np.isfinite(feature).all():
            return None
        norm = float(np.linalg.norm(feature))
        if not math.isfinite(norm) or norm < 1e-12:
            return None
        if self._dimension is None:
            self._dimension = feature.size
        elif feature.size != self._dimension:
            return None
        result = (feature / norm).astype(np.float32)
        result.setflags(write=False)
        return result

    def update(self, detections: list[Detection], features: list,
               *, timestamp_ms: int) -> list[Detection]:
        if len(detections) != len(features):
            raise ValueError("Detection and feature lists must have equal length")
        if (isinstance(timestamp_ms, bool) or not isinstance(timestamp_ms, Integral)
                or timestamp_ms < 0 or timestamp_ms <= self._last_timestamp):
            raise ValueError("Appearance timestamps must be strictly increasing nonnegative milliseconds")
        timestamp_ms = int(timestamp_ms)
        self._last_timestamp = timestamp_ms
        self._entries = {identifier: entry for identifier, entry in self._entries.items()
                         if timestamp_ms - entry.last_seen_ms <= self.max_age_ms}
        normalised = [self._normalise(value) for value in features]
        proposals, new_candidates = {}, []
        margin = max(self.ambiguity_margin, 1e-6)

        # Match against a frame-start snapshot, never against a newly created ID.
        for index, (detection, feature) in enumerate(zip(detections, normalised)):
            if feature is None:
                continue
            scores = sorted(((float(np.dot(feature, entry.feature)), identifier)
                             for identifier, entry in self._entries.items()
                             if entry.label == detection.label), reverse=True)
            if not scores or scores[0][0] < self.similarity_threshold:
                new_candidates.append(index)
            elif len(scores) == 1 or scores[0][0] - scores[1][0] >= margin:
                score, identifier = scores[0]
                proposals.setdefault(identifier, []).append((score, index))

        assignments = {}
        for identifier, contenders in proposals.items():
            contenders.sort(reverse=True)
            if len(contenders) > 1 and contenders[0][0] - contenders[1][0] < margin:
                continue
            _, index = contenders[0]
            assignments[index] = identifier
            self._entries[identifier].last_seen_ms = timestamp_ms

        protected = set(assignments.values())
        for index in new_candidates:
            if len(self._entries) >= self.max_identities:
                available = [identifier for identifier in self._entries if identifier not in protected]
                if not available:
                    continue
                oldest = min(available, key=lambda identifier: (self._entries[identifier].last_seen_ms, identifier))
                del self._entries[oldest]
            identifier = self._next_id
            self._next_id += 1
            self._entries[identifier] = _Entry(detections[index].label, normalised[index], timestamp_ms)
            assignments[index] = identifier
            protected.add(identifier)

        return [replace(item, identity_id=assignments.get(index))
                for index, item in enumerate(detections)]

    def clear(self) -> None:
        """Discard all in-memory feature prototypes; begin a fresh session."""
        self._entries.clear()
        self._dimension = None
        self._next_id = 1
        self._last_timestamp = -1
