"""Keep one user-selected identity through gaps in detector observations."""
from collections import deque
import math
from threading import Lock

import cv2
import numpy as np


CONTINUITY_MS = 200.
RETURN_SCORE = .76
RETURN_MARGIN = .08
PERSON_CLASS_ID = 0


def overlap(a, b):
    left, top = max(a[0], b[0]), max(a[1], b[1])
    right, bottom = min(a[2], b[2]), min(a[3], b[3])
    intersection = max(0., right - left) * max(0., bottom - top)
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return intersection / (area_a + area_b - intersection) if intersection else 0.


def matches(reference, detections):
    return [d for d in detections if d['class_id'] == reference['class_id']
            and overlap(d['bbox'], reference['bbox']) >= .25]


def appearance(frame, box, source_size=None):
    """Small spatial color and edge histograms usable for any detector class."""
    height, width = frame.shape[:2]
    source_width, source_height = source_size or (width, height)
    left, top, right, bottom = [int(round(v * scale)) for v, scale in zip(
        box, (width / source_width, height / source_height) * 2)]
    x1, y1, x2, y2 = max(left, 0), max(top, 0), min(right, width), min(bottom, height)
    if min(x2 - x1, y2 - y1) < 8:
        return None
    patch = cv2.resize(frame[y1:y2, x1:x2], (32, 48), interpolation=cv2.INTER_LINEAR)
    # Narrow the patch across its width to reduce the background at box edges.
    patch = patch[2:-2, 3:-3]
    hue, saturation, value = cv2.split(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV))
    chromatic = (saturation >= 48) & (value >= 42)
    colors = np.where(chromatic, hue // 15 + (value >= 132) * 12, 24 + value // 32)
    gray = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY)
    dx = cv2.Sobel(gray, cv2.CV_32F, 1, 0)
    dy = cv2.Sobel(gray, cv2.CV_32F, 0, 1)
    magnitude, angle = cv2.cartToPolar(dx, dy, angleInDegrees=True)
    orientations = (angle / 22.5).astype(np.int32) % 8

    def hist(values, bins, weights=None):
        counts = np.bincount(values.ravel(), weights=None if weights is None else weights.ravel(), minlength=bins)
        return np.sqrt(counts / max(float(counts.sum()), 1.))

    features = []
    for start, end, weight in ((0, 44, .4), (0, 16, .2), (14, 30, .2), (28, 44, .2)):
        band = slice(start, end)
        features.append(np.sqrt(weight * .84) * hist(colors[band], 32))
        features.append(np.sqrt(weight * .16) * hist(orientations[band], 8, magnitude[band]))
    vector = np.concatenate(features).astype(np.float32)
    # Aspect ratio is a weak cue: pose and perspective can change it.
    return vector, math.log(float(right - left) / (bottom - top))


def detection_appearance(frame, detection, source_size=None):
    box = detection['bbox']
    whole = appearance(frame, box, source_size)
    if detection['class_id'] == PERSON_CLASS_ID:
        left, top, right, bottom = box
        width, height = right - left, bottom - top
        # A person's loose bounding box often contains another player or a
        # large area of background. Prefer the central upper body.
        torso = (left + .23 * width, top + .20 * height, right - .23 * width, top + .58 * height)
        upper_body = appearance(frame, torso, source_size)
        if whole is not None and upper_body is not None:
            return whole + (upper_body,)
    return whole


def similarity(a, b):
    if a is None or b is None:
        return 0.
    whole = float(np.dot(a[0], b[0])) - .08 * min(1., abs(a[1] - b[1]))
    if len(a) == 3 and len(b) == 3:
        upper_body = similarity(a[2], b[2])
        # A strong torso match can survive a changed background. When a pose
        # change hides part of the torso, use the wider view with torso support.
        return max(upper_body, .75 * whole + .25 * upper_body)
    return whole


class TouchSelection:
    """One identity per selection. Missing observations suspend output, not identity."""

    def __init__(self, max_age_ms):
        self.max_age_s = max_age_ms / 1000.
        self.lock = Lock()
        self.frames = deque(maxlen=32)
        self.selection_id = 0
        self._clear()

    def remember(self, row, image):
        if not row['touch_candidates']:
            # Empty detector frames still break ambiguous tap-to-frame association.
            preview = None
        else:
            height, width = image.shape[:2]
            scale = min(1., 480. / max(width, height))
            preview = cv2.resize(image, (max(1, round(width * scale)), max(1, round(height * scale))),
                                 interpolation=cv2.INTER_AREA) if scale < 1. else image
        with self.lock:
            if self.target is None:
                self.frames.append((row['sequence'], row['capture_monotonic_s'], row['timestamp_ms'],
                                    row['touch_candidates'], preview, row['source_size']))

    def class_id(self):
        with self.lock:
            return self.target['class_id'] if self.target is not None else None

    def snapshot(self):
        with self.lock:
            if self.target is None:
                return None
            return {k: self.target[k] for k in ('class_id', 'label', 'logical_target_id')}

    def tracking_id(self):
        with self.lock:
            return self.target['logical_target_id'] if self.state == 'tracking' else None

    def is_current(self, selected):
        return selected is not None and selected['logical_target_id'] == self.tracking_id()

    def choose(self, sequence, index, now):
        with self.lock:
            if self.target is not None:
                return False
            target = None
            seed = None
            distractors = []
            prior_boxes = None
            for number, frame_s, timestamp_ms, boxes, preview, source_size in self.frames:
                if number == sequence and 0 <= index < len(boxes):
                    if now - frame_s > self.max_age_s:
                        return False
                    target = boxes[index]
                    seed = detection_appearance(preview, target, source_size)
                    distractors = [detection_appearance(preview, d, source_size) for d in boxes
                                   if d is not target and d['class_id'] == target['class_id']
                                   and overlap(d['bbox'], target['bbox']) < .10]
                elif target is not None:
                    candidates = matches(target, boxes)
                    if len(candidates) != 1 or len(matches(candidates[0], prior_boxes)) != 1:
                        return False
                    target = candidates[0]
                if target is not None:
                    prior_boxes = boxes
            if target is None:
                return False
            self.selection_id += 1
            self.target = dict(target, logical_target_id='T{}'.format(self.selection_id))
            self.confirmed_ms = timestamp_ms
            self.state = 'confirming'
            self.seed = self.recent = seed
            self.distractors.extend(f for f in distractors if f is not None)
            self.frames.clear()
            return True

    def clear(self):
        with self.lock:
            self._clear()

    def _clear(self):
        self.target = None
        self.confirmed_ms = None
        self.state = 'choosing'
        self.seed = self.recent = None
        self.gallery = deque(maxlen=6)
        self.distractors = deque(maxlen=12)
        self.pending = None
        self.gallery_ms = None
        self.frames.clear()

    def suspend(self):
        """Drop current observation and tap history while keeping the selected identity."""
        with self.lock:
            self._search()
            self.frames.clear()

    def _search(self):
        if self.target is not None:
            self.state = 'searching'
        self.pending = None

    def _score(self, feature):
        return max(similarity(feature, reference) for reference in (self.seed, self.recent, *self.gallery))

    def _distractor_score(self, feature):
        return max((similarity(feature, f) for f in self.distractors), default=0.)

    def _confirm(self, timestamp_ms, detection, feature, alternatives, learn):
        person = detection['class_id'] == PERSON_CLASS_ID
        clean_view = not person or all(overlap(detection['bbox'], other['bbox']) < .10
                                       for other, _ in alternatives)
        self.target = dict(detection, logical_target_id=self.target['logical_target_id'])
        self.confirmed_ms = timestamp_ms
        self.state = 'tracking'
        self.pending = None
        if clean_view and self.seed is None:
            self.seed = feature
        trusted = clean_view and feature is not None and self._reference_score(feature) >= .68
        if trusted:
            self.recent = feature
        if learn and clean_view and (self.gallery_ms is None or timestamp_ms - self.gallery_ms >= 300.):
            self.gallery_ms = timestamp_ms
            if trusted:
                self.gallery.append(feature)
            for other, descriptor in alternatives:
                if (descriptor is not None and overlap(detection['bbox'], other['bbox']) < .10
                        and (not person or self._score(descriptor) < RETURN_SCORE)):
                    self.distractors.append(descriptor)
        return self.target, self.state

    def _reference_score(self, feature):
        return max(similarity(feature, reference) for reference in (self.seed, *self.gallery))

    def observe(self, timestamp_ms, detections, tracked_box, image, full_frame=True):
        with self.lock:
            if self.target is None:
                return None, self.state
            if timestamp_ms <= self.confirmed_ms:
                return None, self.state
            category = self.target['class_id']
            same_class = [d for d in detections if d['class_id'] == category]
            features = [(d, detection_appearance(image, d)) for d in same_class]
            reference = self.target['bbox'] if tracked_box is None else tracked_box
            if self.state != 'searching' and timestamp_ms - self.confirmed_ms <= CONTINUITY_MS:
                nearby = [(d, f) for d, f in features if overlap(reference, d['bbox']) >= .20]
                if len(nearby) == 1:
                    detection, feature = nearby[0]
                    score = self._score(feature)
                    negative = self._distractor_score(feature) if category == PERSON_CLASS_ID else 0.
                    if self.seed is None or (score >= .61 and (negative == 0. or score - negative >= .025)):
                        alternatives = [(d, f) for d, f in features if d is not detection]
                        return self._confirm(timestamp_ms, detection, feature, alternatives, learn=full_frame)
                self._search()
                return None, self.state

            self.state = 'searching'
            if not full_frame:
                self.pending = None
                return None, self.state
            ranked = sorted(((self._score(f), d, f) for d, f in features if f is not None),
                            key=lambda match: match[0], reverse=True)
            if ranked:
                score, detection, feature = ranked[0]
                runner_up = ranked[1][0] if len(ranked) > 1 else 0.
                negative = self._distractor_score(feature)
                if score >= RETURN_SCORE and score - max(runner_up, negative) >= RETURN_MARGIN:
                    if self.pending is not None:
                        last_ms, previous, previous_feature = self.pending
                        if (timestamp_ms - last_ms <= CONTINUITY_MS
                                and overlap(previous['bbox'], detection['bbox']) >= .20
                                and similarity(previous_feature, feature) >= .70):
                            alternatives = [(d, f) for d, f in features if d is not detection]
                            return self._confirm(timestamp_ms, detection, feature, alternatives, learn=False)
                    self.pending = (timestamp_ms, detection, feature)
                    return None, self.state
            self.pending = None
            return None, self.state
