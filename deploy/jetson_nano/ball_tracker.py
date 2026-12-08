"""Cheap between-detection ball tracking: correlate the detector's last ball image in each new frame.

YOLO on the Nano takes about 40 ms per frame and returns a result about 87 ms after the frame is read.
Between two detections this tracker follows the ball with OpenCV's normalised cross-correlation
(cv2.matchTemplate, TM_CCOEFF_NORMED) on a small, downscaled search window in about a millisecond:

- anchor(): the template is the detector's ball box, scaled so its longer side is template_px pixels.
  The detector re-anchors it every few frames, so appearance changes (spin, scale, blur) cannot
  accumulate, and a detection of an older frame shifts the whole track by its measured offset.
- track(): search around the constant-velocity prediction; accept the peak only when the correlation
  is high, the peak is distinct from its surroundings, and the last detection is recent enough.

The tracker never starts a track by itself: without a recent detector anchor it returns nothing.
A whole-ball template is used instead of feature points because a spinning ball moves its surface
features differently from its centre; the outline and colour against the background do not spin.
"""
import math
import time

import cv2
import numpy as np


class TemplateTracker:
    def __init__(self, template_px=40, min_score=.6, min_contrast=.1, max_age_ms=200., max_frames=12,
                 max_speed_px_s=3000., min_search_px=24., max_search_balls=1., gray=False, history=32):
        if not 16 <= template_px <= 128:
            raise ValueError('template_px must be 16-128')
        if not 0 < min_score < 1 or not 0 <= min_contrast < 1:
            raise ValueError('min_score must be in (0,1) and min_contrast in [0,1)')
        if max_age_ms <= 0 or max_frames < 1 or max_speed_px_s <= 0 or min_search_px < 1:
            raise ValueError('Tracker limits must be positive')
        self.template_px, self.min_score, self.min_contrast = int(template_px), float(min_score), float(min_contrast)
        self.max_age_ms, self.max_frames = float(max_age_ms), int(max_frames)
        self.max_speed_px_s, self.min_search_px = float(max_speed_px_s), float(min_search_px)
        self.max_search_balls = float(max_search_balls)
        self.gray = bool(gray)  # one channel: a third of the correlation work, loses the ball's colour
        self.history_length = int(history)
        self.reset()

    def reset(self):
        self.template = None
        self.factor = None         # source pixels per working pixel (whole number: OpenCV's fast area path)
        self.offset = None         # template centre minus detector box centre, source pixels
        self.box_size = None       # source-pixel width, height of the anchored ball box
        self.anchor_ms = None      # frame time of the detection behind the template
        self.frames_since_anchor = 0
        self.history = []          # [(timestamp_ms, centre)] of the current track, newest last

    @property
    def anchored(self):
        return self.template is not None

    def config(self):
        return {'method': 'template_ncc', 'template_px': self.template_px, 'min_score': self.min_score,
                'min_contrast': self.min_contrast, 'max_age_ms': self.max_age_ms, 'max_frames': self.max_frames,
                'max_speed_px_s': self.max_speed_px_s, 'min_search_px': self.min_search_px,
                'max_search_balls': self.max_search_balls, 'gray': self.gray}

    def _channels(self, image):
        return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if self.gray else image

    def _estimate_at(self, timestamp_ms):
        for time_ms, centre in reversed(self.history):
            if time_ms == timestamp_ms:
                return centre
        return None

    def box_at(self, timestamp_ms):
        centre = self._estimate_at(timestamp_ms)
        if centre is None or self.box_size is None:
            return None
        half = np.asarray(self.box_size) / 2.
        return np.concatenate((centre - half, centre + half))

    def velocity(self):
        """Source px/s from the last two estimates of this track (0 with fewer)."""
        if len(self.history) < 2:
            return np.zeros(2)
        (t0, c0), (t1, c1) = self.history[-2], self.history[-1]
        if t1 <= t0:
            return np.zeros(2)
        velocity = (np.asarray(c1) - np.asarray(c0)) / ((t1 - t0) / 1000.)
        speed = float(np.hypot(*velocity))
        return velocity * (self.max_speed_px_s / speed) if speed > self.max_speed_px_s else velocity

    def anchor(self, frame, box, timestamp_ms):
        """Take the detector's box (source pixels) in the frame it was detected in.

        If the track already has an estimate for that frame, every estimate is shifted by the detector's
        correction, so a detection of an older frame still corrects the newest position. Returns the
        correction in source pixels (None when there was no estimate for that frame).
        """
        x1, y1, x2, y2 = [float(v) for v in box]
        width, height = x2 - x1, y2 - y1
        if not (width >= 4 and height >= 4 and all(math.isfinite(v) for v in box)):
            self.reset()
            return None
        # A whole-number reduction factor: cv2.resize(INTER_AREA) is about 8x faster on exact multiples
        # (Nano: the general path dominated the tracking time).
        factor = max(1, int(max(width, height) // self.template_px))
        tw, th = max(4, int(width // factor)), max(4, int(height // factor))
        centre = np.array([(x1 + x2) / 2., (y1 + y2) / 2.])
        sx1 = int(round(centre[0] - tw * factor / 2.))
        sy1 = int(round(centre[1] - th * factor / 2.))
        sx1 = min(max(0, sx1), frame.shape[1] - tw * factor)
        sy1 = min(max(0, sy1), frame.shape[0] - th * factor)
        if sx1 < 0 or sy1 < 0:
            self.reset()
            return None
        patch = frame[sy1:sy1 + th * factor, sx1:sx1 + tw * factor]
        template = self._channels(cv2.resize(patch, (tw, th), interpolation=cv2.INTER_AREA))
        if float(template.std()) < 2.:  # a flat patch cannot be located
            self.reset()
            return None
        known = self._estimate_at(timestamp_ms)
        correction = None
        if known is not None:
            correction = centre - np.asarray(known)
            self.history = [(t, np.asarray(c) + correction) for t, c in self.history][-self.history_length:]
        else:  # no estimate for that frame: the track restarts at the detection
            self.history = [(timestamp_ms, centre)]
        self.template, self.factor = template, factor
        self.offset = np.array([sx1 + tw * factor / 2., sy1 + th * factor / 2.]) - centre
        self.box_size = (float(width), float(height))
        self.anchor_ms = timestamp_ms
        self.frames_since_anchor = sum(1 for t, _ in self.history if t > timestamp_ms)
        return None if correction is None else [float(v) for v in correction]

    def track(self, frame, timestamp_ms):
        """Locate the ball in a newer frame. Returns a dict; 'accepted' says whether to use it."""
        started = time.monotonic()
        result = {'accepted': False, 'reason': 'not_anchored', 'score': None, 'contrast': None,
                  'center_px': None, 'bbox': None, 'frames_since_anchor': self.frames_since_anchor,
                  'anchor_age_ms': None, 'search_px': None, 'ms': 0.}
        def done(reason):
            result['reason'] = reason
            result['ms'] = (time.monotonic() - started) * 1000.
            return result
        if not self.anchored:
            return done('not_anchored')
        last_ms, last_centre = self.history[-1]
        result['anchor_age_ms'] = age = timestamp_ms - self.anchor_ms
        if timestamp_ms <= last_ms:
            return done('not_newer')
        if age > self.max_age_ms or self.frames_since_anchor >= self.max_frames:
            return done('detector_anchor_too_old')
        dt = (timestamp_ms - last_ms) / 1000.
        predicted = np.asarray(last_centre) + self.velocity() * dt
        # Search for any motion up to max_speed around the prediction, but at most one ball size: the
        # correlation cost grows with the window area (a 100 ms gap at full speed would be 300 px).
        search = min(max(self.min_search_px, self.max_speed_px_s * dt), max(self.box_size) * self.max_search_balls)
        result['search_px'] = search
        th, tw = self.template.shape[:2]
        k = self.factor
        steps = int(math.ceil(search / k))  # search radius in working pixels
        # Window = template footprint + search on each side, in whole working pixels, kept inside the frame.
        centre_x, centre_y = predicted + self.offset
        x1 = int(round(centre_x - tw * k / 2.)) - steps * k
        y1 = int(round(centre_y - th * k / 2.)) - steps * k
        x2, y2 = x1 + (tw + 2 * steps) * k, y1 + (th + 2 * steps) * k
        if x1 < 0:  # clip to the frame on whole working pixels
            x1 += int(math.ceil(-x1 / float(k))) * k
        if y1 < 0:
            y1 += int(math.ceil(-y1 / float(k))) * k
        if x2 > frame.shape[1]:
            x2 -= int(math.ceil((x2 - frame.shape[1]) / float(k))) * k
        if y2 > frame.shape[0]:
            y2 -= int(math.ceil((y2 - frame.shape[0]) / float(k))) * k
        size = ((x2 - x1) // k, (y2 - y1) // k)
        if size[0] < tw + 2 or size[1] < th + 2:
            return done('search_window_outside_frame')
        window = self._channels(cv2.resize(frame[y1:y2, x1:x2], size, interpolation=cv2.INTER_AREA))
        response = cv2.matchTemplate(window, self.template, cv2.TM_CCOEFF_NORMED)
        _, score, _, peak = cv2.minMaxLoc(response)
        result['score'] = float(score)
        # Distinctness: the best response more than ~one ball width away must be clearly lower.
        px, py = peak
        guard = max(2, int(round(.6 * max(tw, th))))
        masked = response.copy()
        masked[max(0, py - guard):py + guard + 1, max(0, px - guard):px + guard + 1] = -1.
        runner_up = float(masked.max()) if masked.size and masked.max() > -1. else -1.
        result['contrast'] = contrast = float(score - max(runner_up, 0.))
        if not math.isfinite(score) or score < self.min_score:
            return done('low_correlation')
        if runner_up > -1. and contrast < self.min_contrast:
            return done('ambiguous_peak')
        offset = [float(px), float(py)]
        for axis, (index, limit) in enumerate(((px, response.shape[1]), (py, response.shape[0]))):
            if 0 < index < limit - 1:
                neighbours = (response[py, px - 1], response[py, px + 1]) if axis == 0 else \
                    (response[py - 1, px], response[py + 1, px])
                denominator = neighbours[0] - 2. * score + neighbours[1]
                if denominator < 0:
                    offset[axis] += float(np.clip(.5 * (neighbours[0] - neighbours[1]) / denominator, -.5, .5))
        # Template top-left at offset in the window -> template centre -> ball centre, source pixels.
        centre = np.array([x1 + (offset[0] + tw / 2.) * k, y1 + (offset[1] + th / 2.) * k]) - self.offset
        if not np.isfinite(centre).all():
            return done('invalid_estimate')
        half = np.array(self.box_size) / 2.
        box = np.concatenate((centre - half, centre + half))
        box[[0, 2]] = np.clip(box[[0, 2]], 0, frame.shape[1])
        box[[1, 3]] = np.clip(box[[1, 3]], 0, frame.shape[0])
        self.history.append((timestamp_ms, centre))
        self.history = self.history[-self.history_length:]
        self.frames_since_anchor += 1
        result.update(accepted=True, center_px=[float(v) for v in centre], bbox=[float(v) for v in box],
                      frames_since_anchor=self.frames_since_anchor)
        return done('tracked')
