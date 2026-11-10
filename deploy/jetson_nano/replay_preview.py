"""Replay a saved realtime.py record into the live preview page.

Detection, tracking and angles come from the record. The pan dry-run planner is
recomputed here with the given --pan-* options, so smoothing, velocity gain and
the active path can be compared on the same recorded motion. Times are rebased
onto this computer's monotonic clock while keeping each frame's recorded host
age. Frames come from --video (a paced simulation's source: frame index =
capture sequence) or a gray placeholder with the recorded box.

    python3 replay_preview.py --records results/....jsonl --video P1014364.MP4 --pan-smooth-ms 150
"""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np

from gimbal_bridge import PanBridge, add_pan_arguments, config_from_args
from live_preview import Preview
from realtime import fresh_state


class FrameSource(object):
    """Sequential video frames by index, or a placeholder when absent."""

    def __init__(self, video, display_width):
        self.capture = cv2.VideoCapture(str(video)) if video else None
        if self.capture is not None and not self.capture.isOpened():
            raise ValueError('Cannot open --video')
        self.index, self.image, self.display_width = -1, None, display_width

    def get(self, sequence, size):
        if self.capture is None:
            return self.placeholder(size)
        while self.index < sequence:
            ok, image = self.capture.read()
            if not ok:
                return self.placeholder(size)
            self.index += 1
            self.image = image
        scale = self.display_width / float(self.image.shape[1])
        return cv2.resize(self.image, (self.display_width, int(round(self.image.shape[0] * scale))))

    def placeholder(self, size):
        width = self.display_width
        height = int(round(width * size[1] / float(size[0])))
        image = np.full((height, width, 3), 38, np.uint8)
        cv2.putText(image, 'Recorded replay: no stored camera frame', (16, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, .7, (150, 165, 145), 1)
        return image

    def close(self):
        if self.capture is not None:
            self.capture.release()


def load_rows(path):
    metadata, rows = {}, []
    with Path(path).open() as handle:
        for line in handle:
            row = json.loads(line)
            if row.get('type') == 'metadata':
                metadata = row
            elif 'capture_monotonic_s' in row:
                row.pop('gimbal', None)
                rows.append(row)
    if not rows:
        raise ValueError('The record has no frames')
    return metadata, rows


def replay(rows, bridge, preview, frames, max_age_ms, speed=1., loops=1, clock=time.monotonic, sleep=time.sleep):
    """Publish every row at its recorded pace; returns the number published."""
    published = 0
    for _ in range(loops):
        bridge.smoother.reset()
        start, first = clock(), rows[0]['capture_monotonic_s']
        for row in rows:
            due = start + (row['capture_monotonic_s'] - first) / speed
            wait = due - clock()
            if wait > 0:
                sleep(wait)
            age_s = row.get('host_frame_age_ms', 0.) / 1000.
            now = clock()
            frame = deepcopy(row)
            frame['capture_monotonic_s'] = now - age_s
            frame['replay'] = True
            frame = fresh_state(frame, now, max_age_ms)
            frame['gimbal'] = bridge.update(frame, now)
            preview.publish(frames.get(frame['sequence'], frame['source_size']), frame)
            published += 1
    return published


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--records', type=Path, required=True)
    parser.add_argument('--video', type=Path, help='Paced-simulation source video, frame index = sequence')
    parser.add_argument('--port', type=int, default=8879)
    parser.add_argument('--speed', type=float, default=1.)
    parser.add_argument('--loops', type=int, default=1)
    parser.add_argument('--display-width', type=int, default=960)
    parser.add_argument('--linger', type=float, default=10., help='Seconds to keep serving after the last frame')
    add_pan_arguments(parser)
    args = parser.parse_args(argv)
    if not math.isfinite(args.speed) or args.speed <= 0 or args.loops < 1 or args.display_width < 64:
        parser.error('Speed must be positive, loops >=1 and display width >=64')
    try:
        config = config_from_args(args)
    except ValueError as error:
        parser.error(str(error))
    metadata, rows = load_rows(args.records)
    bridge = PanBridge(config)
    frames = FrameSource(args.video, args.display_width)
    preview = Preview(args.port, metadata.get('max_age_ms', 500.))
    try:
        count = replay(rows, bridge, preview, frames, metadata.get('max_age_ms', 500.), args.speed, args.loops)
        print(json.dumps({'published': count, 'gimbal': bridge.summary()}), flush=True)
        time.sleep(args.linger)
    except KeyboardInterrupt:
        pass
    finally:
        preview.close()
        frames.close()


if __name__ == '__main__':
    main()
