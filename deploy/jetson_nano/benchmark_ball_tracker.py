"""Is between-detection tracking accurate enough? Replay a clip at the live detector cadence (run on the Nano).

1. Reference: the full detector pipeline (TensorRT YOLO + ByteTrack + single-ball selection) on every
   frame, saved as JSONL and reused on later runs.
2. Replay: a detection of frame k becomes available latency_ms after frame k, one every period_ms (the
   live pipelined loop: about 87 ms and 43 ms at 720p). The template tracker runs on every frame from
   the newest available detection, as realtime.py --track-between does.
3. Compare per frame with the reference detection of that same frame:
   - stale: the newest available detection (what the planner has today between results),
   - tracker: the tracker's estimate when accepted (else the stale detection).

The reference is the detector itself, so its own jitter is part of every error; differences between
the columns are what matters. Example (clip recorded with record_capture.sh):

    python3 benchmark_ball_tracker.py --engine models/yolo26s_448x256.engine \
        --video results/rig-clip.mkv --output results/tracker-study.json
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np


def open_video(path):
    """OpenCV's own reader, or GStreamer for record_capture.sh .mkv files where FFmpeg is missing."""
    capture = cv2.VideoCapture(str(path))
    if capture.isOpened():
        return capture
    decode = 'matroskademux ! jpegdec' if str(path).endswith('.mkv') else 'decodebin'
    pipeline = 'filesrc location="{}" ! {} ! videoconvert ! video/x-raw,format=BGR ! appsink sync=false'.format(
        path, decode)
    capture = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not capture.isOpened():
        raise RuntimeError('Cannot open ' + str(path))
    return capture


def stream_frames(path, size, limit):
    """(index, container time ms, frame); frames are streamed, a 720p minute would not fit in 2 GB."""
    capture = open_video(path)
    index = 0
    try:
        while not limit or index < limit:
            ok, frame = capture.read()
            if not ok:
                break
            position = capture.get(cv2.CAP_PROP_POS_MSEC)
            if size and (frame.shape[1], frame.shape[0]) != size:
                frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
            yield index, position, frame
            index += 1
    finally:
        capture.release()


def frame_times(path, limit):
    """Container time stamps (ms from the first frame), or the nominal rate when they are unusable."""
    capture = open_video(path)
    fps = capture.get(cv2.CAP_PROP_FPS) or 0.
    times = []
    while (not limit or len(times) < limit) and capture.grab():
        times.append(capture.get(cv2.CAP_PROP_POS_MSEC))
    capture.release()
    times = np.asarray(times, float)
    if len(times) < 2 or not np.all(np.diff(times) > 0):
        times = np.arange(len(times)) * 1000. / (fps if fps > 0 else 30.)
    return times - times[0], fps


def reference_detections(args, times, size):
    if args.reference.exists():
        rows = [json.loads(line) for line in args.reference.read_text().splitlines()]
        if len(rows) == len(times):
            print('Reusing reference ' + str(args.reference), flush=True)
            return rows
    from realtime import Processor
    processor = Processor(args.engine, args.tracker_config, args.threshold, gpu_preprocess=True)
    rows = []
    try:
        processor.warmup()
        for index, _, frame in stream_frames(args.video, size, len(times)):
            time_ms = times[index]
            row, _ = processor.process(frame, float(time_ms))
            selected = row['selected']
            rows.append({'index': index, 'time_ms': float(time_ms),
                         'bbox': selected['bbox'] if selected else None,
                         'confidence': selected['confidence'] if selected else None})
            if index % 100 == 0:
                print('reference {}/{}'.format(index, len(times)), flush=True)
    finally:
        processor.close()
    args.reference.parent.mkdir(parents=True, exist_ok=True)
    args.reference.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    return rows


def centre(box):
    return np.array([(box[0] + box[2]) / 2., (box[1] + box[3]) / 2.])


def summary(values):
    values = np.asarray([v for v in values if v is not None], float)
    if not len(values):
        return {'n': 0}
    return {'n': int(len(values)), 'p50': float(np.median(values)), 'p90': float(np.percentile(values, 90)),
            'p95': float(np.percentile(values, 95)), 'max': float(values.max())}


def replay(video, size, times, reference, period_ms, latency_ms, tracker_options):
    from ball_tracker import TemplateTracker
    from collections import OrderedDict
    tracker = TemplateTracker(**tracker_options)
    # Detections start every period_ms on the newest frame; each completes latency_ms later.
    starts, next_start = [], 0.
    for index, time_ms in enumerate(times):
        if time_ms >= next_start:
            starts.append(index)
            next_start = time_ms + period_ms
    arrivals = sorted((times[k] + latency_ms, k) for k in starts)
    pointer, newest_detection = 0, None
    per_frame, track_ms, reasons, corrections = [], [], {}, []
    recent = OrderedDict()  # index -> frame, enough for the detection latency
    keep = int(np.ceil(latency_ms / max(1., float(np.median(np.diff(times))) if len(times) > 1 else 1.))) + 4
    for index, _, frame in stream_frames(video, size, len(times)):
        time_ms = times[index]
        recent[index] = frame
        while len(recent) > keep:
            recent.popitem(last=False)
        while pointer < len(arrivals) and arrivals[pointer][0] <= time_ms:
            k = arrivals[pointer][1]
            pointer += 1
            box = reference[k]['bbox']
            if box is None:
                tracker.reset()
                newest_detection = None
                continue
            if k not in recent:
                raise RuntimeError('Detection latency exceeds the frame buffer')
            correction = tracker.anchor(recent[k], box, float(times[k]))
            if correction is not None:
                corrections.append(float(np.hypot(*correction)))
            newest_detection = (k, centre(box))
        result = tracker.track(frame, float(time_ms))
        reasons[result['reason']] = reasons.get(result['reason'], 0) + 1
        if result['reason'] not in ('not_anchored', 'not_newer'):
            track_ms.append(result['ms'])
        truth = reference[index]['bbox']
        if truth is None or newest_detection is None:
            continue
        truth_centre = centre(truth)
        stale = float(np.hypot(*(newest_detection[1] - truth_centre)))
        tracked = float(np.hypot(*(np.asarray(result['center_px']) - truth_centre))) if result['accepted'] else None
        per_frame.append({'index': index, 'detection_age_ms': float(time_ms - times[newest_detection[0]]),
                          'frames_since_anchor': result['frames_since_anchor'], 'stale_px': stale,
                          'tracker_px': tracked, 'score': result['score'],
                          'ball_px': float(max(truth[2] - truth[0], truth[3] - truth[1])),
                          'used_px': tracked if tracked is not None else stale})
    by_frames = {}
    for row in per_frame:
        if row['tracker_px'] is not None:
            by_frames.setdefault(min(row['frames_since_anchor'], 8), []).append(row['tracker_px'])
    return {'frames_compared': len(per_frame),
            'accepted_fraction': float(np.mean([r['tracker_px'] is not None for r in per_frame])) if per_frame else None,
            'stale_detection_error_px': summary(r['stale_px'] for r in per_frame),
            'tracker_error_px_when_accepted': summary(r['tracker_px'] for r in per_frame),
            'stale_error_px_same_frames': summary(r['stale_px'] for r in per_frame if r['tracker_px'] is not None),
            'stale_error_px_rejected_frames': summary(r['stale_px'] for r in per_frame if r['tracker_px'] is None),
            'used_error_px': summary(r['used_px'] for r in per_frame),
            'tracker_error_by_frames_since_anchor': {str(k): summary(v) for k, v in sorted(by_frames.items())},
            'anchor_correction_px': summary(corrections),
            'track_ms': summary(track_ms), 'reasons': reasons,
            'ball_size_px': summary(r['ball_px'] for r in per_frame),
            'worst_frames': sorted(per_frame, key=lambda r: -(r['tracker_px'] or 0))[:10]}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--engine', help='Needed only to build the reference')
    parser.add_argument('--tracker-config', default='bytetrack_realtime.json')
    parser.add_argument('--threshold', type=float, default=.5)
    parser.add_argument('--video', type=Path, required=True)
    parser.add_argument('--size', default='1280x720', help='Resize frames to the live capture size')
    parser.add_argument('--limit', type=int, default=0, help='Use only the first N frames')
    parser.add_argument('--reference', type=Path, help='Per-frame detector JSONL (default: next to --output)')
    parser.add_argument('--period-ms', type=float, nargs='+', default=[43.], help='Detector start interval(s)')
    parser.add_argument('--latency-ms', type=float, nargs='+', default=[87.], help='Frame read to detection result')
    parser.add_argument('--template-px', type=int, nargs='+', default=[40])
    parser.add_argument('--min-score', type=float, default=.6)
    parser.add_argument('--max-age-ms', type=float, default=200.)
    parser.add_argument('--gray', choices=['off', 'on', 'both'], default='off', help='Grayscale template matching')
    parser.add_argument('--opencv-threads', type=int, default=3)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(args.opencv_threads)
    size = tuple(int(v) for v in args.size.split('x')) if args.size else None
    args.reference = args.reference or args.output.with_suffix('.reference.jsonl')
    started = time.monotonic()
    times, fps = frame_times(args.video, args.limit)
    print('{} frames, {:.1f} fps nominal, {:.1f} s'.format(len(times), fps, times[-1] / 1000.), flush=True)
    if not args.reference.exists() and not args.engine:
        parser.error('--engine is required to build the reference')
    reference = reference_detections(args, times, size)
    report = {'video': str(args.video), 'frames': len(times), 'fps_nominal': fps,
              'frame_interval_ms_median': float(np.median(np.diff(times))) if len(times) > 1 else None,
              'reference_ball_frames': sum(1 for r in reference if r['bbox']), 'runs': []}
    for period in args.period_ms:
        for latency in args.latency_ms:
            for template_px, gray in [(t, g) for t in args.template_px
                                      for g in {'off': [False], 'on': [True], 'both': [False, True]}[args.gray]]:
                options = {'template_px': template_px, 'min_score': args.min_score, 'max_age_ms': args.max_age_ms,
                           'gray': gray}
                result = replay(args.video, size, times, reference, period, latency, options)
                result.update(period_ms=period, latency_ms=latency, tracker=options)
                report['runs'].append(result)
                print('period {:.0f} latency {:.0f} template {}{}: accepted {:.0%}, stale p50/p95 {:.1f}/{:.1f} px, '
                      'tracker p50/p95 {:.1f}/{:.1f} px, used p95 {:.1f} px, {:.2f} ms'.format(
                          period, latency, template_px, ' gray' if gray else '', result['accepted_fraction'] or 0,
                          result['stale_detection_error_px'].get('p50', float('nan')),
                          result['stale_detection_error_px'].get('p95', float('nan')),
                          result['tracker_error_px_when_accepted'].get('p50', float('nan')),
                          result['tracker_error_px_when_accepted'].get('p95', float('nan')),
                          result['used_error_px'].get('p95', float('nan')),
                          result['track_ms'].get('p50', float('nan'))), flush=True)
    report['wall_s'] = time.monotonic() - started
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    main()
