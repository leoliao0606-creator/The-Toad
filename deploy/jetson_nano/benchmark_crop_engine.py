"""Does a small crop engine find the ball as well as the full-frame engine? (run on the Nano)

For every frame with a reference ball (benchmark_ball_tracker.py's per-frame full-frame detections),
a square crop of scale x the ball size is centred where the ball was lag_frames earlier (a worse
prediction than the tracker's, on purpose), letterboxed on the GPU into each crop engine, decoded, and the
best ball at or above the selection threshold is compared with the full-frame reference of that frame.

    python3 benchmark_crop_engine.py --crop-engine models/yolo26s_256x256.engine models/yolo26s_192x192.engine \
        --video videos/P1014364.desktop_ffv1.avi --size 960x540 \
        --reference results/tracker-study-p1014364.reference.jsonl --output results/crop-study.json
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from benchmark_ball_tracker import stream_frames, summary
    from trt_runtime import Engine
    from vision import decode_one2one
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--crop-engine', nargs='+', required=True)
    parser.add_argument('--video', type=Path, required=True)
    parser.add_argument('--size', default='1280x720')
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--scale', type=float, nargs='+', default=[1.6, 2., 2.5])
    parser.add_argument('--lag-frames', type=int, default=1)
    parser.add_argument('--threshold', type=float, default=.5)
    parser.add_argument('--opencv-threads', type=int, default=3)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(args.opencv_threads)
    size = tuple(int(v) for v in args.size.split('x')) if args.size else None
    reference = [json.loads(line) for line in args.reference.read_text().splitlines()]
    report = {'video': str(args.video), 'reference': str(args.reference), 'lag_frames': args.lag_frames,
              'threshold': args.threshold, 'runs': []}
    for path in args.crop_engine:
        engine = Engine(path)
        try:
            results = {scale: {'found': [], 'error': [], 'confidence': [], 'ms': [], 'side': []} for scale in args.scale}
            for index, _, frame in stream_frames(args.video, size, len(reference)):
                truth, before = reference[index]['bbox'], reference[index - args.lag_frames]['bbox'] \
                    if index >= args.lag_frames else None
                if truth is None or before is None:
                    continue
                height, width = frame.shape[:2]
                centre = ((before[0] + before[2]) / 2., (before[1] + before[3]) / 2.)
                ball = max(before[2] - before[0], before[3] - before[1])
                truth_centre = np.array([(truth[0] + truth[2]) / 2., (truth[1] + truth[3]) / 2.])
                for scale in args.scale:
                    side = int(round(min(min(width, height), max(engine.input_shape[0] // 2, scale * ball))))
                    x = min(width - side, max(0, int(round(centre[0] - side / 2.))))
                    y = min(height - side, max(0, int(round(centre[1] - side / 2.))))
                    started = time.monotonic()
                    raw, _, detector_size, transform = engine.infer_frame(frame, (x, y, x + side, y + side), False)
                    elapsed = (time.monotonic() - started) * 1000.
                    found = [d for d in decode_one2one(raw, transform, *detector_size, confidence=.1)
                             if d['confidence'] >= args.threshold]
                    entry = results[scale]
                    entry['ms'].append(elapsed)
                    entry['side'].append(side)
                    if not found:
                        entry['found'].append(False)
                        continue
                    best = max(found, key=lambda d: d['confidence'])
                    box = best['bbox']
                    scale_x, scale_y = side / float(detector_size[0]), side / float(detector_size[1])
                    restored = np.array([x + (box[0] + box[2]) / 2. * scale_x, y + (box[1] + box[3]) / 2. * scale_y])
                    entry['found'].append(True)
                    entry['error'].append(float(np.hypot(*(restored - truth_centre))))
                    entry['confidence'].append(best['confidence'])
            for scale, entry in results.items():
                run = {'engine': path, 'input_shape': list(engine.input_shape), 'scale': scale,
                       'frames': len(entry['found']), 'found_fraction': float(np.mean(entry['found'])) if entry['found'] else None,
                       'center_error_px': summary(entry['error']), 'confidence': summary(entry['confidence']),
                       'letterbox_plus_infer_ms': summary(entry['ms']), 'crop_side_px': summary(entry['side'])}
                report['runs'].append(run)
                print('{} scale {}: found {:.1%} of {}, error p50/p95 {:.1f}/{:.1f} px, conf p50 {:.2f}, {:.1f} ms'.format(
                    Path(path).name, scale, run['found_fraction'] or 0, run['frames'],
                    run['center_error_px'].get('p50', float('nan')), run['center_error_px'].get('p95', float('nan')),
                    run['confidence'].get('p50', float('nan')), run['letterbox_plus_infer_ms'].get('p50', float('nan'))),
                    flush=True)
        finally:
            engine.close()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
