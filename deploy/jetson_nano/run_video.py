"""Offline single-ball evaluation on Nano, without the desktop web viewer."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace
import cv2
import numpy as np

from motion import TargetMotion
from trt_runtime import Engine
from vision import preprocess, select_ball, yaw_rate, decode_one2one


def sha256(path):
    digest = hashlib.sha256()
    with open(str(path), 'rb') as source:
        for chunk in iter(lambda: source.read(1024*1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', default='yolo26n.engine')
    parser.add_argument('--video', default='sample.avi')
    parser.add_argument('--geometry', default='sample_geometry.json')
    parser.add_argument('--output', default='annotated.avi')
    parser.add_argument('--records', default='observations.jsonl')
    parser.add_argument('--threshold', type=float, default=0.5)
    parser.add_argument('--head', choices=('one2many','one2one'), default='one2many')
    parser.add_argument('--tracker-config', help='JSON BoT-SORT configuration; no ReID')
    args = parser.parse_args()
    if not 0 <= args.threshold <= 1:
        parser.error('Threshold must be in [0,1]')
    paths = [Path(p).resolve() for p in (args.engine, args.video, args.geometry, args.output, args.records)]
    if len(set(paths)) != len(paths):
        parser.error('Input and output paths must be distinct')
    geometry = json.loads(Path(args.geometry).read_text())
    source_hash = sha256(args.video)
    if geometry.get('video_sha256') != source_hash:
        raise ValueError('Geometry is bound to a different video; do not reuse sample calibration for a camera')
    capture = cv2.VideoCapture(args.video)
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not capture.isOpened() or not math.isfinite(fps) or fps <= 0:
        raise ValueError('Cannot open a video with a valid frame rate')
    engine, writer = None, None
    count, start = 0, time.monotonic()
    try:
        engine = Engine(args.engine)
        tracker = None
        tracker_config = None
        if args.tracker_config:
            if args.head != 'one2one':
                raise ValueError('This BoT-SORT adapter requires the one-to-one export')
            from tracking import BOTSORT, apply_tracker
            tracker_config = json.loads(Path(args.tracker_config).read_text())
            tracker = BOTSORT(SimpleNamespace(**tracker_config))
        motion = TargetMotion()
        timing = {name: [] for name in ('decode','preprocess','inference_with_copies','postprocess_tracking','geometry_overlay','encode_records')}
        with open(args.records, 'w') as records:
            metadata = {'type': 'metadata', 'video_sha256': source_hash,
                        'engine_sha256': sha256(args.engine), 'threshold': args.threshold,
                        'fps': fps, 'geometry': geometry,
                        'imgsz': engine.imgsz, 'head': args.head, 'tracker': tracker_config,
                        'tracker_config_sha256': sha256(args.tracker_config) if args.tracker_config else None,
                        'runtime': {'python': __import__('platform').python_version(), 'numpy': np.__version__, 'opencv': cv2.__version__},
                        'control_eligible': False,
                        'timestamp_basis': 'frame_index / nominal_video_fps'}
            records.write(json.dumps(metadata, allow_nan=False)+'\n')
            while True:
                tick = time.monotonic()
                ok, frame = capture.read()
                if not ok:
                    break
                timing['decode'].append((time.monotonic()-tick)*1000)
                height, width = frame.shape[:2]
                if [width, height] != geometry['video_image_size']:
                    raise ValueError('Video dimensions differ from geometry')
                if writer is None:
                    writer = cv2.VideoWriter(args.output, cv2.VideoWriter_fourcc(*'MJPG'), fps, (width, height))
                    if not writer.isOpened():
                        raise RuntimeError('Cannot create MJPEG output')
                tick = time.monotonic()
                tensor, transform = preprocess(frame,engine.imgsz)
                timing['preprocess'].append((time.monotonic()-tick)*1000)
                tick = time.monotonic()
                raw = engine.infer(tensor)
                timing['inference_with_copies'].append((time.monotonic()-tick)*1000)
                tick = time.monotonic()
                if args.head == 'one2one':
                    detections = decode_one2one(raw,transform,width,height,confidence=0.1)
                    if tracker is not None:
                        detections = apply_tracker(tracker,detections,frame)
                    qualified = [d for d in detections if d['confidence'] >= args.threshold]
                    selected = max(qualified,key=lambda d:d['confidence']) if qualified else None
                else:
                    selected = select_ball(raw, transform, width, height, args.threshold)
                    detections = [selected] if selected else []
                timing['postprocess_tracking'].append((time.monotonic()-tick)*1000)
                tick = time.monotonic()
                estimate = motion.update(count * 1000.0 / fps, selected, (width, height))
                rate, reason = None, estimate['reason']
                if selected is not None and estimate['status'] == 'observed' and estimate['velocity_px_s'] is not None:
                    try:
                        rate = yaw_rate(estimate['filtered_center_px'], estimate['velocity_px_s'], geometry)
                        reason = 'approximate_photo_geometry'
                    except ValueError as error:
                        reason = str(error)
                if selected:
                    x1, y1, x2, y2 = [int(round(x)) for x in selected['bbox']]
                    cv2.rectangle(frame, (x1,y1), (x2,y2), (0,255,0), 2)
                    cv2.putText(frame, 'B1 T{} {:.2f}'.format(selected['track_id'],selected['confidence']), (x1,max(18,y1-5)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)
                text = ('Yaw: {:+.2f} deg/s (approx)'.format(math.degrees(rate)) if rate is not None
                        else 'Yaw unavailable: ' + reason)
                cv2.rectangle(frame, (0,height-30), (width,height), (0,0,0), -1)
                cv2.putText(frame, text, (8,height-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,255), 1)
                timing['geometry_overlay'].append((time.monotonic()-tick)*1000)
                tick = time.monotonic()
                writer.write(frame)
                records.write(json.dumps({'frame': count, 'timestamp_ms': count*1000.0/fps,
                                          'detections': detections,
                                          'selected': selected, 'motion': estimate,
                                          'yaw_rate_rad_s': rate,
                                          'yaw_rate_deg_s': None if rate is None else math.degrees(rate),
                                          'reason': reason, 'control_eligible': False}, allow_nan=False)+'\n')
                timing['encode_records'].append((time.monotonic()-tick)*1000)
                count += 1
                if count % 30 == 0:
                    print('Processed {} frames'.format(count), flush=True)
        if count == 0:
            raise RuntimeError('No frames were decoded')
        elapsed = time.monotonic()-start
        summary = {'frames':count,'wall_seconds_including_engine_load':elapsed,'offline_fps':count/elapsed,
                   'stages_ms': {name:{'mean':float(np.mean(values)),'p50':float(np.percentile(values,50)),
                                      'p95':float(np.percentile(values,95))} for name,values in timing.items()},
                   'timing_scope':'Sequential offline pipeline; inference includes host/device copies; not capture latency'}
        Path(args.records+'.summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(json.dumps(summary,indent=2))
        print('Processed {} frames in {:.1f}s; this is offline processing time, not camera latency'.format(count,elapsed))
    finally:
        capture.release()
        if writer is not None:
            writer.release()
        if engine is not None:
            engine.close()


if __name__ == '__main__':
    main()
