"""Measure continuous candidate inference and coverage; not a live latency test."""
import argparse
import json
from pathlib import Path
import time
import cv2
import numpy as np
from realtime import Processor, LivePhotoBinding, file_sha256


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', required=True)
    parser.add_argument('--video', required=True)
    parser.add_argument('--tracker-config', default='configs/ball_botsort.json')
    parser.add_argument('--frames', type=int, default=690)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--roi', action='store_true')
    parser.add_argument('--flow-roi', action='store_true')
    parser.add_argument('--opencv-threads',type=int,choices=(1,2,3,4),default=1)
    parser.add_argument('--detector-blur-sigma',type=float,default=0.)
    parser.add_argument('--photo-profile',type=Path)
    parser.add_argument('--focal-mm',type=float)
    parser.add_argument('--capture-mode')
    parser.add_argument('--photo-mapping',choices=('center_crop','full_frame_resize'))
    args = parser.parse_args()
    if args.flow_roi and not args.roi:
        parser.error('--flow-roi requires --roi')
    if args.photo_profile and (args.focal_mm is None or not args.capture_mode or not args.photo_mapping):
        parser.error('Photo estimate requires explicit focal length, capture mode and mapping')
    args.output.mkdir(parents=True, exist_ok=True)
    if (args.output/'frames.jsonl').exists():
        parser.error('Choose a new output directory')
    (args.output/'environment.json').write_text(json.dumps({
        'command_options': {k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()},
        'runtime_file_sha256': {name:file_sha256(Path(__file__).with_name(name))
            for name in ('benchmark_realtime.py','realtime.py','trt_runtime.py','vision.py','tracking.py','flow_roi.py')},
        'runtime': {'python':__import__('platform').python_version(),'numpy':np.__version__,'opencv':cv2.__version__}
    },indent=2)+'\n')
    cv2.setNumThreads(args.opencv_threads)
    capture = cv2.VideoCapture(args.video)
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not capture.isOpened() or not np.isfinite(fps) or fps <= 0:
        raise RuntimeError('Cannot open video with valid FPS')
    processor = None
    start = time.monotonic()
    rows, times, stages, selected = [], [], [], 0
    flow_accepted = flow_used = 0
    try:
        print('Loading TensorRT engine...', flush=True)
        photo = LivePhotoBinding(json.loads(args.photo_profile.read_text()),args.focal_mm,args.photo_mapping,
                    args.capture_mode,source_route='GH5 recording exact-pixel proxy; photo-to-video mapping unverified') if args.photo_profile else None
        processor = Processor(args.engine, args.tracker_config, roi=args.roi,flow_roi=args.flow_roi,
                              photo_binding=photo,detector_blur_sigma=args.detector_blur_sigma)
        with (args.output/'frames.jsonl').open('x') as output:
            for index in range(args.frames):
                tick = time.monotonic()
                ok, image = capture.read()
                if not ok:
                    break
                row, _ = processor.process(image, index*1000./fps)
                row['frame_id'] = index
                output.write(json.dumps(row, allow_nan=False)+'\n'); output.flush()
                rows.append(index)
                selected += row['selected'] is not None
                flow_accepted += row['optical_flow_roi']['accepted']
                flow_used += row['optical_flow_roi']['used']
                times.append((time.monotonic()-tick)*1000.)
                stages.append(row['timings_ms'])
                if (index+1)%60 == 0:
                    print('Processed {}'.format(index+1), flush=True)
        elapsed = time.monotonic()-start
        tail = times[10:]
        summary = {'frames': len(rows), 'selected_frames': selected, 'wall_seconds_including_load': elapsed,
            'offline_fps_including_load': len(rows)/elapsed, 'steady_fps_after_first_10': 1000./float(np.mean(tail)) if tail else None,
            'steady_pipeline_ms': {'p50': float(np.median(tail)), 'p95': float(np.percentile(tail,95))} if tail else None,
            'steady_stages_ms': {k: {'p50': float(np.median([s[k] for s in stages[10:]])),
                'p95': float(np.percentile([s[k] for s in stages[10:]],95))} for k in stages[0]} if tail else None,
            'engine': args.engine, 'engine_sha256': file_sha256(args.engine),
            'input_shape': list(processor.engine.input_shape), 'video': args.video,
            'video_sha256': file_sha256(args.video), 'fps': fps,
            'roi_enabled': args.roi, 'flow_roi_enabled':args.flow_roi,'opencv_threads':args.opencv_threads,
            'flow_proposals_accepted':flow_accepted,
            'flow_proposals_used':flow_used,
            'single_ball_threshold': .5, 'detector_confidence': .1, 'tracker': json.loads(Path(args.tracker_config).read_text()),
            'scope': 'Sequential decode + detector + selected tracker + shared motion/geometry; no preview JPEG; no camera latency; no frame skipping'}
        (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(json.dumps(summary,indent=2),flush=True)
    finally:
        capture.release()
        if processor:
            processor.close()


if __name__ == '__main__':
    main()
