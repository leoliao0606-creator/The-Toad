"""Compare the GPU letterbox with the CPU path on real frames, then time both (run on the Nano).

For each frame it checks the tracker image, the detector tensor and the detector output (raw ball
score and decoded boxes) for the full frame and for crops, including crops smaller than the engine
input (the enlargement path). Writes a JSON report; exits non-zero if any check fails its tolerance.

    python3 verify_gpu_preprocess.py --engine models/yolo26s_448x256.engine \
        --video videos/P1014364.MP4 --size 1280x720 --output results/gpu-preprocess-check.json
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np


def frames_from(paths, video, size, count):
    images = [cv2.imread(str(p)) for p in paths]
    images = [i for i in images if i is not None]
    if video:
        capture = cv2.VideoCapture(str(video))
        total = int(capture.get(cv2.CAP_PROP_FRAME_COUNT)) or count
        for index in np.linspace(0, total - 1, count).astype(int):
            capture.set(cv2.CAP_PROP_POS_FRAMES, int(index))
            ok, frame = capture.read()
            if ok:
                images.append(frame)
        capture.release()
    return [cv2.resize(i, size, interpolation=cv2.INTER_AREA) if (i.shape[1], i.shape[0]) != size else i
            for i in images]


def crops_for(width, height, input_shape, rng):
    th, tw = input_shape
    crops = [(0, 0, width, height)]
    for _ in range(3):  # larger than the engine input: area path
        w, h = rng.randint(tw + 1, width + 1), rng.randint(th + 1, height + 1)
        x, y = rng.randint(0, width - w + 1), rng.randint(0, height - h + 1)
        crops.append((x, y, x + w, y + h))
    w, h = rng.randint(tw // 2, tw), rng.randint(th // 2, th)  # smaller: enlargement path
    x, y = rng.randint(0, width - w + 1), rng.randint(0, height - h + 1)
    crops.append((x, y, x + w, y + h))
    return crops


def main():
    from realtime import prepare_frame, fit_frame
    from trt_runtime import Engine
    from vision import decode_one2one
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', required=True)
    parser.add_argument('--video', type=Path)
    parser.add_argument('--images', type=Path, nargs='*', default=[])
    parser.add_argument('--size', default='1280x720')
    parser.add_argument('--frames', type=int, default=12)
    parser.add_argument('--timing-runs', type=int, default=60)
    parser.add_argument('--opencv-threads', type=int, default=3)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(args.opencv_threads)
    size = tuple(int(v) for v in args.size.split('x'))
    frames = frames_from(args.images, args.video, size, args.frames)
    if not frames:
        parser.error('No frames read')
    engine = Engine(args.engine)
    rng = np.random.RandomState(7)
    checks, worst = [], {'area_image_max': 0, 'area_image_frac': 0., 'zoom_image_max': 0,
                         'tensor_max': 0., 'score_max': 0., 'box_max_px': 0.}
    try:
        for index, frame in enumerate(frames):
            height, width = frame.shape[:2]
            for crop in crops_for(width, height, engine.input_shape, rng):
                x1, y1, x2, y2 = crop
                region, tensor, transform = prepare_frame(frame[y1:y2, x1:x2], engine.input_shape)
                cpu_raw = engine.infer(tensor)
                cpu_tensor = tensor.copy()
                gpu_raw, gpu_image, gpu_size, gpu_transform = engine.infer_frame(frame, crop)
                gpu_tensor = np.empty_like(cpu_tensor)
                engine.call('cuMemcpyDtoH_v2', gpu_tensor.ctypes.data, engine.pointers[engine.input_index],
                            gpu_tensor.nbytes)
                cpu_image = fit_frame(frame, engine.input_shape)
                zoom = (x2 - x1) < region.shape[1] or (y2 - y1) < region.shape[0]
                image_diff = np.abs(gpu_image.astype(int) - cpu_image.astype(int))
                cpu_dets = decode_one2one(cpu_raw, transform, region.shape[1], region.shape[0], confidence=.1)
                gpu_dets = decode_one2one(gpu_raw, gpu_transform, gpu_size[0], gpu_size[1], confidence=.1)
                score_diff = float(abs(cpu_raw[0, 36].max() - gpu_raw[0, 36].max()))
                box_diff = (float(np.max(np.abs(np.subtract(cpu_dets[0]['bbox'], gpu_dets[0]['bbox']))))
                            if cpu_dets and gpu_dets else None)
                check = {'frame': index, 'crop': list(crop), 'zoom': bool(zoom),
                         'geometry_equal': gpu_size == (region.shape[1], region.shape[0]) and gpu_transform == transform,
                         'tracker_image_max_diff': int(image_diff.max()),
                         'tracker_image_diff_fraction': float((image_diff > 0).mean()),
                         'tensor_max_diff': float(np.abs(gpu_tensor - cpu_tensor).max()),
                         'tensor_diff_fraction': float((gpu_tensor != cpu_tensor).mean()),
                         'ball_score_cpu': float(cpu_raw[0, 36].max()), 'ball_score_diff': score_diff,
                         'detections_cpu_gpu': [len(cpu_dets), len(gpu_dets)], 'top_box_max_diff_px': box_diff}
                checks.append(check)
                key = 'zoom' if zoom else 'area'
                worst['tensor_max'] = max(worst['tensor_max'], check['tensor_max_diff']) if not zoom else worst['tensor_max']
                worst[key + '_image_max'] = max(worst[key + '_image_max'], check['tracker_image_max_diff'])
                if not zoom:
                    worst['area_image_frac'] = max(worst['area_image_frac'], check['tracker_image_diff_fraction'])
                worst['score_max'] = max(worst['score_max'], score_diff)
                if box_diff is not None:
                    worst['box_max_px'] = max(worst['box_max_px'], box_diff)
        frame = frames[0]
        full = (0, 0, frame.shape[1], frame.shape[0])
        def timed(function):
            function()
            values = []
            for _ in range(args.timing_runs):
                start = time.monotonic()
                function()
                values.append((time.monotonic() - start) * 1000.)
            return {'p50_ms': float(np.median(values)), 'p95_ms': float(np.percentile(values, 95))}
        timing = {
            'cpu_prepare_frame': timed(lambda: prepare_frame(frame, engine.input_shape)),
            'cpu_prepare_plus_infer': timed(lambda: engine.infer(prepare_frame(frame, engine.input_shape)[1])),
            'gpu_letterbox_plus_infer': timed(lambda: engine.infer_frame(frame, full)),
            'gpu_letterbox_only': timed(lambda: engine.letterbox.letterbox(
                frame, full, engine.input_shape, engine.pointers[engine.input_index])),
            'infer_only': timed(lambda: engine._execute()),
        }
    finally:
        engine.close()
    passed = all(c['geometry_equal'] for c in checks) and worst['area_image_max'] <= 1 \
        and worst['area_image_frac'] <= .001 and worst['zoom_image_max'] <= 2 and worst['score_max'] <= .02
    report = {'engine': args.engine, 'frame_size': list(size), 'frames': len(frames), 'checks': checks,
              'worst': worst, 'timing': timing, 'passed': bool(passed),
              'tolerances': 'area-path tracker image <=1 grey level on <=0.1% of pixels; enlargement <=2; '
                            'raw ball score <=0.02'}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'worst': worst, 'timing': timing, 'passed': passed}, indent=2))
    raise SystemExit(0 if passed else 1)


if __name__ == '__main__':
    main()
