"""Export lower-cost YOLO26 candidates without changing the desktop configuration."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--models', nargs='+', choices=['yolo26n', 'yolo26s'], default=['yolo26n', 'yolo26s'])
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=384)
    parser.add_argument('--output', type=Path, default=ROOT / 'results/nano_realtime')
    args = parser.parse_args()
    if min(args.width, args.height) < 32 or args.width % 32 or args.height % 32:
        parser.error('Dimensions must be positive multiples of 32')
    import torch
    from ultralytics import YOLO
    import ultralytics
    torch.set_num_threads(4)
    args.output.mkdir(parents=True, exist_ok=True)
    for name in args.models:
        stem = '{}_{}x{}'.format(name, args.width, args.height)
        destination = args.output / (stem + '.pt')
        shutil.copy2(ROOT / 'models' / (name + '.pt'), destination)
        model = YOLO(str(destination))
        head = model.model.model[-1]
        head.cv2 = copy.deepcopy(head.one2one_cv2)
        head.cv3 = copy.deepcopy(head.one2one_cv3)
        model.model.end2end = False
        model.export(format='onnx', imgsz=[args.height, args.width], batch=1, opset=12,
                     dynamic=False, simplify=False, end2end=False, nms=False, device='cpu')
        destination.unlink()
        onnx = args.output / (stem + '.onnx')
        metadata = {'model': name, 'source_model_sha256': digest(ROOT / 'models' / (name + '.pt')),
                    'onnx_sha256': digest(onnx), 'input_shape': [1, 3, args.height, args.width],
                    'opset': 12, 'ultralytics': ultralytics.__version__,
                    'head': 'trained one-to-one weights, CPU global top-300',
                    'detector_confidence': .1, 'single_ball_threshold': .5,
                    'purpose': 'Nano speed/quality experiment; no real-time rate promised'}
        onnx.with_suffix('.export.json').write_text(json.dumps(metadata, indent=2) + '\n')
        print(onnx)


if __name__ == '__main__':
    main()
