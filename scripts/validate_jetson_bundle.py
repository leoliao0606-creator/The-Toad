"""CPU ONNX checks on real sample frames; not a TensorRT/Nano benchmark."""
import hashlib
import json
from pathlib import Path
import sys
import cv2
import numpy as np
import onnxruntime as ort
import torch
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'deploy/jetson_nano'))
sys.path.insert(0, str(ROOT / 'src/toad_vision'))
from motion import TargetMotion
from vision import preprocess, select_ball, yaw_rate


def main():
    bundle = ROOT / 'results/jetson_nano_2gb_bundle'
    geometry = json.loads((bundle/'sample_geometry.json').read_text())
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    session = ort.InferenceSession(str(bundle/'yolo26n.onnx'), options,
                                  providers=['CPUExecutionProvider'])
    torch.set_num_threads(2)
    reference = YOLO(str(ROOT/'models/yolo26n.pt')).model
    reference.end2end = False
    reference = reference.fuse().eval()
    motion, rows, differences = TargetMotion(), [], []
    capture = cv2.VideoCapture(str(bundle/'sample.avi'))
    fps = capture.get(cv2.CAP_PROP_FPS)
    for index in range(150):
        ok, frame = capture.read()
        if not ok:
            raise RuntimeError('Sample ended before 150 frames')
        tensor, transform = preprocess(frame)
        output = session.run(None, {'images': tensor})[0]
        if index in (0,60,120,146):
            with torch.no_grad():
                expected = reference(torch.from_numpy(tensor))[0].numpy()
            np.testing.assert_allclose(output, expected, rtol=1e-3, atol=2e-3)
            differences.append({'frame': index, 'max_abs_raw_head_difference': float(np.max(np.abs(output-expected)))})
        selected = select_ball(output, transform, 640, 360)
        estimate = motion.update(index*1000/fps, selected, (640,360))
        rate = None
        if selected and estimate['status'] == 'observed' and estimate['velocity_px_s']:
            rate = yaw_rate(estimate['filtered_center_px'], estimate['velocity_px_s'], geometry)
        rows.append({'frame': index, 'selected': selected is not None, 'yaw_rate_rad_s': rate})
    capture.release()
    report = {'runtime': 'ONNX Runtime CPU on development computer',
              'onnxruntime': ort.__version__,
              'onnx_sha256': hashlib.sha256((bundle/'yolo26n.onnx').read_bytes()).hexdigest(),
              'raw_head_comparisons': differences, 'frames': len(rows),
              'selected_frames': sum(row['selected'] for row in rows),
              'angular_rate_frames': sum(row['yaw_rate_rad_s'] is not None for row in rows),
              'nano_tensorrt_validation': 'pending',
              'note': 'This is an export and CPU pipeline smoke test, not detection accuracy or a hardware benchmark.'}
    (bundle/'validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
