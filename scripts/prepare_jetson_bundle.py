"""Prepare the original Nano's offline bundle on the development computer."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from toad_vision.photo_calibration import adapt_photo_estimate, interpolate_photo_fits


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as file:
        for block in iter(lambda: file.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--skip-export', action='store_true', help='Use an existing ONNX in the output directory')
    args = parser.parse_args()
    out = ROOT / 'results/jetson_nano_2gb_bundle'
    out.mkdir(parents=True, exist_ok=True)
    source = ROOT.parent / 'test_footage_1/fully_tracked_shot.mp4'
    expected = '79be8cc13e1b5311e570e624b97f3aceec49b4dff8d9cb41d6cc766f32e553cd'
    if digest(source) != expected:
        raise ValueError('Sample source changed; review the focal metadata and geometry before using it')
    for path in (ROOT / 'deploy/jetson_nano').glob('*.py'):
        shutil.copy2(path, out / path.name)
    shutil.copy2(ROOT / 'deploy/jetson_nano/README.md', out / 'README.md')
    shutil.copy2(ROOT / 'src/toad_vision/motion.py', out / 'motion.py')
    shutil.copy2(ROOT / 'models/yolo26n.pt', out / 'yolo26n.pt')
    if not args.skip_export:
        from ultralytics import YOLO
        YOLO(str(out / 'yolo26n.pt')).export(format='onnx', imgsz=320, batch=1,
            opset=12, dynamic=False, simplify=False, end2end=False, nms=False, device='cpu')
    import onnx
    model = onnx.load(str(out / 'yolo26n.onnx'))
    onnx.checker.check_model(model)
    if [(x.domain, x.version) for x in model.opset_import] != [('', 12)]:
        raise ValueError('Expected ONNX opset 12')
    if any(node.op_type == 'Mod' for node in model.graph.node):
        raise ValueError('Old TensorRT cannot parse the end-to-end Mod operator')
    subprocess.run(['ffmpeg', '-nostdin', '-hide_banner', '-loglevel', 'error', '-y',
        '-i', str(source), '-frames:v', '150', '-vf', 'scale=640:360',
        '-an', '-c:v', 'mjpeg', '-q:v', '4', '-threads', '1', str(out / 'sample.avi')], check=True)
    profiles = [json.loads((ROOT / ('calibrations/photo_estimates/photo_%dmm.json' % focal)).read_text())
                for focal in (12, 60)]
    data = interpolate_photo_fits(*profiles, 27.0)
    _, geometry = adapt_photo_estimate(data, width=640, height=360)
    geometry.update(video_sha256=digest(out / 'sample.avi'), source_video_sha256=expected,
                    source_video_name=source.name, sample_transform={
                        'source_size': [3840,2160], 'output_size': [640,360],
                        'frames': 150, 'resize': 'ffmpeg scale', 'focal_mm_assumed': 27.0})
    (out / 'sample_geometry.json').write_text(json.dumps(geometry, indent=2)+'\n')
    # The original PyTorch file is unnecessary on the device.
    (out / 'yolo26n.pt').unlink()
    manifest = {'schema_version': 1, 'target': 'Jetson Nano 2GB / L4T 32.7.1 / TensorRT 8.2.1',
                'export': {'ultralytics': '8.4.102', 'imgsz': 320, 'opset': 12,
                           'dynamic': False, 'end2end': False, 'nms': False},
                'source_model_sha256': digest(ROOT / 'models/yolo26n.pt'),
                'hardware_validation': 'pending actual on-device engine build and inference',
                'files': {p.name: digest(p) for p in sorted(out.iterdir())
                          if p.is_file() and p.name in ('build_engine.py', 'trt_runtime.py', 'vision.py',
                              'run_video.py', 'motion.py', 'yolo26n.onnx', 'sample.avi',
                              'sample_geometry.json', 'README.md')
                          and p.name not in ('manifest.json', 'validation.json')}}
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    print(out)


if __name__ == '__main__':
    main()
