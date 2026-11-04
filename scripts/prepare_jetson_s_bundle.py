"""Export the desktop YOLO26s one-to-one weights for TensorRT 8.2.

Move only the top-k postprocessing out of the ONNX graph. Keep the trained
one-to-one head, preserve hashes, and include the no-ReID BoT-SORT adapter.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from toad_vision.photo_calibration import adapt_photo_estimate,interpolate_photo_fits


def digest(path):
    value=hashlib.sha256()
    with path.open('rb') as file:
        for block in iter(lambda:file.read(1024*1024),b''):
            value.update(block)
    return value.hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--skip-export',action='store_true')
    args=parser.parse_args()
    out=ROOT/'results/jetson_yolo26s_960'
    out.mkdir(parents=True,exist_ok=True)
    source=ROOT.parent/'test_footage_1/fully_tracked_shot.mp4'
    expected='79be8cc13e1b5311e570e624b97f3aceec49b4dff8d9cb41d6cc766f32e553cd'
    if digest(source)!=expected:
        raise ValueError('Sample source changed; review geometry and focal metadata')
    for path in (ROOT/'deploy/jetson_nano').glob('*.py'):
        shutil.copy2(path,out/path.name)
    shutil.copytree(ROOT/'deploy/jetson_nano/nano_botsort',out/'nano_botsort',dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    shutil.copy2(ROOT/'src/toad_vision/motion.py',out/'motion.py')
    if not args.skip_export:
        import torch
        from ultralytics import YOLO
        torch.set_num_threads(4)
        shutil.copy2(ROOT/'models/yolo26s.pt',out/'yolo26s.pt')
        model=YOLO(str(out/'yolo26s.pt'))
        head=model.model.model[-1]
        head.cv2=copy.deepcopy(head.one2one_cv2)
        head.cv3=copy.deepcopy(head.one2one_cv3)
        model.model.end2end=False
        model.export(format='onnx',imgsz=960,batch=1,opset=12,dynamic=False,
                     simplify=False,end2end=False,nms=False,device='cpu')
    import onnx
    model=onnx.load(str(out/'yolo26s.onnx'))
    onnx.checker.check_model(model)
    assert [(o.domain,o.version) for o in model.opset_import]==[('',12)]
    assert not any(n.op_type=='Mod' for n in model.graph.node)
    subprocess.run(['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-y',
        '-i',str(source),'-frames:v','150','-vf','scale=1280:720','-an',
        '-c:v','mjpeg','-q:v','2','-threads','1',str(out/'sample.avi')],check=True)
    profiles=[json.loads((ROOT/('calibrations/photo_estimates/photo_%dmm.json'%f)).read_text()) for f in (12,60)]
    _,geometry=adapt_photo_estimate(interpolate_photo_fits(*profiles,27.),width=1280,height=720)
    geometry.update(video_sha256=digest(out/'sample.avi'),source_video_sha256=expected,
                    source_video_name=source.name,sample_transform={
                        'source_size':[3840,2160],'output_size':[1280,720],
                        'frames':150,'resize':'ffmpeg scale','focal_mm_assumed':27.})
    (out/'sample_geometry.json').write_text(json.dumps(geometry,indent=2)+'\n')
    import yaml
    config=yaml.safe_load((ROOT/'configs/ball_botsort.yaml').read_text())
    (out/'botsort.json').write_text(json.dumps(config,indent=2)+'\n')
    if (out/'yolo26s.pt').exists():
        (out/'yolo26s.pt').unlink()
    wanted=['build_engine.py','trt_runtime.py','vision.py','run_video.py','tracking.py',
            'motion.py','verify_bundle.py','sample_geometry.json','botsort.json','sample.avi','yolo26s.onnx']
    files=[out/name for name in wanted]+[p for p in (out/'nano_botsort').rglob('*') if p.is_file() and '__pycache__' not in p.parts]
    manifest={'schema_version':2,'model':'YOLO26s','source_model_sha256':digest(ROOT/'models/yolo26s.pt'),
        'export':{'imgsz':960,'opset':12,'branch':'one2one_weights_raw_xywh','postprocess':'CPU global top300 class-anchor pairs',
                  'ultralytics':'8.4.102','nms':False,'dynamic':False},
        'tracker':'Ultralytics BoT-SORT 8.4.102 derived Python3.6 adapter, no ReID',
        'selection':{'logical_target_id':'B1','threshold':.5},
        'files':{str(p.relative_to(out)):digest(p) for p in sorted(files)}}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(out)


if __name__=='__main__':
    main()
