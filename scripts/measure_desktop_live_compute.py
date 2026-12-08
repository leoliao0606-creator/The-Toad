"""Measure desktop compute using cached physical GH5 frames, excluding capture.

Native project YOLO26s + BoT-SORT, source-coordinate selection/motion/geometry,
and actual two-panel viewer JPEG encoding. This is not a live camera test.
"""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import time
import cv2
import numpy as np
import torch
from toad_vision.backends import create_backend
from toad_vision.benchmark import _source_detection
from toad_vision.selection import SingleBallSelector
from toad_vision.motion import TargetMotion
from toad_vision.angular_motion import estimate_angular_motion
from toad_vision.photo_calibration import adapt_photo_estimate
from toad_vision.viewer_engine import render_pair


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames',type=Path,default=Path('results/nano-ball-fix/results/screen-final-frames'))
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--count',type=int,default=200)
    parser.add_argument('--widths',type=int,nargs='+',default=[640,960])
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    if args.count < 1 or any(w < 32 or w%32 for w in args.widths):
        parser.error('Count must be positive; widths must be positive multiples of 32')
    if (args.output/'report.json').exists():raise ValueError('Preserve previous measurement')
    cv2.setNumThreads(1);torch.set_num_threads(4)
    paths=sorted(args.frames.glob('*.png'));images=[cv2.imread(str(p)) for p in paths]
    if not images or any(im is None for im in images):raise ValueError('Original frames required')
    height,width=images[0].shape[:2]
    calibration,info=adapt_photo_estimate(json.loads(Path('calibrations/photo_estimates/photo_12mm.json').read_text()),width=width,height=height)
    runs=[]
    for input_width in args.widths:
        config=json.loads(Path('configs/yolo26s_ball_botsort.json').read_text())
        config.update(model=str(Path('models/yolo26s.pt').resolve()),tracker=str(Path('configs/ball_botsort.yaml').resolve()),device='0',width=input_width,imgsz=input_width)
        started=time.monotonic();backend=create_backend(config);load_ms=(time.monotonic()-started)*1000.
        selector=SingleBallSelector(.5);motion=TargetMotion();measurements=[]
        try:
            for i in range(args.count+20):
                frame=images[i%len(images)];timestamp=i*1000./60.
                started=time.monotonic()
                model_frame=cv2.resize(frame,(input_width,round(height*input_width/width)),interpolation=cv2.INTER_AREA)
                resized=time.monotonic();result=backend.process(model_frame,timestamp);predicted=time.monotonic()
                choice=selector.select(result.detections)
                sx,sy=model_frame.shape[1]/width,model_frame.shape[0]/height
                detections=[_source_detection(d,sx,sy) for d in result.detections]
                selected=_source_detection(choice.detection,sx,sy) if choice.detection else None
                estimate=motion.update(timestamp,selected,(width,height));angular=estimate_angular_motion(timestamp,selected,estimate,calibration)
                geometry_done=time.monotonic()
                jpeg=render_pair(frame,{'detections':detections,'selected':selected,'motion':estimate,'angular_motion':angular},960)
                ended=time.monotonic()
                row={'resize_ms':(resized-started)*1000.,'model_and_botsort_ms':(predicted-resized)*1000.,
                     'selection_motion_geometry_ms':(geometry_done-predicted)*1000.,'viewer_render_jpeg_ms':(ended-geometry_done)*1000.,
                     'total_ms':(ended-started)*1000.}
                if i>=20:measurements.append(row)
                elif i==0:first=row
            metrics={k:{'p50':float(np.percentile([r[k] for r in measurements],50)),
                        'p95':float(np.percentile([r[k] for r in measurements],95)),
                        'mean':float(np.mean([r[k] for r in measurements]))} for k in measurements[0]}
            run={'input_width':input_width,'measured_frames':len(measurements),'warmup_frames':20,'model_load_ms':load_ms,'first_frame':first,
                 'source_resize':[input_width,round(height*input_width/width)],
                 'actual_tensor_shape':list(backend.model.predictor.preprocess([model_frame]).shape),
                 'stages':metrics,'compute_throughput_fps':1000./metrics['total_ms']['mean'],'config':config,'backend_metadata':backend.metadata}
            runs.append(run);print(json.dumps(run,indent=2),flush=True)
        finally:backend.close()
    report={'device':torch.cuda.get_device_name(0),'runtime':{'python':platform.python_version(),'torch':torch.__version__,'opencv':cv2.__version__},
            'source_frames_sha256':{str(p):sha(p) for p in paths},'model_sha256':sha(Path('models/yolo26s.pt')),
            'tracker_sha256':sha(Path('configs/ball_botsort.yaml')),'runs':runs,
            'scope':'Preloaded 1080p original physical GH5 frames, cycled; native desktop backend, geometry and two-panel JPEG. CUDA synchronized by backend. Excludes acquisition, source decode, HTTP/browser and sensor/display latency.',
            'limitations':['Steady compute throughput, not sensor-to-output latency.','Repeated cached frames do not establish tracking accuracy or arbitrary-scene performance.','No optional screen smoothing applied; default desktop configuration.','Full desktop BoT-SORT optical-flow settings, not the reduced Nano configuration.']}
    (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':main()
