"""Compare exported detection and legacy BoT-SORT against desktop on real frames."""
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import cv2
import numpy as np
import onnxruntime as ort
import torch
from ultralytics import YOLO
from ultralytics.trackers.bot_sort import BOTSORT as DesktopBOTSORT

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'deploy/jetson_nano'))
from vision import preprocess,decode_one2one
from tracking import BOTSORT,Boxes,apply_tracker


def main():
    bundle=ROOT/'results/jetson_yolo26s_960'
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    model=YOLO(str(ROOT/'models/yolo26s.pt')).model.fuse().eval()
    options=ort.SessionOptions(); options.intra_op_num_threads=4
    session=ort.InferenceSession(str(bundle/'yolo26s.onnx'),options,providers=['CPUExecutionProvider'])
    config=json.loads((bundle/'botsort.json').read_text())
    legacy=BOTSORT(SimpleNamespace(**config)); desktop=DesktopBOTSORT(SimpleNamespace(**config))
    capture=cv2.VideoCapture(str(bundle/'sample.avi'))
    parity=[]; selected_frames=0; identified_frames=0
    for index in range(150):
        ok,frame=capture.read()
        if not ok:raise RuntimeError('Sample ended early')
        tensor,transform=preprocess(frame,960)
        raw=session.run(None,{'images':tensor})[0]
        detections=decode_one2one(raw,transform,1280,720)
        with torch.no_grad():
            expected=model(torch.from_numpy(tensor))[0].numpy()[0]
        expected=expected[(expected[:,5]==32)&(expected[:,4]>=.1)]
        # Compare in input coordinates, independently of tracker association.
        got=[]
        scale,left,top=transform
        for d in detections:
            box=d['bbox']
            got.append([box[0]*scale+left,box[1]*scale+top,
                        box[2]*scale+left,box[3]*scale+top,d['confidence'],32])
        got=np.asarray(got).reshape(-1,6)
        # Sort by confidence; ties are immaterial to this sample.
        expected=expected[np.argsort(-expected[:,4])]
        got=got[np.argsort(-got[:,4])]
        np.testing.assert_allclose(got,expected,rtol=1e-3,atol=.03)
        parity.append({'frame':index,'boxes':len(got),'max_abs_difference':float(np.max(np.abs(got-expected))) if len(got) else 0})
        boxes=Boxes([d['bbox']+[d['confidence'],32] for d in detections])
        a=legacy.update(boxes,frame)
        b=desktop.update(boxes,frame)
        np.testing.assert_allclose(a,b,rtol=1e-5,atol=1e-4,err_msg='Tracker frame %d'%index)
        selected_frames+=any(d['confidence']>=.5 for d in detections)
        identified_frames+=any(t[5]>=.5 for t in a)
    capture.release()
    report={'frames':150,'raw_selected_frames':selected_frames,'confirmed_high_confidence_track_frames':identified_frames,
            'onnx_sha256':hashlib.sha256((bundle/'yolo26s.onnx').read_bytes()).hexdigest(),
            'desktop_end2end_detection_frames_checked':len(parity),
            'desktop_end2end_detection_parity':parity,
            'legacy_vs_desktop_botsort_frames_checked':150,
            'runtime':'development computer, ONNX Runtime CPU; not Nano speed',
            'note':'Selection coverage is not labeled accuracy; fully occluded balls should have no measured output.'}
    (bundle/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
