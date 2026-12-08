"""Compare actual Nano pre/post-tracker observations with native models on same PNGs."""
import argparse
import json
from pathlib import Path
import cv2
import torch
from ultralytics import YOLO


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    torch.set_num_threads(4);cv2.setNumThreads(1)
    model=YOLO('models/yolo26s.pt')
    rows=[]
    for path in sorted(args.frames.glob('*.png')):
        frame=cv2.imread(str(path));nano=json.loads(path.with_suffix('.json').read_text());h,w=frame.shape[:2]
        entry={'source_frame':str(path),'nano':nano,'native':[]}
        for width in (640,960):
            image=cv2.resize(frame,(width,int(round(h*width/w))),interpolation=cv2.INTER_AREA)
            result=model.predict(image,imgsz=width,device=0,conf=.001,classes=[32],verbose=False)[0]
            boxes=result.boxes.data.cpu().tolist()
            entry['native'].append({'width':width,'detections':boxes})
        # Explicit center region is an experiment, not a persistent target box.
        for fraction in (.5,.7):
            cw,ch=int(round(w*fraction)),int(round(h*fraction));x,y=(w-cw)//2,(h-ch)//2
            image=cv2.resize(frame[y:y+ch,x:x+cw],(640,int(round(ch*640/cw))),interpolation=cv2.INTER_AREA)
            result=model.predict(image,imgsz=640,device=0,conf=.001,classes=[32],verbose=False)[0]
            entry['native'].append({'width':640,'center_crop_fraction':fraction,'crop_source':[x,y,cw,ch],
                                    'detections':result.boxes.data.cpu().tolist()})
        rows.append(entry)
        print(path.name,'nano',nano['detector_diagnostics']['raw_max_ball_score'],
              'native',[(r['width'],r.get('center_crop_fraction'),max([b[4] for b in r['detections']] or [0])) for r in entry['native']],flush=True)
    (args.output/'reference.json').write_text(json.dumps(rows,indent=2)+'\n')


if __name__=='__main__':main()
