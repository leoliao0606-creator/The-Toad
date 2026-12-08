"""Native desktop references for the Nano's lower-resolution model experiments."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import cv2
import torch
from toad_vision.backends import create_backend
from toad_vision.selection import SingleBallSelector

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--video', type=Path, default=ROOT/'results/jetson_desktop/videos/P1014364.desktop_ffv1.avi')
    parser.add_argument('--output', type=Path, default=ROOT/'results/nano_candidate_native_references')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    torch.set_num_threads(4)
    args.output.mkdir(parents=True, exist_ok=True)
    for name in ('yolo26n','yolo26s'):
        out = args.output/(name+'.jsonl')
        if out.exists():
            raise ValueError('Preserve previous references')
        config = json.loads((ROOT/'configs/yolo26s_ball_botsort.json').read_text())
        config.update(model=str(ROOT/'models'/(name+'.pt')),tracker=str(ROOT/'configs/ball_botsort.yaml'),
                      device='0',imgsz=640,width=640)
        backend = create_backend(config)
        selector = SingleBallSelector(.5)
        capture = cv2.VideoCapture(str(args.video))
        fps = capture.get(cv2.CAP_PROP_FPS)
        count, selected = 0, 0
        try:
            with out.open('x') as records:
                while True:
                    ok, image = capture.read()
                    if not ok:
                        break
                    height,width = image.shape[:2]
                    resized = cv2.resize(image,(640,int(round(height*640/width))),interpolation=cv2.INTER_AREA)
                    result = backend.process(resized,count*1000./fps)
                    choice = selector.select(result.detections)
                    box = asdict(choice.detection) if choice.detection else None
                    if box:
                        box['bbox'] = [v*s for v,s in zip(box['bbox'],(width/640,height/resized.shape[0])*2)]
                        selected += 1
                    records.write(json.dumps({'frame_id':count,'selected':box,'source_size':[width,height]})+'\n')
                    count += 1
            print(name,count,selected,flush=True)
        finally:
            capture.release()
            backend.close()


if __name__ == '__main__':
    main()
