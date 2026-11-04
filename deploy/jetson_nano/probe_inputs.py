"""Separate video decoding differences from TensorRT arithmetic differences."""
import hashlib
import json
from pathlib import Path
import cv2
from desktop_backend import prepare_input
from trt_runtime import Engine
from vision import decode_one2one


def main():
    folder=Path('golden_inputs')
    reference=json.loads((folder/'reference.json').read_text())
    engine=Engine('models/yolo26s.engine')
    report=[]
    try:
        for row in reference:
            image=cv2.imread(str(folder/row['file']))
            if hashlib.sha256(image.tobytes()).hexdigest()!=row['input_bgr_sha256']:
                raise ValueError('Golden pixel bytes differ')
            tensor,transform=prepare_input(image,engine.input_shape)
            detections=decode_one2one(engine.infer(tensor),transform,960,540)
            item={'frame':row['frame'],'desktop_gpu_scores':[b[4] for b in row['desktop_gpu_boxes']],
                  'nano_same_pixel_scores':[d['confidence'] for d in detections]}
            report.append(item);print(json.dumps(item),flush=True)
        Path('golden_probe.json').write_text(json.dumps(report,indent=2)+'\n')
    finally:engine.close()


if __name__=='__main__':main()
