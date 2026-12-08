"""TensorRT boundary for the otherwise shared desktop comparison engine."""
import json
import hashlib
from pathlib import Path
import time
from types import SimpleNamespace
import cv2
import numpy as np
from trt_runtime import Engine
from tracking import BOTSORT,apply_tracker
from vision import decode_one2one


def prepare_input(frame, input_shape):
    """Pad the desktop's already INTER_AREA-resized model image exactly once."""
    height,width=frame.shape[:2]
    target_height,target_width=input_shape
    if width != target_width or not 0 <= target_height-height < 32:
        raise ValueError('Source aspect does not match this desktop rectangular engine')
    delta=target_height-height
    top=int(round(delta/2-.1)); bottom=int(round(delta/2+.1))
    padded=cv2.copyMakeBorder(frame,top,bottom,0,0,cv2.BORDER_CONSTANT,value=(114,114,114))
    tensor=np.ascontiguousarray(padded[:,:,::-1].transpose(2,0,1)[None],dtype=np.float32)/255.
    return tensor,(1.,0,top)


class DesktopTensorRTBackend:
    def __init__(self,config):
        from nano_desktop.types import Detection,BackendResult
        self.Detection,self.BackendResult=Detection,BackendResult
        self.config=dict(config)
        if str(config.get('device','auto')) not in ('auto','cuda','0','cuda:0'):
            raise ValueError('This Nano deployment contains a TensorRT CUDA engine only')
        self.engine=Engine(config['model'])
        self.tracker=BOTSORT(SimpleNamespace(**json.loads(open(config['tracker']).read())))
        self.metadata={'device':'0','backend':'TensorRT YOLO26s + BoT-SORT',
                       'input_shape':list(self.engine.input_shape),'identity_verified':False}
        sidecar=Path(str(config['model'])+'.json')
        if sidecar.is_file():self.metadata['engine_build']=json.loads(sidecar.read_text())
        value=hashlib.sha256()
        with open(config['model'],'rb') as file:
            for block in iter(lambda:file.read(1024*1024),b''):value.update(block)
        self.metadata['engine_sha256']=value.hexdigest()

    def process(self,frame_bgr,timestamp_ms):
        tensor,transform=prepare_input(frame_bgr,self.engine.input_shape)
        height,width=frame_bgr.shape[:2]
        detections=decode_one2one(self.engine.infer(tensor),transform,width,height,
                                 confidence=self.config.get('confidence',.1))
        detections=apply_tracker(self.tracker,detections,frame_bgr)
        return self.BackendResult([self.Detection(tuple(d['bbox']),d['confidence'],d['label'],
                                   d['track_id'],identity_id=d.get('identity_id')) for d in detections])

    def close(self):
        self.engine.close()


def create_backend(config):
    if config.get('backend')!='yolo' or config.get('classes')!=[32]:
        raise ValueError('This bundle supports the desktop YOLO26s sports-ball configuration')
    return DesktopTensorRTBackend(config)
