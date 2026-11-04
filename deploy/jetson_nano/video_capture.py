"""Original-coordinate capture with an optional verified lossless desktop proxy."""
import hashlib
import json
from pathlib import Path
import cv2

_checked={}


def sha(path):
    stat=path.stat();key=(str(path),stat.st_size,stat.st_mtime_ns)
    if key not in _checked:
        value=hashlib.sha256()
        with path.open('rb') as file:
            for block in iter(lambda:file.read(1024*1024),b''):value.update(block)
        _checked[key]=value.hexdigest()
    return _checked[key]


class ProxyCapture:
    def __init__(self,path,info):
        self.info=info
        self.capture=cv2.VideoCapture(str(path))
        self.last_index=-1
        if self.capture.isOpened():
            actual=(int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH)),int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            if actual!=tuple(info['pixel_size']):raise ValueError('Lossless proxy geometry mismatch')

    def isOpened(self):return self.capture.isOpened()
    def release(self):self.capture.release()
    def set(self,key,value):return self.capture.set(key,value)
    def get(self,key):
        if key==cv2.CAP_PROP_FRAME_WIDTH:return self.info['source_size'][0]
        if key==cv2.CAP_PROP_FRAME_HEIGHT:return self.info['source_size'][1]
        if key==cv2.CAP_PROP_FPS:return self.info['fps']
        if key==cv2.CAP_PROP_FRAME_COUNT:return self.info['frames']
        if key==cv2.CAP_PROP_POS_MSEC:return max(0,self.last_index)*1000./self.info['fps']
        return self.capture.get(key)
    def read(self):
        index=int(round(self.capture.get(cv2.CAP_PROP_POS_FRAMES)))
        ok,image=self.capture.read()
        if ok:
            if not 0<=index<self.info['frames'] or hashlib.sha256(image.tobytes()).hexdigest()!=self.info['frame_bgr_sha256'][index]:
                raise ValueError('Proxy frame pixels differ from the desktop at '+str(index))
            self.last_index=index
        return ok,image


def video_capture(path):
    root=Path(__file__).resolve().parents[1]
    manifest=root/'video_proxies.json'
    if manifest.is_file():
        source=Path(path).resolve()
        for info in json.loads(manifest.read_text())['proxies']:
            if source.name!=info['source_name']:continue
            proxy=root/info['proxy']
            if sha(source)!=info['source_sha256'] or sha(proxy)!=info['proxy_sha256']:
                raise ValueError('Original/proxy source hash mismatch')
            return ProxyCapture(proxy,info)
    return cv2.VideoCapture(str(path))
