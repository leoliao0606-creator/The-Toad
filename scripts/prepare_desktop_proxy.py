"""Losslessly preserve the desktop's actual model/display pixels for old decoders."""
import hashlib
import json
from pathlib import Path
import cv2

ROOT=Path(__file__).resolve().parents[1]


def digest(path):
    value=hashlib.sha256()
    with path.open('rb') as file:
        for block in iter(lambda:file.read(1024*1024),b''):value.update(block)
    return value.hexdigest()


def main():
    cv2.setNumThreads(1)
    root=ROOT/'results/jetson_desktop'
    source=ROOT.parent/'test_footage_1/P1014364.MP4'
    destination=root/'videos/P1014364.desktop_ffv1.avi'
    capture=cv2.VideoCapture(str(source));fps=capture.get(cv2.CAP_PROP_FPS)
    writer=cv2.VideoWriter(str(destination),cv2.VideoWriter_fourcc(*'FFV1'),fps,(960,540))
    if not writer.isOpened():raise RuntimeError('FFV1 encoder unavailable')
    hashes=[]
    while True:
        ok,frame=capture.read()
        if not ok:break
        image=cv2.resize(frame,(960,540),interpolation=cv2.INTER_AREA)
        hashes.append(hashlib.sha256(image.tobytes()).hexdigest());writer.write(image)
    writer.release();capture.release()
    verify=cv2.VideoCapture(str(destination))
    for index,expected in enumerate(hashes):
        ok,image=verify.read()
        if not ok or hashlib.sha256(image.tobytes()).hexdigest()!=expected:
            raise RuntimeError('Proxy is not pixel-lossless at frame '+str(index))
    verify.release()
    info={'source_name':source.name,'source_sha256':digest(source),
          'proxy':'videos/'+destination.name,'proxy_sha256':digest(destination),
          'source_size':[3840,2160],'pixel_size':[960,540],'fps':fps,'frames':len(hashes),
          'method':'Desktop OpenCV INTER_AREA resize; lossless RGB FFV1; no inference performed',
          'frame_bgr_sha256':hashes}
    (root/'video_proxies.json').write_text(json.dumps({'proxies':[info]},indent=2)+'\n')
    print('Verified all {} lossless proxy frames; {:.1f} MiB'.format(len(hashes),destination.stat().st_size/1024/1024))


if __name__=='__main__':main()
