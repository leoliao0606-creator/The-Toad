"""BoT-SORT / ByteTrack adapters; single-ball selection is a separate boundary."""
from types import SimpleNamespace
import numpy as np
from nano_botsort.bot_sort import BOTSORT
from nano_botsort.byte_tracker import BYTETracker


def create_tracker(config):
    kind = config.get('tracker_type')
    if kind not in ('botsort','bytetrack'):
        raise ValueError('tracker_type must be botsort or bytetrack')
    if kind == 'bytetrack':
        return BYTETracker(SimpleNamespace(**config))
    corners = config.get('nano_gmc_max_corners',1000)
    downscale = config.get('nano_gmc_downscale',2)
    if (not isinstance(corners,int) or not 10 <= corners <= 1000
            or not isinstance(downscale,int) or not 1 <= downscale <= 8):
        raise ValueError('Invalid Nano GMC resource settings')
    tracker = BOTSORT(SimpleNamespace(**config))
    if tracker.gmc.method == 'sparseOptFlow':
        tracker.gmc.feature_params['maxCorners'] = corners
        tracker.gmc.downscale = downscale
    return tracker


class Boxes:
    """Minimal NumPy results interface used by upstream BoT-SORT."""
    def __init__(self, data):
        self.data = np.asarray(data,dtype=np.float32).reshape(-1,6)

    def __len__(self):
        return len(self.data)

    def __getitem__(self, mask):
        return Boxes(self.data[mask])

    @property
    def xyxy(self):
        return self.data[:,:4]

    @property
    def xywh(self):
        result = self.xyxy.copy()
        result[:,2:4] -= result[:,:2]
        result[:,:2] += result[:,2:4]/2
        return result

    @property
    def conf(self):
        return self.data[:,4]

    @property
    def cls(self):
        return self.data[:,5]


def apply_tracker(tracker, detections, frame):
    boxes = Boxes([d['bbox']+[d['confidence'],32] for d in detections])
    tracks = tracker.update(boxes,frame)
    if not len(tracks):
        # Match Ultralytics' callback: retain detections with no confirmed IDs.
        return detections
    result = []
    for track in tracks:
        detection = dict(detections[int(track[-1])])
        box = [float(x) for x in track[:4]]
        height,width = frame.shape[:2]
        box = [float(np.clip(v,0,limit)) for v,limit in zip(box,(width,height,width,height))]
        if box[0] >= box[2] or box[1] >= box[3]:
            continue
        detection.update(bbox=box,center_px=[(box[0]+box[2])/2,(box[1]+box[3])/2],
                         confidence=float(track[5]),track_id=int(track[4]))
        result.append(detection)
    return result
