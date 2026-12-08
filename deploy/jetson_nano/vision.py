"""CPU preprocessing and geometry compatible with Python 3.6 / OpenCV 3.2."""
import math
import cv2
import numpy as np

COCO_CLASSES = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck',
    'boat', 'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
    'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove',
    'skateboard', 'surfboard', 'tennis racket', 'bottle', 'wine glass', 'cup',
    'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple', 'sandwich', 'orange',
    'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear',
    'hair drier', 'toothbrush',
)


def preprocess(frame, imgsz=320):
    height, width = frame.shape[:2]
    scale = min(float(imgsz) / width, float(imgsz) / height)
    size = (int(round(width * scale)), int(round(height * scale)))
    left, top = (imgsz - size[0]) // 2, (imgsz - size[1]) // 2
    canvas = np.full((imgsz, imgsz, 3), 114, dtype=np.uint8)
    canvas[top:top + size[1], left:left + size[0]] = cv2.resize(frame, size)
    tensor = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return np.ascontiguousarray(tensor), (scale, left, top)


def select_ball(output, transform, width, height, threshold=0.5):
    output = np.asarray(output)
    if output.ndim != 3 or output.shape[:2] != (1,84) or not np.isfinite(output).all():
        raise ValueError('Expected finite raw COCO output with shape 1x84xN')
    predictions = output[0].T
    classes = predictions[:, 4:].argmax(axis=1)
    scores = predictions[:, 4 + 32]
    candidates = np.flatnonzero((classes == 32) & (scores >= threshold))
    if not len(candidates):
        return None
    # Per-class NMS always retains the top-scoring box; only that box is used.
    index = candidates[np.argmax(scores[candidates])]
    x, y, bw, bh = predictions[index, :4]
    scale, left, top = transform
    box = [(x - bw/2 - left)/scale, (y - bh/2 - top)/scale,
           (x + bw/2 - left)/scale, (y + bh/2 - top)/scale]
    box = [float(np.clip(v, 0, limit)) for v, limit in zip(box, (width, height, width, height))]
    if box[0] >= box[2] or box[1] >= box[3]:
        return None
    return {'bbox': box, 'center_px': [(box[0]+box[2])/2, (box[1]+box[3])/2],
            'confidence': float(scores[index]), 'label': 'sports ball',
            'logical_target_id': 'B1', 'track_id': None, 'identity_id': None}


def stable_top_indices(values, count):
    """Exact stable descending top-k without sorting discarded values.

    Partition alone has unspecified tie order. Keep the earliest original
    indices at the cutoff, then sort only the retained entries stably.
    """
    count = min(count,len(values))
    if count == len(values):
        return np.argsort(-values,kind='mergesort')
    cutoff = np.partition(values,len(values)-count)[len(values)-count]
    higher = np.flatnonzero(values > cutoff)
    equal = np.flatnonzero(values == cutoff)[:count-len(higher)]
    retained = np.concatenate((higher,equal))
    return retained[np.argsort(-values[retained],kind='mergesort')]


def decode_one2one(output, transform, width, height, confidence=0.1, class_id=32):
    """CPU equivalent of the YOLO26 one-to-one head's top-300 postprocess.

    The exported graph retains trained one-to-one weights but emits xywh and
    class scores. Keep the global top-300 class/anchor pairs before class
    filtering. With class_id=None return the best class per retained anchor.
    """
    output = np.asarray(output)
    if output.ndim != 3 or output.shape[:2] != (1,84) or not np.isfinite(output).all():
        raise ValueError('Expected finite raw COCO output')
    raw = output[0].T
    scores = raw[:,4:]
    eligible = scores if class_id is None else scores[:, class_id]
    if not np.any(eligible >= confidence):
        return []
    k = min(300,len(raw))
    anchor_indices = stable_top_indices(scores.max(axis=1),k)
    subset = scores[anchor_indices].reshape(-1)
    ranked = stable_top_indices(subset,k)
    anchors = anchor_indices[ranked // 80]
    classes = ranked % 80
    keep = subset[ranked] >= confidence
    if class_id is not None:
        keep &= classes == class_id
    scale,left,top = transform
    detections = []
    seen = set()
    for anchor, score, category in zip(anchors[keep], subset[ranked][keep], classes[keep]):
        if class_id is None and anchor in seen:
            continue
        seen.add(anchor)
        x,y,bw,bh = raw[anchor,:4]
        box = [(x-bw/2-left)/scale,(y-bh/2-top)/scale,
               (x+bw/2-left)/scale,(y+bh/2-top)/scale]
        box = [float(np.clip(v,0,limit)) for v,limit in zip(box,(width,height,width,height))]
        if box[0] >= box[2] or box[1] >= box[3]:
            continue
        detection = {'bbox':box,'center_px':[(box[0]+box[2])/2,(box[1]+box[3])/2],
                     'confidence':float(score), 'label':COCO_CLASSES[category],
                     'logical_target_id':'B1' if category == 32 else None,
                     'track_id':None, 'identity_id':None}
        if class_id != 32:  # keep the existing ball-only diagnostics schema
            detection['class_id'] = int(category)
        detections.append(detection)
    return detections


def yaw_rate(center, velocity, geometry):
    width, height = geometry['video_image_size']
    u, v = center
    if not (0 <= u < width and 0 <= v < height):
        raise ValueError('Filtered position is outside the calibrated image')
    K = np.asarray(geometry['effective_K'], dtype=np.float64)
    distortion = np.asarray(geometry['distortion'], dtype=np.float64)
    estimates = []
    for epsilon in (0.5, 0.25):
        points, spans = [], []
        for axis, limit in enumerate((width, height)):
            low, high = list(center), list(center)
            low[axis] = max(0.0, center[axis]-epsilon)
            high[axis] = min(limit-1e-6, center[axis]+epsilon)
            spans.append(high[axis]-low[axis])
            points.extend((low, high))
        pixels = np.asarray(points, dtype=np.float64).reshape(-1, 1, 2)
        # Old OpenCV has only the default iterative inverse. Reject bad inverses.
        rays = cv2.undistortPoints(pixels, K, distortion).reshape(-1, 2)
        projected = cv2.projectPoints(np.column_stack((rays, np.ones(4))),
                                      np.zeros(3), np.zeros(3), K, distortion)[0].reshape(-1, 2)
        if not np.isfinite(rays).all() or np.max(np.linalg.norm(projected-pixels.reshape(-1, 2), axis=1)) > 1e-5:
            raise ValueError('Distortion inversion failed the round-trip check')
        angles = np.arctan(rays[:, 0])
        jacobian = np.array([(angles[1]-angles[0])/spans[0], (angles[3]-angles[2])/spans[1]])
        estimates.append(jacobian)
    if not np.allclose(estimates[0], estimates[1], rtol=1e-3, atol=1e-8):
        raise ValueError('Angular derivative is unstable')
    rate = float(np.dot(estimates[1], velocity))
    if not math.isfinite(rate):
        raise ValueError('Angular rate is nonfinite')
    return rate
