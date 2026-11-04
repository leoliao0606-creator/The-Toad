"""Sparse target flow proposes a detector crop; it never creates detections."""
import cv2
import numpy as np


class FlowROI:
    def __init__(self, max_age_ms=200.):
        self.max_age_ms = max_age_ms
        self.gray = self.points = self.box = None
        self.anchor_ms = self.previous_ms = None

    def observe(self, image, timestamp_ms, box):
        """Seed only from a selected, current detector observation."""
        if box is None:
            return
        self.gray = cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
        self.box = np.asarray(box,dtype=np.float32)
        self.anchor_ms = self.previous_ms = timestamp_ms
        x1,y1,x2,y2 = self.box
        width,height = x2-x1,y2-y1
        # Masking full-frame goodFeaturesToTrack does not avoid computing its
        # image gradients. Crop first, then restore feature coordinates.
        sx,sy = max(0,int(np.floor(x1))-4),max(0,int(np.floor(y1))-4)
        ex,ey = min(image.shape[1],int(np.ceil(x2))+4),min(image.shape[0],int(np.ceil(y2))+4)
        patch = self.gray[sy:ey,sx:ex]
        mask = np.zeros(patch.shape,np.uint8)
        left,top = max(0,int(np.ceil(x1+.1*width))),max(0,int(np.ceil(y1+.1*height)))
        right,bottom = min(image.shape[1],int(x2-.1*width)),min(image.shape[0],int(y2-.1*height))
        if right-left < 6 or bottom-top < 6:
            self.points = None
            return
        mask[top-sy:bottom-sy,left-sx:right-sx] = 255
        self.points = cv2.goodFeaturesToTrack(patch,maxCorners=40,qualityLevel=.01,
                                             minDistance=2,mask=mask,blockSize=3)
        if self.points is not None:
            self.points += np.array([sx,sy],dtype=np.float32)

    def propose(self, image, timestamp_ms):
        result = dict(accepted=False,reason='no_textured_detector_anchor',points=0,
                      center_px=None,median_forward_backward_error_px=None)
        if self.points is None or len(self.points)<6:
            return result
        if (timestamp_ms-self.anchor_ms > self.max_age_ms
                or timestamp_ms <= self.previous_ms or image.shape[:2] != self.gray.shape):
            self.points = None
            result['reason'] = 'expired_or_incompatible_frame'
            return result
        gray = cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
        margin = max(32.,min(64.,2*max(self.box[2]-self.box[0],self.box[3]-self.box[1])))
        x0,y0 = max(0,int(np.floor(self.box[0]-margin))),max(0,int(np.floor(self.box[1]-margin)))
        x1,y1 = min(image.shape[1],int(np.ceil(self.box[2]+margin))),min(image.shape[0],int(np.ceil(self.box[3]+margin)))
        origin = np.array([x0,y0],dtype=np.float32)
        previous_patch,current_patch = self.gray[y0:y1,x0:x1],gray[y0:y1,x0:x1]
        local_points = self.points-origin
        options = dict(winSize=(21,21),maxLevel=3,
                       criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,20,.03))
        forward,status,error = cv2.calcOpticalFlowPyrLK(previous_patch,current_patch,local_points,None,**options)
        if forward is None or status is None:
            self.points = None
            result['reason'] = 'forward_flow_failed'
            return result
        backward,back_status,_ = cv2.calcOpticalFlowPyrLK(current_patch,previous_patch,forward,None,**options)
        if backward is None or back_status is None:
            self.points = None
            result['reason'] = 'backward_flow_failed'
            return result
        forward = forward+origin
        backward = backward+origin
        old,new = self.points.reshape(-1,2),forward.reshape(-1,2)
        fb = np.linalg.norm(old-backward.reshape(-1,2),axis=1)
        valid = (status.reshape(-1)>0)&(back_status.reshape(-1)>0)&np.isfinite(new).all(axis=1)
        valid &= np.isfinite(fb)&(fb<=1.5)&(error.reshape(-1)<=30.)
        valid &= (new[:,0]>=0)&(new[:,0]<image.shape[1])&(new[:,1]>=0)&(new[:,1]<image.shape[0])
        if np.count_nonzero(valid)>=6:
            delta = new-old
            median = np.median(delta[valid],axis=0)
            tolerance = max(1.5,.1*min(self.box[2]-self.box[0],self.box[3]-self.box[1]))
            valid &= np.linalg.norm(delta-median,axis=1)<=tolerance
        if np.count_nonzero(valid)<max(6,int(np.ceil(.6*len(old)))):
            self.points = None
            result['reason'] = 'insufficient_consistent_flow'
            return result
        shift = np.median((new-old)[valid],axis=0)
        box = self.box + np.tile(shift,2)
        center = (box[:2]+box[2:])/2.
        if (not np.isfinite(center).all() or not 0<=center[0]<image.shape[1]
                or not 0<=center[1]<image.shape[0]):
            self.points = None
            result['reason'] = 'proposal_outside_image'
            return result
        self.gray,self.points,self.box,self.previous_ms = gray,forward[valid].reshape(-1,1,2),box,timestamp_ms
        result.update(accepted=True,reason='consistent_target_flow',points=int(np.count_nonzero(valid)),
                      center_px=[float(v) for v in center],median_forward_backward_error_px=float(np.median(fb[valid])))
        return result
