"""Nano tracker selection and conservative optical-flow ROI proposals."""
import importlib.util
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'deploy/jetson_nano'))
import tracking


def config(kind):
    return dict(tracker_type=kind,track_high_thresh=.15,track_low_thresh=.05,
                new_track_thresh=.15,track_buffer=30,match_thresh=.8,fuse_score=True,
                gmc_method='sparseOptFlow',proximity_thresh=.5,appearance_thresh=.25,
                with_reid=False,model='auto',nano_gmc_max_corners=200,nano_gmc_downscale=4)


@pytest.mark.parametrize('kind', ['botsort','bytetrack'])
def test_tracker_choice_reacquires_observations_without_inventing_detections(kind):
    tracker = tracking.create_tracker(config(kind))
    frame = np.zeros((360,640,3),np.uint8)
    detection = dict(bbox=[100.,100.,140.,140.],center_px=[120.,120.],confidence=.9,
                     label='sports ball',track_id=None,logical_target_id='B1',identity_id=None)
    first = tracking.apply_tracker(tracker,[detection],frame)[0]
    assert tracking.apply_tracker(tracker,[],frame) == []
    again = tracking.apply_tracker(tracker,[detection],frame)[0]
    assert first['track_id'] == again['track_id']
    assert again['logical_target_id'] == 'B1'
    if kind == 'botsort':
        assert tracker.gmc.downscale == 4
        assert tracker.gmc.feature_params['maxCorners'] == 200
    else:
        from nano_botsort.byte_tracker import BYTETracker
        assert type(tracker) is BYTETracker
        assert not hasattr(tracker,'gmc')


def test_unknown_tracker_is_rejected():
    with pytest.raises(ValueError,match='tracker_type'):
        tracking.create_tracker(config('unknown'))


def flow_class():
    spec = importlib.util.spec_from_file_location('nano_flow_roi',ROOT/'deploy/jetson_nano/flow_roi.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.FlowROI


def textured_target():
    image = np.zeros((180,320,3),np.uint8)
    rng = np.random.default_rng(42)
    image[60:110,100:150] = rng.integers(20,240,(50,50,3),dtype=np.uint8)
    return image


def test_flow_proposes_image_displacement_but_expires_without_detector_anchor():
    import cv2
    flow = flow_class()()
    image = textured_target()
    flow.observe(image,0.,[100.,60.,150.,110.])
    shifted = cv2.warpAffine(image,np.array([[1.,0.,9.],[0.,1.,-4.]]),(320,180))
    proposal = flow.propose(shifted,33.)
    assert proposal['accepted']
    np.testing.assert_allclose(proposal['center_px'],[134.,81.],atol=.6)
    assert proposal['points'] >= 6
    assert not flow.propose(shifted,250.)['accepted']


def test_flow_rejects_featureless_seed_and_occluded_target():
    flow = flow_class()()
    blank = np.zeros((180,320,3),np.uint8)
    flow.observe(blank,0.,[100.,60.,150.,110.])
    assert not flow.propose(blank,33.)['accepted']
    image = textured_target()
    flow.observe(image,66.,[100.,60.,150.,110.])
    assert not flow.propose(blank,99.)['accepted']


def test_target_flow_bounds_feature_and_pyramid_work_to_local_patch(monkeypatch):
    import cv2
    areas = []
    original_features,original_flow = cv2.goodFeaturesToTrack,cv2.calcOpticalFlowPyrLK
    def features(image,*args,**kwargs):
        areas.append(image.shape[0]*image.shape[1])
        return original_features(image,*args,**kwargs)
    def track(previous,current,*args,**kwargs):
        areas.append(previous.shape[0]*previous.shape[1])
        return original_flow(previous,current,*args,**kwargs)
    monkeypatch.setattr(cv2,'goodFeaturesToTrack',features)
    monkeypatch.setattr(cv2,'calcOpticalFlowPyrLK',track)
    flow = flow_class()()
    image = textured_target()
    flow.observe(image,0.,[100.,60.,150.,110.])
    shifted = cv2.warpAffine(image,np.array([[1.,0.,9.],[0.,1.,-4.]]),(320,180))
    proposal = flow.propose(shifted,33.)
    assert proposal['accepted']
    np.testing.assert_allclose(proposal['center_px'],[134.,81.],atol=.6)
    assert areas and max(areas)<=192*192


def test_flow_roi_does_not_override_periodic_global_reacquisition():
    spec = importlib.util.spec_from_file_location('nano_rt_flow',ROOT/'deploy/jetson_nano/realtime.py')
    module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    region = module.RegionPolicy()
    assert region.choose(0.,640,360,center_override=[100.,100.])[1] == 'full_frame'
    region.observe(0.,{'center_px':[320.,180.],'bbox':[310.,170.,330.,190.]},
                   {'status':'observed','velocity_px_s':[0.,0.]})
    box, mode = region.choose(33.,640,360,center_override=[120.,130.])
    assert mode == 'target_region'
    assert (box[0]+box[2])/2 == pytest.approx(128.,abs=1.)  # Clipped to image edge.
    assert region.choose(800.,640,360,center_override=[120.,130.])[1] == 'full_frame'
