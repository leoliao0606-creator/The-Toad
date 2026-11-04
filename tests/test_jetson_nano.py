"""Verify the legacy deployment's CPU boundaries without claiming GPU readiness."""
import ast
import importlib.util
from pathlib import Path
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('nano_vision', ROOT / 'deploy/jetson_nano/vision.py')
vision = importlib.util.module_from_spec(spec)
spec.loader.exec_module(vision)


def test_python36_syntax():
    for path in list((ROOT / 'deploy/jetson_nano').rglob('*.py')) + [ROOT / 'src/toad_vision/motion.py']:
        ast.parse(path.read_text(), feature_version=(3, 6))


def test_single_ball_class_threshold_and_inverse_letterbox():
    frame = np.zeros((360,640,3), dtype=np.uint8)
    tensor, transform = vision.preprocess(frame)
    assert tensor.shape == (1,3,320,320)
    assert tensor.flags.c_contiguous
    output = np.zeros((1,84,2100), dtype=np.float32)
    output[0,:4,0] = [160,160,40,20]
    output[0,36,0] = .5
    selected = vision.select_ball(output, transform, 640,360)
    assert selected['bbox'] == [280,160,360,200]
    assert selected['logical_target_id'] == 'B1'
    output[0,4,0] = .8  # Another winning class cannot become a ball.
    assert vision.select_ball(output, transform,640,360) is None
    output[0,4,0] = 0
    output[0,36,0] = .49
    assert vision.select_ball(output, transform,640,360) is None


def test_geometry_matches_pinhole_and_desktop_distorted_mapping():
    from toad_vision.geometry import Calibration, pixel_velocity_to_yaw_rate
    K = np.array([[500.,0,320],[0,505,180],[0,0,1]])
    geometry = {'video_image_size': [640,360], 'effective_K': K.tolist(), 'distortion': [0]*5}
    expected = 500*80/(500**2+(420-320)**2)
    assert vision.yaw_rate([420,180],[80,25],geometry) == pytest.approx(expected, rel=1e-6)
    geometry['distortion'] = [-.04,.001,.0001,-.0002,0]
    calibration = Calibration(width=640,height=360,K=K,distortion=geometry['distortion'],
                              rms=.1, focal_mm=12,capture_mode='test', usable_image_count=10,
                              per_view_errors=(.1,)*10)
    for point in ([50,80],[320,180],[590,280]):
        expected = pixel_velocity_to_yaw_rate(*point,80,25,calibration)[1]
        assert vision.yaw_rate(point,[80,25],geometry) == pytest.approx(expected,rel=1e-5)
    with pytest.raises(ValueError):
        vision.yaw_rate([-1,180],[80,25],geometry)


def test_one2one_keeps_global_topk_and_nonwinning_ball_class():
    output = np.zeros((1,84,400),dtype=np.float32)
    output[0,:4,:] = np.array([160,160,40,20])[:,None]
    output[0,4,0] = .9
    output[0,36,0] = .7
    detections = vision.decode_one2one(output,(.5,0,70),640,360)
    assert len(detections) == 1
    assert detections[0]['confidence'] == pytest.approx(.7)
    # More than 300 higher-scoring pairs globally remove this ball candidate.
    output[0,4,1:302] = .8
    assert vision.decode_one2one(output,(.5,0,70),640,360) == []


def test_partial_topk_preserves_full_stable_sort_at_tied_boundary():
    rng = np.random.default_rng(20261104)
    for values in (np.zeros(24000,np.float32), rng.random(24000).astype(np.float32),
                   rng.integers(0,6,24000).astype(np.float32)):
        for count in (1,300,len(values)):
            expected = np.argsort(-values,kind='mergesort')[:count]
            np.testing.assert_array_equal(vision.stable_top_indices(values,count),expected)


def test_partial_decoder_matches_global_full_sort_for_raw_heads():
    rng = np.random.default_rng(20261104)
    for anchors in (120,5040):
        for tied in (False,True):
            output = rng.random((1,84,anchors)).astype(np.float32)
            if tied:
                output = np.round(output*4)/4
            output[0,:4,:] = np.array([100.,80.,2.,2.])[:,None]
            scores = output[0,4:,:].T
            count = min(300,anchors)
            first = np.argsort(-scores.max(axis=1),kind='mergesort')[:count]
            subset = scores[first].reshape(-1)
            ranked = np.argsort(-subset,kind='mergesort')[:count]
            expected = [{'bbox':[99.,79.,101.,81.],'center_px':[100.,80.],
                'confidence':float(subset[index]),'label':'sports ball',
                'logical_target_id':'B1','track_id':None,'identity_id':None}
                for index in ranked if index%80 == 32 and subset[index] >= .1]
            assert vision.decode_one2one(output,(1.,0.,0.),640,360) == expected


def test_cost_limited_assignment_matches_upstream_objective():
    import sys
    sys.path.insert(0,str(ROOT/'deploy/jetson_nano'))
    from nano_botsort.compat import linear_assignment
    import itertools
    rng = np.random.default_rng(17)
    for n,m in ((1,3),(3,1),(3,3),(2,3)):
        for _ in range(10):
            cost = rng.uniform(0,1,(n,m))
            matches,_,_ = linear_assignment(cost,.6)
            value = sum(cost[a,b]-.6 for a,b in matches)
            best = 0.
            for k in range(1,min(n,m)+1):
                for r in itertools.combinations(range(n),k):
                    for c in itertools.permutations(range(m),k):
                        best = min(best,sum(cost[a,b]-.6 for a,b in zip(r,c)))
            assert value == pytest.approx(best)


def test_botsort_reacquisition_uses_observations_only():
    import sys
    from types import SimpleNamespace
    sys.path.insert(0,str(ROOT/'deploy/jetson_nano'))
    from tracking import BOTSORT,apply_tracker
    args=SimpleNamespace(track_high_thresh=.15,track_low_thresh=.05,new_track_thresh=.15,
                         track_buffer=30,match_thresh=.8,fuse_score=True,gmc_method='none',
                         proximity_thresh=.5,appearance_thresh=.25,with_reid=False,model='auto')
    tracker=BOTSORT(args)
    frame=np.zeros((360,640,3),np.uint8)
    def observed(x):
        return {'bbox':[x,100,x+40,140],'center_px':[x+20,120],
                'confidence':.9,'label':'sports ball','track_id':None,
                'logical_target_id':'B1','identity_id':None}
    first=apply_tracker(tracker,[observed(100)],frame)[0]
    assert first['track_id'] == 1
    assert apply_tracker(tracker,[],frame) == []
    assert apply_tracker(tracker,[observed(102)],frame)[0]['track_id'] == first['track_id']
