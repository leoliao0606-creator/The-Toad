"""Synthetic geometry verifies conversion, not real-camera angular accuracy."""
import json
import math

import cv2
import numpy as np
import pytest

from toad_vision.angular_motion import estimate_angular_motion
from toad_vision.geometry import Calibration, pixel_velocity_to_yaw_rate, transform_intrinsics
from toad_vision.motion import TargetMotion


def calibration(distortion=None, **changes):
    values = dict(width=3840, height=2160,
                  K=np.array([[1000.,0,1920],[0,1050.,1080],[0,0,1]]),
                  distortion=np.zeros(5) if distortion is None else distortion,
                  rms=.1, focal_mm=25., capture_mode="synthetic", usable_image_count=12,
                  per_view_errors=(.1,)*12)
    values.update(changes)
    return Calibration(**values)


def project(x, y, c):
    return cv2.projectPoints(np.array([[x,y,1.]], dtype=np.float64), np.zeros(3), np.zeros(3), c.K, c.distortion)[0].reshape(2)


@pytest.mark.parametrize("offset,vx,vy,expected", [(0,100,0,.1),(1000,100,0,.05),(0,-100,0,-.1),(300,0,100,0),(0,0,0,0)])
def test_pinhole_rates_keep_sign_and_position_dependence(offset, vx, vy, expected):
    c=calibration()
    angle,rate=pixel_velocity_to_yaw_rate(1920+offset,1080,vx,vy,c)
    assert angle == pytest.approx(math.atan(offset/1000),abs=1e-10)
    assert rate == pytest.approx(expected,abs=1e-7)


@pytest.mark.parametrize("size", [4,5,8,12,14])
def test_supported_distortion_models_recover_known_ray_rate(size):
    d=np.zeros(size);d[:4]=[.08,-.025,.002,-.003]
    if size>=5:d[4]=.004
    if size>=8:d[5:8]=[.01,-.002,.001]
    if size>=12:d[8:12]=[.001,-.0001,-.001,.0001]
    if size==14:d[12:]=[.01,-.02]
    c=calibration(d)
    dt=1e-5
    path=lambda t: project(math.tan(.35+.12*t),.2+.04*t,c)
    p=path(0);v=(path(dt)-path(-dt))/(2*dt)
    angle,rate=pixel_velocity_to_yaw_rate(*p,*v,c)
    assert angle == pytest.approx(.35,abs=1e-9)
    assert rate == pytest.approx(.12,abs=1e-6)


def test_vertical_distorted_motion_does_not_create_false_yaw_rate():
    c=calibration(np.array([.08,-.025,.002,-.003,.004]));dt=1e-5
    p=project(.35,.2,c)
    v=(project(.35,.2+.1*dt,c)-project(.35,.2-.1*dt,c))/(2*dt)
    assert abs(v[0])>.1
    assert pixel_velocity_to_yaw_rate(*p,*v,c)[1] == pytest.approx(0,abs=1e-6)


@pytest.mark.parametrize("u,v", [(0,0),(3839.999999,0),(0,2159.999999),(3839.999999,2159.999999)])
def test_image_boundaries_use_finite_one_sided_stencils(u,v):
    c=calibration();expected=1000*100/(1000**2+(u-1920)**2)
    assert pixel_velocity_to_yaw_rate(u,v,100,50,c)[1] == pytest.approx(expected,abs=1e-6)


def test_known_crop_resize_preserves_rate():
    c=calibration(np.array([.08,-.025,.002,-.003,.004]));p=project(.35,.2,c);v=np.array([120.,40.])
    resized=transform_intrinsics(c,width=960,height=540,crop=(400,200,3000,1800))
    scale=np.array([.32,.3]);new_p=(p-[400,200])*scale
    assert pixel_velocity_to_yaw_rate(*new_p,*(v*scale),resized)[1] == pytest.approx(pixel_velocity_to_yaw_rate(*p,*v,c)[1],abs=1e-6)


@pytest.mark.parametrize("values", [(float('nan'),0,1,1),(1920,1080,float('inf'),1),(-1,10,1,1),(3840,10,1,1),(True,10,1,1),("1920",10,1,1)])
def test_invalid_geometry_is_rejected(values):
    with pytest.raises(ValueError):pixel_velocity_to_yaw_rate(*values,calibration())


def test_noninvertible_distortion_is_not_published():
    with pytest.raises(ValueError):pixel_velocity_to_yaw_rate(2400,1500,100,0,calibration(np.array([-1e6,0.,0.,0.,0.])))


def selected(x=1920,y=1080):
    return {"center_px":[x,y],"bbox":[x-10,y-10,x+10,y+10],
            "track_id":7,"identity_id":None,"label":"face","confidence":.9}


def motion():
    return {"status":"observed","track_id":7,"identity_id":None,"label":"face",
            "coordinate_system":"source_image_pixels","estimate_timestamp_ms":100.,
            "filtered_center_px":[1920.,1080.],"velocity_px_s":[100.,0.]}


def test_availability_uses_posterior_position_instead_of_raw_center():
    value=estimate_angular_motion(100.,selected(2920),motion(),calibration(),"fingerprint")
    assert value['yaw_rate_rad_s']==pytest.approx(.1,abs=1e-7)
    assert value['bearing_yaw_rad_filtered']==0
    assert value['yaw_rate_deg_s']==pytest.approx(math.degrees(.1),abs=1e-5)
    assert value['reference_frame']=='camera_relative' and value['control_eligible'] is False
    assert value['calibration_id']=='fingerprint'
    json.dumps(value,allow_nan=False)


@pytest.mark.parametrize("changes,reason", [({"status":"warming_up"},"warming_up"),({"estimate_timestamp_ms":99},"stale_motion_state"),
    ({"track_id":9},"target_mismatch"),({"filtered_center_px":[-1,10]},"motion_state_outside_frame"),
    ({"filtered_center_px":None},"motion_state_unavailable"),({"velocity_px_s":[float('nan'),0]},"invalid_numeric_geometry"),
    ({"coordinate_system":"display_pixels"},"geometry_mismatch")])
def test_unsuitable_motion_clears_numeric_rates(changes,reason):
    m=motion();m.update(changes);value=estimate_angular_motion(100.,selected(),m,calibration())
    assert value['status']=='unavailable' and value['reason']==reason
    assert value['yaw_rate_rad_s'] is None and value['yaw_rate_deg_s'] is None


def test_missing_calibration_zoom_and_predictions_remain_unavailable():
    assert estimate_angular_motion(100,selected(),motion(),None)['reason']=='calibration_unavailable'
    assert estimate_angular_motion(100,selected(),motion(),calibration(),continuous_zoom=True)['reason']=='zoom_unvalidated'
    assert estimate_angular_motion(100,None,{**motion(),'status':'predicted'},calibration())['reason']=='prediction_only'
    assert estimate_angular_motion(100,None,motion(),calibration())['yaw_rate_rad_s'] is None


def test_angular_state_must_match_logical_ball_identity_too():
    observed = {**selected(), "logical_target_id":"B1"}
    state = {**motion(), "logical_target_id":"B2"}
    assert estimate_angular_motion(100, observed, state, calibration())["reason"] == "target_mismatch"


def test_posterior_snapshot_is_detached_and_raw_observation_is_preserved():
    model=TargetMotion()
    for t,x in [(0,100),(100,110),(200,120),(300,137)]:
        result=model.update(t,selected(x,100),(3840,2160))
    assert result['center_px']==[137.,100.]
    assert result['filtered_center_px']!=result['center_px']
    original=list(result['filtered_center_px'])
    result['filtered_center_px'][0]=-1e9
    repeated=model.update(300,selected(137,100),(3840,2160))
    assert repeated['filtered_center_px']==original
    assert repeated['estimate_timestamp_ms']==300
