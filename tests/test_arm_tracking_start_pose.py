"""Startup pose checks for the three-axis arm."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
ARM_TRACKING = ROOT / 'deploy/jetson_nano/arm_tracking.py'
spec = importlib.util.spec_from_file_location('arm_tracking_start_pose_test', ARM_TRACKING)
arm_tracking = importlib.util.module_from_spec(spec)
spec.loader.exec_module(arm_tracking)


def test_start_pose_adopts_current_base_yaw():
    arm_tracking._check_start_pose([13.8, 90.2, 44.8], [0., 90., 45.])


@pytest.mark.parametrize('joint', [1, 2])
def test_start_pose_still_checks_camera_down_joints(joint):
    pose = [0., 90., 45.]
    pose[joint] += 6.
    with pytest.raises(arm_tracking.ArmLinkError, match='camera-down pose'):
        arm_tracking._check_start_pose(pose, [0., 90., 45.])


def test_wait_for_target_gates_enabling_and_choose_again_holds_the_aim():
    config = arm_tracking.ArmConfig(neutral='level', camera_pose='rest', capture_time='host', lost_action='rest')
    geom = arm_tracking.tracking_geometry(None, config.base_weight)
    pose = arm_tracking.NEUTRAL_DEG[config.neutral]
    rest_model = np.array(geom.polarity) * np.radians(pose)
    plane = arm_tracking.RestPlane(geom, rest_model)
    pointer = arm_tracking.ArmPointer(geom, plane, config, pose)
    controller = arm_tracking.SteppedArm(pointer)
    calibration = SimpleNamespace(K=np.array([[930., 0., 640.], [0., 930., 360.], [0., 0., 1.]]),
                                  distortion=np.zeros(5), width=1280, height=720)
    bridge = arm_tracking.ArmBridge(config, 'dry-run', controller, plane, lambda: calibration, rest_model)
    row = {'fresh': True, 'capture_monotonic_s': 1., 'selected': {'center_px': [700., 360.]}}

    bridge.start(wait_for_target=True)
    assert bridge.update(row, 1.1, idle=True)['state'] == 'idle'
    assert not bridge.update(row, 1.1, target_ok=False)['enabled']
    assert not bridge.update(dict(row, fresh=False), 1.1)['enabled']
    assert bridge.update(row, 1.1)['enabled']
    assert bridge.update(dict(row, capture_monotonic_s=1.1), 1.2)['state'] == 'tracking'

    assert bridge.update({}, 1.3, idle=True)['state'] == 'idle'
    assert bridge.last_valid_s is None
    bridge.tick(10.)
    assert bridge.lost_since is None
