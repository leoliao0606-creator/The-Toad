"""Startup pose checks for the three-axis arm."""
import importlib.util
from pathlib import Path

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
