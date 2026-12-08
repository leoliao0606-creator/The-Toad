"""run_live.sh presets: the 2026-11-16 standard (low-latency vision, gain 0.45) and the kept older preset."""
import os
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / 'deploy/jetson_nano/run_live.sh'


def settings(preset, **env):
    clean = {'PATH': os.environ['PATH'], 'HOME': os.environ.get('HOME', '/tmp')}
    clean.update(env)
    out = subprocess.run(['bash', str(SCRIPT), preset, '--print'], env=clean, capture_output=True, text=True,
                         check=True).stdout
    preset_settings = out.partition('Equivalent command:')[0]
    return dict(line.strip().split('=', 1) for line in preset_settings.splitlines() if line.startswith('  TOAD_'))


@pytest.mark.parametrize('preset', ['tuned', 'observe', 'detect'])
def test_standard_presets_use_low_latency_vision_and_gain_045(preset):
    s = settings(preset)
    assert (s['TOAD_GPU_PREPROCESS'], s['TOAD_TRACK_BETWEEN'], s['TOAD_CROP_ENGINE_SIZE']) == ('1', '1', '256x256')
    assert s['TOAD_PAN_CORRECTION_GAIN'] == '0.45'


@pytest.mark.parametrize('preset', ['tuned-nov14', 'fast'])
def test_older_presets_keep_their_vision_and_gain(preset):
    s = settings(preset)
    assert (s['TOAD_GPU_PREPROCESS'], s['TOAD_TRACK_BETWEEN']) == ('0', '0')
    assert 'TOAD_CROP_ENGINE_SIZE' not in s and s['TOAD_PAN_CORRECTION_GAIN'] == '0.7'


def test_caller_variables_win_and_cpu_letterbox_drops_the_crop_engine():
    s = settings('tuned', TOAD_PAN_CORRECTION_GAIN='0.55', TOAD_GPU_PREPROCESS='0')
    assert s['TOAD_PAN_CORRECTION_GAIN'] == '0.55' and s['TOAD_GPU_PREPROCESS'] == '0'
    assert 'TOAD_CROP_ENGINE_SIZE' not in s


def test_touch_preset_uses_tuned_vision_with_the_motor_off():
    s = settings('touch', TOAD_GIMBAL='serial', TOAD_TOUCH_SELECT='0', TOAD_FLOW_ROI='1')
    assert (s['TOAD_GIMBAL'], s['TOAD_TOUCH_SELECT'], s['TOAD_FLOW_ROI']) == ('off', '1', '0')
    tuned = settings('tuned')
    for key in ('MODEL', 'ENGINE_SIZE', 'CROP_ENGINE_SIZE', 'CAPTURE_SIZE', 'TRACKER',
                'GPU_PREPROCESS', 'TRACK_BETWEEN', 'THRESHOLD', 'PIPELINE'):
        assert s['TOAD_' + key] == tuned['TOAD_' + key]


@pytest.mark.parametrize(('preset', 'mode'), [('arm-touch', 'serial'), ('arm-dry', 'dry-run')])
def test_arm_selection_presets_wait_for_a_confirmed_target(preset, mode):
    s = settings(preset, TOAD_ARM_WAIT_FOR_TARGET='0', TOAD_TOUCH_SELECT='0')
    assert (s['TOAD_ARM'], s['TOAD_TOUCH_SELECT'], s['TOAD_ARM_WAIT_FOR_TARGET']) == (mode, '1', '1')
    assert s['TOAD_ARM_NEUTRAL'] == 'down'
    assert 'TOAD_ARM_WAIT_FOR_TARGET' not in settings('arm-touch-level')
    assert 'TOAD_ARM_WAIT_FOR_TARGET' not in settings('arm')


def test_smooth_preset_is_tuned_with_the_set_point_generator():
    s = settings('smooth')
    assert (s['TOAD_GPU_PREPROCESS'], s['TOAD_TRACK_BETWEEN'], s['TOAD_CROP_ENGINE_SIZE']) == ('1', '1', '256x256')
    assert s['TOAD_PAN_SETPOINT_MODE'] == 'smooth' and s['TOAD_GIMBAL'] == 'serial'
    assert (s['TOAD_PAN_SMOOTH_RESPONSE_MS'], s['TOAD_PAN_SMOOTH_PREDICT']) == ('170', '0.7')
    assert (s['TOAD_PAN_KALMAN_SIGMA_DEG'], s['TOAD_PAN_KALMAN_ACCEL']) == ('0.4', '5')
    assert s['TOAD_PAN_RAMP_HOLD_ON_LOSS'] == '1' and s['TOAD_PAN_KALMAN_MIN_UPDATES'] == '5'
    assert settings('smooth', TOAD_PAN_SMOOTH_RESPONSE_MS='150')['TOAD_PAN_SMOOTH_RESPONSE_MS'] == '150'
    assert 'TOAD_PAN_SETPOINT_MODE' not in settings('tuned')  # the launcher default (ramp) stays


def test_launcher_passes_every_smooth_setting():
    text = (SCRIPT.parent / 'start_gh5_live.sh').read_text()
    for option in ('response-ms', 'lead', 'play-deg', 'relax-ms', 'max-rate-deg-s', 'rate-fade', 'predict', 'refresh-ms',
                   'loss-coast-ms', 'steady-ms'):
        assert '--pan-smooth-' + option in text
    assert '--pan-smooth-response-schedule "$TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE"' in text
