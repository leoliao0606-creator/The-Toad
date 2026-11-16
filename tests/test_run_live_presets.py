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
    return dict(line.strip().split('=', 1) for line in out.splitlines() if line.startswith('  TOAD_'))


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
