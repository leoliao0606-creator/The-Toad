"""Commanded vs actual pan acceleration figure of a live run (deploy/jetson_nano/pan_figure.py)."""
import ast
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


figure = _load('pan_figure_test', DEPLOY / 'pan_figure.py')


def ramp(t0, angle, rate, interval=.05, follow=0., hold=.25, limit=math.radians(85)):
    return {'axis': 1, 'angle': angle, 'rate': rate, 't0': t0, 't1': t0 + interval, 'follow_rate': follow,
            'until': t0 + max(interval, hold), 'limit': limit, 'period': .04}


def test_pan_figure_keeps_python36_syntax():
    ast.parse((DEPLOY / 'pan_figure.py').read_text(), feature_version=(3, 6))


def test_commanded_follows_each_ramp_until_the_next_one_and_then_holds():
    segments = [(10., ramp(10., 0., 1., follow=.5), 0.), (10.2, None, .3)]
    grid = np.array([9.9, 10., 10.025, 10.1, 10.25, 10.3])
    angle, rate = figure.commanded_on(grid, segments)
    assert math.isnan(angle[0]) and math.isnan(rate[0])
    assert angle[1:4] == pytest.approx([0., .025, .05 + .5 * .05])
    assert rate[1:4] == pytest.approx([1., 1., .5])
    assert angle[4:] == pytest.approx([.3, .3]) and rate[4:] == pytest.approx([0., 0.])


def test_commanded_rate_is_zero_after_the_ramp_ends():
    angle, rate = figure.commanded_on(np.array([10.1, 10.4]), [(10., ramp(10., 0., 2., hold=.25), 0.)])
    assert rate == pytest.approx([0., 0.])
    assert angle == pytest.approx([.1, .1])


def test_derivative_is_exact_on_a_line_and_spreads_a_step_over_the_window():
    dt = .005
    t = np.arange(0., 1., dt)
    assert np.nanmax(np.abs(figure.derivative(3. * t, dt, .1)[20:-20] - 3.)) < 1e-9
    step = np.where(t < .5, 0., 1.)
    acc = figure.derivative(step, dt, .1)
    assert np.nansum(acc) * dt == pytest.approx(1., rel=1e-6)  # the step's whole change survives
    assert np.nanmax(acc) < 1. / .1 * 1.6  # spread over about one window, not one sample
    with_gap = 3. * t
    with_gap[100] = np.nan
    assert np.isnan(figure.derivative(with_gap, dt, .1)[95:106]).all()


def test_resample_leaves_gaps_empty():
    times = np.array([0., .02, .04, .5, .52])
    out = figure.resample(np.array([.01, .03, .2, .51, .6]), times, np.arange(5.), max_gap_s=.1)
    assert out[:2] == pytest.approx([.5, 1.5])
    assert math.isnan(out[2]) and math.isnan(out[4])
    assert out[3] == pytest.approx(3.5)


def write_run(path, lag_s=.06, duration_s=6.):
    """Sinusoidal commanded set points as ramps and a motor that follows them lag_s later."""
    header = {'type': 'metadata', 'command_options': {'pan_correction_gain': .7}}
    rows, motor = [header], []
    w = 2 * math.pi * .8
    angle = lambda t: .2 * math.sin(w * t)
    frame = .04
    t = 100.
    while t < 100. + duration_s:
        rate = (angle(t + frame) - angle(t)) / frame
        rows.append({'capture_monotonic_s': t - .09, 'host_frame_age_ms': 90., 'sequence': len(rows),
                     'gimbal': {'usable': True, 'submitted': True, 'reason': 'tracking', 'active_path': 'position',
                                'target': {'raw_angle_rad': angle(t)},
                                'position': {'command': 'TARGET 1 x y', 'angle_rad': angle(t), 'rate_rad_s': rate,
                                             'ramp': ramp(t, angle(t), rate, interval=frame)}}})
        t += frame
    t = 100.
    while t < 100. + duration_s:
        motor.append({'t': t, 'position_rad': angle(t - lag_s), 'rate_rad_s': .2 * w * math.cos(w * (t - lag_s)),
                      'enabled': True, 'fault': 'NONE'})
        t += .02
    path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    Path(str(path) + '.motor.jsonl').write_text(''.join(json.dumps(m) + '\n' for m in motor))
    return path


def test_compute_finds_the_motor_lag_and_matching_accelerations(tmp_path):
    records = write_run(tmp_path / 'run.jsonl', lag_s=.06)
    data = figure.compute(records)
    s = data['summary']
    assert s['actual_lag_ms'] == pytest.approx(60., abs=10.)
    assert s['correlation_at_lag'] > .95
    expected_rms = .2 * (2 * math.pi * .8) ** 2 / math.sqrt(2) * 180 / math.pi
    assert s['commanded_deg_s2']['rms'] == pytest.approx(expected_rms, rel=.1)
    assert s['actual_deg_s2']['rms'] == pytest.approx(expected_rms, rel=.1)
    assert data['settings'] == {'pan_correction_gain': .7}


def test_compute_without_a_motor_log_is_none(tmp_path):
    records = tmp_path / 'run.jsonl'
    records.write_text('{}\n')
    assert figure.compute(records) is None


def test_save_writes_the_figure_and_its_numbers(tmp_path):
    pytest.importorskip('matplotlib')
    records = write_run(tmp_path / 'run.jsonl', duration_s=20.)
    output = figure.save(records, zooms=2, zoom_s=3.)
    assert output == Path(str(records) + '.accel.png') and output.stat().st_size > 10000
    numbers = json.loads(output.with_suffix('.json').read_text())
    assert numbers['window_ms'] == 100. and numbers['commanded_segments'] > 400
    assert figure.zoom_windows(figure.compute(records), 2, 3.)


def test_realtime_and_start_scripts_offer_the_figure():
    assert "--pan-figure" in (DEPLOY / 'realtime.py').read_text()
    for script in (DEPLOY / 'start_gh5_live.sh', ROOT / 'scripts/start_desktop_live.sh'):
        assert '--pan-figure "${TOAD_PAN_FIGURE:-on}"' in script.read_text()
    assert 'pan_figure.py' in (ROOT / 'scripts/sync_nano.sh').read_text()


def test_the_command_log_is_the_commanded_set_point_and_humps_are_counted(tmp_path):
    """With <records>.commands.jsonl (every acknowledged line, refreshes included) the figure uses it, not the ramps."""
    records = write_run(tmp_path / 'run.jsonl', duration_s=8.)
    lines, t = [], 100.
    w = 2 * math.pi * .8
    while t < 108.:  # a set point sampled every 20 ms: angle and its exact rate
        lines.append({'submitted': None, 'write': t - .005, 'ack': t, 'refresh': True,
                      'line': 'TARGET 1 {:.7f} {:.7f}'.format(.2 * math.sin(w * t), .2 * w * math.cos(w * t))})
        t += .02
    Path(str(records) + '.commands.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in lines))
    data = figure.compute(records)
    assert data['commanded_source'] == 'acknowledged TARGET lines' and data['commands'] == len(lines)
    inside = np.isfinite(data['cmd_rate'])
    expected = np.degrees(.2 * w * np.cos(w * (data['t'][inside] + data['t0'])))
    assert np.max(np.abs(data['cmd_rate'][inside] - expected)) < 6.  # within one 20 ms line of a 57 deg/s sine
    humps = data['summary']['velocity_humps']['commanded']
    assert humps['moves'] >= 10 and humps['unimodal_pct'] == 100.


def test_angle_line_segments_extrapolate_for_at_most_100_ms():
    segments = [(10., {'line_rate': 1.}, .5)]
    angle, rate = figure.commanded_on(np.array([10., 10.05, 10.2]), segments)
    assert angle == pytest.approx([.5, .55, .6]) and rate == pytest.approx([1., 1., 0.])


def test_title_names_the_smooth_set_point_instead_of_the_gain():
    data = {'settings': {'pan_setpoint_mode': 'smooth', 'pan_smooth_response_ms': 200., 'pan_correction_gain': .45,
                         'pan_correction_deadband_deg': 1.5, 'track_between': True}}
    title = figure._title('run.jsonl', data)
    assert 'smooth set point, response 200 ms' in title and 'gain' not in title and 'dead zone' not in title
    data['settings']['pan_smooth_response_schedule'] = '250,200'
    assert 'response sweep 250,200 ms' in figure._title('run.jsonl', data)
