"""Correction-gain sweep: planner schedule (gimbal_bridge) and its per-step report (gain_sweep.py)."""
import ast
import importlib.util
import json
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bridge = _load('gimbal_bridge_sweep_test', DEPLOY / 'gimbal_bridge.py')
sweep = _load('gain_sweep_test', DEPLOY / 'gain_sweep.py')


def test_gain_sweep_keeps_python36_syntax():
    ast.parse((DEPLOY / 'gain_sweep.py').read_text(), feature_version=(3, 6))


def config(**kw):
    base = dict(setpoint_mode='ramp', rate_mode='kalman', correction_gain=.5, capture_lead_s=.085)
    base.update(kw)
    return bridge.PanConfig(**base)


def test_schedule_steps_from_the_first_planned_frame_and_keeps_the_last_gain(capsys):
    b = bridge.PanBridge(config(gain_schedule=(.2, .4, .6), gain_step_s=10.))
    assert b.correction_gain_at(100.) == (.2, 0)
    assert b.correction_gain_at(109.9) == (.2, 0)
    assert b.correction_gain_at(110.) == (.4, 1)
    assert b.correction_gain_at(125.) == (.6, 2)
    assert b.correction_gain_at(500.) == (.6, 2)
    printed = capsys.readouterr().out
    assert 'step 1/3: correction gain 0.2' in printed and 'step 3/3: correction gain 0.6' in printed


def test_without_a_schedule_the_configured_gain_is_used():
    b = bridge.PanBridge(config())
    assert b.correction_gain_at(5.) == (.5, None)


def test_schedule_gain_changes_the_ramp_correction():
    def goal(gain):
        b = bridge.PanBridge(config(gain_schedule=(gain,), gain_step_s=10.))
        result = b._ramp_command(10., math.radians(5.), 0., 0.)
        assert result['correction_gain'] == gain and result['gain_step'] == 0
        return result['ramp']['goal_rad']
    assert goal(.6) == pytest.approx(2 * goal(.3))


@pytest.mark.parametrize('kw', [dict(gain_schedule=(0.,)), dict(gain_schedule=(1.2,)),
                                dict(gain_schedule=(.3,), setpoint_mode='motor'),
                                dict(gain_schedule=(.02,), correction_deadband_gain=.05), dict(gain_step_s=1.)])
def test_bad_schedules_are_rejected(kw):
    with pytest.raises(ValueError):
        config(**kw)


def test_arguments_parse_the_schedule():
    import argparse
    parser = argparse.ArgumentParser()
    bridge.add_pan_arguments(parser)
    args = parser.parse_args(['--pan-setpoint-mode', 'ramp', '--pan-gain-schedule', '0.2, 0.3,0.4',
                              '--pan-gain-step-s', '15'])
    c = bridge.config_from_args(args)
    assert c.gain_schedule == (.2, .3, .4) and c.gain_step_s == 15.
    assert c.as_dict()['gain_schedule'] == [.2, .3, .4]
    with pytest.raises(ValueError):
        bridge.config_from_args(parser.parse_args(['--pan-gain-schedule', '0.2,x']))


def write_sweep(path, gains=(.2, .4, .2), step_s=10., wobble_deg=(0., 2., 0.)):
    """A record where the ball sits 1 deg off centre and the motor shakes by wobble_deg at 3 Hz in each step."""
    rows = [{'type': 'metadata', 'gimbal': {'config': {'gain_schedule': list(gains), 'gain_step_s': step_s}}}]
    motor = []
    t = 0.
    while t < step_s * len(gains):
        step = int(t // step_s)
        rows.append({'capture_monotonic_s': t, 'gimbal': {
            'usable': True, 'ball': {'offset_rad': math.radians(1.)}, 'target': {'smooth_rate_rad_s': 0.},
            'position': {'correction_gain': gains[step], 'gain_step': step}}})
        t += .04
    t = 0.
    while t < step_s * len(gains):
        step = min(int(t // step_s), len(gains) - 1)
        w = 2 * math.pi * 3.
        a = math.radians(wobble_deg[step])
        motor.append({'t': t, 'position_rad': a * math.sin(w * t), 'rate_rad_s': a * w * math.cos(w * t)})
        t += .02
    path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    Path(str(path) + '.motor.jsonl').write_text(''.join(json.dumps(m) + '\n' for m in motor))
    return path


def test_report_pools_repeated_gains_and_picks_the_steady_one(tmp_path):
    result = sweep.analyse(write_sweep(tmp_path / 'run.jsonl'))
    assert [s['gain'] for s in result['steps']] == [.2, .4, .2]
    pooled = {p['gain']: p for p in result['by_gain']}
    assert pooled[.2]['windows'] == 2
    assert pooled[.2]['median_off_deg'] == pytest.approx(1.)
    assert pooled[.2]['on_target_pct'] == pytest.approx(100.)
    assert pooled[.2]['osc_rms_deg'] < .05
    x = math.pi * 3. * sweep.SMOOTH_S  # a moving average passes sinc(f W) of a sine at f: the rest is the wobble
    assert pooled[.4]['osc_rms_deg'] == pytest.approx(2. / math.sqrt(2) * (1 - math.sin(x) / x), rel=.1)
    assert pooled[.4]['reversals_per_s'] == pytest.approx(6., rel=.2)
    assert result['best_gain'] == .2
    assert 'best' in sweep.format_report(result)


def test_report_needs_a_sweep(tmp_path):
    path = tmp_path / 'plain.jsonl'
    path.write_text(json.dumps({'capture_monotonic_s': 1., 'gimbal': {'usable': False}}) + '\n')
    with pytest.raises(ValueError):
        sweep.analyse(path)


def test_launcher_passes_the_schedule():
    text = (DEPLOY / 'start_gh5_live.sh').read_text()
    assert '--pan-gain-schedule "$TOAD_PAN_GAIN_SCHEDULE"' in text and 'TOAD_PAN_GAIN_STEP_S' in text


def write_response_sweep(path, responses=(.25, .15), step_s=10., bimodal_step=1):
    """A smooth response sweep: rows carry sweep_value; the command log has one velocity hump per move in every
    step except bimodal_step, whose moves have two."""
    rows = [{'type': 'metadata', 'gimbal': {'config': {'setpoint_mode': 'smooth', 'smooth_schedule': list(responses),
                                                       'gain_step_s': step_s}}}]
    t = 0.
    while t < step_s * len(responses):
        step = int(t // step_s)
        rows.append({'capture_monotonic_s': t, 'gimbal': {
            'usable': True, 'ball': {'offset_rad': math.radians(2. - step)}, 'target': {'smooth_rate_rad_s': 0.},
            'position': {'sweep_value': responses[step], 'gain_step': step, 'correction_gain': .45}}})
        t += .04
    lines, t = [], 0.
    while t < step_s * len(responses):
        step = int(t // step_s)
        phase = t % 1.
        speed = 30. * math.exp(-((phase - .5) / .1) ** 2)
        if step == bimodal_step:
            speed = 30. * (math.exp(-((phase - .4) / .07) ** 2) + math.exp(-((phase - .6) / .07) ** 2))
        lines.append({'submitted': None, 'write': t, 'ack': t + .002, 'refresh': True,
                      'line': 'TARGET 1 0 {:.6f}'.format(math.radians(speed))})
        t += .02
    motor = [{'t': i * .02, 'position_rad': 0., 'rate_rad_s': 0.} for i in range(int(step_s * len(responses) / .02))]
    path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    Path(str(path) + '.commands.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in lines))
    Path(str(path) + '.motor.jsonl').write_text(''.join(json.dumps(m) + '\n' for m in motor))
    return path


def test_response_sweep_reports_humps_and_recommends_only_smooth_steps(tmp_path):
    result = sweep.analyse(write_response_sweep(tmp_path / 'run.jsonl'))
    assert result['parameter'] == 'smooth response' and result['schedule'] == [.25, .15]
    pooled = {p['gain']: p for p in result['by_gain']}
    assert pooled[.25]['one_hump_pct'] == 100. and pooled[.25]['humps_per_move'] == 1.
    assert pooled[.15]['one_hump_pct'] == 0. and pooled[.15]['humps_per_move'] == 2.
    assert pooled[.15]['cost'] < pooled[.25]['cost']  # centred better, but it shook
    assert result['best_gain'] == .25
    report = sweep.format_report(result)
    assert report.startswith('Smooth response sweep') and '  250 ' in report and '1hump%' in report
    lenient = sweep.analyse(tmp_path / 'run.jsonl', min_one_hump=0.)
    assert lenient['best_gain'] == .15
