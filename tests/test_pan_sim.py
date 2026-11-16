"""Closed-loop rig simulation of the pan planner (deploy/jetson_nano/pan_sim.py).

These are the bench checks for setpoint_mode smooth before it runs on the rig: the real planner and the real
serial sender logic, a rig model with the measured delays, noise, a capture lead and bearing scale that differ
from the planner's (so the camera's own motion leaks into the ball estimate) and a camera that bends against
the motor's acceleration.
"""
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


sim = _load('pan_sim_test', DEPLOY / 'pan_sim.py')
_cache = {}


def result(scenario, preset='smooth', seed=0):
    key = (scenario, preset, seed)
    if key not in _cache:
        _cache[key] = sim.simulate(sim.config_for(preset), scenario, seed)['metrics']
    return _cache[key]


@pytest.mark.parametrize('scenario', ['steps', 'stop', 'swings', 'hand', 'fast', 'loss'])
@pytest.mark.parametrize('seed', [0, 1])
def test_smooth_commands_one_velocity_hump_per_move(scenario, seed):
    m = result(scenario, seed=seed)
    # 'stop' starts at full speed from rest, harsher than a hand: at the 170 ms default one of its five moves can
    # get a second hump (the live sweep at 170 ms had none); 200 ms removes it (test below)
    floor = 80. if scenario == 'stop' else 90.
    assert m['commanded']['moves'] >= 2
    assert m['commanded']['unimodal_pct'] >= floor
    assert m['motor']['unimodal_pct'] >= floor


def test_a_longer_response_removes_the_last_humps_of_a_sudden_stop():
    for seed in (0, 1):
        m = sim.simulate(sim.config_for('smooth', {'pan_smooth_response_ms': 200.}), 'stop', seed)['metrics']
        assert m['commanded']['unimodal_pct'] == 100. and m['hold_reversals'] == 0


@pytest.mark.parametrize('scenario', ['steps', 'stop', 'hand', 'fast', 'loss'])
def test_smooth_barely_overshoots_and_does_not_reverse_at_holds(scenario):
    m = result(scenario)
    assert m['overshoot_deg_max'] < .7
    assert m['hold_reversals'] <= 3  # small creeps back from a fraction of a degree of overshoot
    assert m['hold_motion_rms_deg'] < .2


@pytest.mark.parametrize('scenario', ['steps', 'stop', 'swings', 'hand', 'fast', 'loss'])
def test_smooth_acceleration_stays_far_below_the_ramp_planner(scenario):
    smooth, ramp = result(scenario), result(scenario, 'tuned')
    assert smooth['commanded_accel_p99'] < 500.
    assert smooth['commanded_accel_p99'] < .5 * ramp['commanded_accel_p99']


def test_the_ramp_planner_shows_the_problem_the_smooth_mode_removes():
    ramp = result('steps', 'tuned')
    assert ramp['commanded']['unimodal_pct'] < 50.  # the per-frame ramp: several humps per correction
    assert result('steps')['commanded']['unimodal_pct'] == 100.


def test_a_still_ball_keeps_the_camera_still():
    m = result('still')
    assert m['commanded']['moves'] <= 1  # only the first swing onto the ball
    assert m['rms_error_deg'] < 1.5 and m['on_target_pct'] > 90.


def test_smoothness_costs_some_centring_but_not_much():
    for scenario in ('steps', 'hand', 'stop'):
        assert result(scenario)['rms_error_deg'] < result(scenario, 'tuned')['rms_error_deg'] + 2.


def test_a_flexible_mount_makes_the_ramp_ring_but_not_the_smooth_set_point():
    """4x the flex (2 deg per 1000 deg/s^2): the per-frame ramp rings as on the rig at gain 0.7, smooth does not."""
    rig = sim.Rig(flex_s2=.002)
    smooth = sim.simulate(sim.config_for('smooth'), 'hand', 0, rig)['metrics']
    ramp = sim.simulate(sim.config_for('tuned'), 'hand', 0, rig)['metrics']
    assert smooth['commanded']['unimodal_pct'] >= 90. and smooth['hold_reversals'] <= 8
    assert smooth['overshoot_deg_max'] < 1. and smooth['hold_motion_rms_deg'] < .3
    assert ramp['hold_reversals'] > 10 * max(1, smooth['hold_reversals']) and ramp['overshoot_deg_max'] > 3.


def test_a_wrong_capture_lead_costs_overshoot_but_not_smoothness():
    """The lead 25 ms off (the planner assumes 85 ms, the rig has 110): the leak overshoots any planner by
    about 1-2 deg; the smooth set point keeps one hump per move and comes back slowly."""
    rig = sim.Rig(flex_s2=.002, lead_s=.11)
    m = sim.simulate(sim.config_for('smooth'), 'hand', 0, rig)['metrics']
    assert m['commanded']['unimodal_pct'] >= 90.
    # the hold motion here is the slow (1 s) creep back from that overshoot, not shaking
    assert m['overshoot_deg_max'] < 2. and m['hold_motion_rms_deg'] < .5


def test_overrides_reach_the_planner_and_unknown_ones_are_refused():
    config = sim.config_for('smooth', {'pan_smooth_response_ms': 120.})
    assert config.smooth_response_s == pytest.approx(.12)
    with pytest.raises(ValueError):
        sim.config_for('smooth', {'pan_no_such_setting': 1})
    with pytest.raises(ValueError):
        sim.Rig(no_such_setting=1)


def test_replay_runs_a_recorded_run_through_the_planner(tmp_path):
    """A record written from a simulated run (rows + POS log) replays open loop and stays single-humped."""
    out = sim.simulate(sim.config_for('smooth'), 'steps', 0)
    records = tmp_path / 'gh5-live-20260101T000000Z.jsonl'
    rig = sim.Rig()
    rows, motor = [], []
    times, cams = out['t'], out['camera']
    for i in range(0, len(times), 3):  # a row every 15 ms from the simulated camera and ball
        exposure = times[i]
        bearing = math.radians(out['ball'][i] - cams[i]) / rig.bearing_scale
        rows.append(sim._row(i, exposure, rig, .085, bearing, True, exposure + rig.lead_s + .04))
    for t, m, r in zip(times[::4], out['motor'][::4], out['motor_rate'][::4]):
        motor.append({'t': t, 'position_rad': math.radians(m), 'rate_rad_s': math.radians(r)})
    records.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    Path(str(records) + '.motor.jsonl').write_text(''.join(json.dumps(m) + '\n' for m in motor))
    replayed = sim.replay(records, sim.config_for('smooth'))['metrics']
    assert replayed['commanded']['moves'] >= 6 and replayed['commanded']['unimodal_pct'] >= 90.
    assert replayed['lines'] > 0


def test_cli_prints_a_table(capsys):
    sim.main(['sim', '--scenario', 'still', '--preset', 'smooth'])
    printed = capsys.readouterr().out
    assert 'still smooth' in printed and 'cmd1%' in printed
