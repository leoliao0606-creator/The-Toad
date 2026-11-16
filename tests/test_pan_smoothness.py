"""Velocity humps per move (deploy/jetson_nano/pan_smoothness.py)."""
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


sm = _load('pan_smoothness_test', DEPLOY / 'pan_smoothness.py')


def bell(t, centre, width, height):
    return height * math.exp(-((t - centre) / width) ** 2)


def series(fn, seconds=3., dt=.01):
    times = [i * dt for i in range(int(seconds / dt))]
    return times, [fn(t) for t in times]


def test_one_bell_is_one_hump_and_two_bells_in_one_move_are_two():
    t, v = series(lambda t: bell(t, 1., .15, 40.))
    result = sm.analyse(t, v)
    assert result['moves'] == 1 and result['unimodal_pct'] == 100. and result['humps_per_move'] == 1.
    t, v = series(lambda t: bell(t, 1., .12, 40.) + bell(t, 1.35, .12, 35.))  # dips to about 20 between
    result = sm.analyse(t, v)
    assert result['moves'] == 1 and result['max_humps'] == 2 and result['extra_humps'] == 1


def test_ripple_below_the_prominence_is_not_a_hump_and_a_plateau_counts_once():
    t, v = series(lambda t: (40. + 1.5 * math.sin(2 * math.pi * 8 * t)) if .5 < t < 2. else 0.)
    assert sm.analyse(t, v)['humps_per_move'] == 1.
    assert sm.humps([0., 5., 5., 5., 0.], 1.) == [1]
    assert sm.humps([0., 10., 2., 10., 0.], 3.) == [1, 3]  # equal humps both count
    assert sm.humps([0., 10., 8., 9., 0.], 3.) == [1]       # 1 deg/s dip: not a separate hump


def test_a_sign_change_starts_a_new_move_and_counts_a_reversal():
    t, v = series(lambda t: bell(t, .8, .12, 30.) - bell(t, 1.3, .12, 30.))
    result = sm.analyse(t, v)
    assert result['moves'] == 2 and result['unimodal_pct'] == 100.
    assert result['reversals_per_s'] == pytest.approx(1. / t[-1])


def test_noise_around_zero_is_not_a_move():
    t, v = series(lambda t: 3. * math.sin(40 * t))
    assert sm.analyse(t, v)['moves'] == 0


def test_commanded_rate_extrapolates_each_line_for_at_most_100_ms(tmp_path):
    log = tmp_path / 'run.jsonl.commands.jsonl'
    entries = [{'submitted': None, 'write': 10., 'ack': 10.005, 'line': 'TARGET 1 0 0.5', 'refresh': False},
               {'submitted': None, 'write': 10.2, 'ack': 10.205, 'line': 'TARGET 1 0.1 -0.2', 'refresh': True},
               {'line': 'PING'}]
    log.write_text(''.join(json.dumps(e) + '\n' for e in entries))
    commands = sm.read_commands(log)
    assert commands == [(10.005, 0., .5), (10.205, .1, -.2)]
    rates = sm.commanded_rate(commands, [10., 10.05, 10.15, 10.25, 10.4])
    assert math.isnan(rates[0])
    assert rates[1:] == pytest.approx([math.degrees(.5), 0., math.degrees(-.2), 0.])


def test_run_smoothness_reads_the_command_and_motor_logs(tmp_path):
    records = tmp_path / 'run.jsonl'
    records.write_text('{}\n')
    lines, motor = [], []
    for i in range(300):  # one smooth move commanded every 20 ms, the motor following
        t = 100. + .02 * i
        rate = math.radians(bell(t, 102., .3, 40.))
        lines.append({'submitted': None, 'write': t, 'ack': t + .005, 'line': 'TARGET 1 0 {:.6f}'.format(rate),
                      'refresh': True})
        motor.append({'t': t + .01, 'position_rad': 0., 'rate_rad_s': rate})
    Path(str(records) + '.commands.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in lines))
    Path(str(records) + '.motor.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in motor))
    result = sm.run_smoothness(records)
    assert result['commanded']['moves'] == 1 and result['commanded']['unimodal_pct'] == 100.
    assert result['motor']['moves'] == 1 and result['motor']['unimodal_pct'] == 100.
    assert 'one velocity hump' in sm.format_line('commanded', result['commanded'])
