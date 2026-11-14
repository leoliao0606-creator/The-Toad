"""Pan PID calibration (deploy/jetson_nano/pid_calibrate.py): step metrics, search, board rig safety."""
import ast
import importlib.util
import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


pid = _load('pid_calibrate_test', DEPLOY / 'pid_calibrate.py')


def second_order(goal_deg, zeta, wn=30., start_deg=0., seconds=.5, rate=50.):
    """Telemetry of an ideal second-order step response."""
    samples = []
    wd = wn * math.sqrt(1. - zeta * zeta)
    for k in range(int(seconds * rate)):
        t = k / rate
        y = 1. - math.exp(-zeta * wn * t) * (math.cos(wd * t) + zeta / math.sqrt(1. - zeta * zeta) * math.sin(wd * t))
        samples.append({'ms': 1000. * t, 'pos': math.radians(start_deg + (goal_deg - start_deg) * y),
                        'target': math.radians(goal_deg), 'vq': .5})
    return samples


def test_step_metrics_measure_overshoot_settling_and_rings():
    light = pid.step_metrics(0., math.radians(6.), second_order(6., .3))
    damped = pid.step_metrics(0., math.radians(6.), second_order(6., .9))
    expected = 100. * math.exp(-math.pi * .3 / math.sqrt(1. - .09))           # 37% for zeta 0.3
    assert light['overshoot_pct'] == pytest.approx(expected, abs=4.)
    assert light['rings'] >= 2 and damped['rings'] == 0
    assert damped['overshoot_pct'] < 1. and damped['settle_s'] < light['settle_s']
    assert damped['jitter_deg'] < .01                                          # settling is not counted as jitter


def test_evaluate_splits_steps_by_target_and_rejects_ringing():
    samples = second_order(6., .3) + [dict(s, ms=s['ms'] + 500.) for s in second_order(0., .3, start_deg=6.)]
    result = pid.evaluate(samples, .5)
    assert len(result['steps']) == 2 and result['steps'][1]['step_deg'] == pytest.approx(-6., abs=.2)
    assert not result['accepted'] and 'overshoot' in result['reason']
    good = second_order(6., .85) + [dict(s, ms=s['ms'] + 500.) for s in second_order(0., .85, start_deg=6.)]
    assert pid.evaluate(good, .5)['accepted']


def test_search_damps_a_heavier_payload_and_confirms_the_winner():
    heavy = pid.SimulatedRig(inertia=.003)
    lines = []
    result = pid.calibrate(heavy, math.radians(6.), .5, log=lines.append)
    baseline = result['trials'][0]
    chosen = [t for t in result['trials'] if t['stage'] == 'confirm'][0]
    assert result['outcome'] == 'calibrated' and result['confirmed']
    assert not baseline['accepted'] and baseline['overshoot_pct'] > 12.            # the current gains ring
    assert chosen['overshoot_pct'] < 3. and chosen['rings'] < .5
    assert result['chosen']['vel_p'] > pid.BASE['vel_p']                          # more velocity damping
    assert result['improvement_pct'] > 20. and len(lines) == len(result['trials'])


def test_search_keeps_the_current_gains_when_nothing_beats_them():
    class Rig(object):
        voltage_limit = 3.

        def trial(self, gains, targets, hold_s):
            zeta = .85 if gains == pid.BASE else .3
            samples, offset, previous = [], 0., 0.
            for target in targets:
                goal = math.degrees(target)
                samples += [dict(s, ms=s['ms'] + offset) for s in second_order(goal, zeta, start_deg=previous)]
                offset, previous = offset + 500., goal
            return samples
    result = pid.calibrate(Rig(), math.radians(6.), .5, log=lambda line: None)
    assert result['chosen'] == pid.BASE and not result['confirmed']
    assert 'keep' in result['outcome']


class FakeDriver(object):
    """Board stand-in: the pan follows each TARGET exactly; optionally runs away to test the range stop."""

    def __init__(self, runaway=False):
        self.commands, self.goal, self.runaway, self.capture = [], .2, runaway, None

    def positions(self):
        return [{'position': .2}, {'position': 0.}, {'position': 0.}]

    def command(self, line):
        self.commands.append(line)

    def target(self, axis, value):
        self.goal = value
        if self.capture is not None:
            ms = 20. * len(self.capture)
            for k in range(3):
                self.capture.append({'axis': float(axis), 'ms': ms + 20. * k, 'pos': value, 'target': value,
                                     'vq': .2, 'enabled': 1., 'sensor_ok': 1.})

    def start_capture(self):
        self.capture = []

    def stop_capture(self):
        samples, self.capture = self.capture, None
        return samples

    def latest(self):
        pos = self.goal + (1. if self.runaway and abs(self.goal - .2) > .01 else 0.)
        return {'pos': pos, 'enabled': 1., 'sensor_ok': 1.}


def test_board_rig_sets_gains_steps_around_the_start_and_reports_relative_angles(monkeypatch):
    monkeypatch.setattr(pid.time, 'sleep', lambda s: None)
    clock = iter(range(10 ** 6))
    monkeypatch.setattr(pid.time, 'monotonic', lambda: next(clock) * .25)
    driver = FakeDriver()
    rig = pid.BoardRig(driver, 1, math.radians(20.))
    samples = rig.trial({'vel_p': 1.3, 'vel_i': .3, 'pos_p': 20.}, pid.step_plan(math.radians(6.)), .5)
    assert driver.commands[:2] == ['PID 1 VEL 1.3 0.3 0 1000', 'PID 1 POS 20 0 0 0']
    assert any(c.startswith('STREAM 1 50 ') for c in driver.commands)
    targets = sorted(set(round(math.degrees(s['target']), 3) for s in samples))
    assert targets == [-6., 0., 6., 12.]                                          # relative to the 0.2 rad start


def test_board_rig_stops_when_the_pan_leaves_the_calibration_range(monkeypatch):
    monkeypatch.setattr(pid.time, 'sleep', lambda s: None)
    clock = iter(range(10 ** 6))
    monkeypatch.setattr(pid.time, 'monotonic', lambda: next(clock) * .01)
    rig = pid.BoardRig(FakeDriver(runaway=True), 1, math.radians(20.))
    with pytest.raises(RuntimeError, match='left the calibration range'):
        rig.trial(pid.BASE, pid.step_plan(math.radians(6.)), .5)


def test_telemetry_driver_parses_stream_lines_and_keeps_other_replies(monkeypatch):
    sys.path.insert(0, str(ROOT / 'Stm32H7Driver'))
    try:
        import stm32h7_driver

        class Link(object):
            def __init__(self, port, on_line):
                self.on_line, self.failure = on_line, None
                on_line('OK ESTOP')

            def send(self, line):
                self.on_line('OK ' + line.split()[0])

            def close(self):
                pass
        monkeypatch.setattr(stm32h7_driver, 'MotorLink', Link)
        driver = pid.telemetry_driver_class()('fake')
        driver.start_capture()
        driver._receive('DATA 1 7 1234 0.104700 0.1 0.2 0.104720 0.5 1 32 0 140 0 1')
        driver._receive('DATA 1 8 1254 0.1 0.1 0.2 0.1 0.5')                  # malformed: ignored
        assert driver.latest()['pos'] == pytest.approx(.1047) and driver.command('PING') == 'OK PING'
        samples = driver.stop_capture()
        assert len(samples) == 1 and samples[0]['target'] == pytest.approx(.10472) and samples[0]['ms'] == 1234.
    finally:
        sys.path.remove(str(ROOT / 'Stm32H7Driver'))


def test_simulated_run_writes_the_calibration_the_launcher_reads(tmp_path, capsys):
    output = tmp_path / 'calibrations' / 'pid_axis1.json'
    code = pid.main(['--simulate', '--output', str(output)])
    saved = json.loads(output.read_text())
    assert code == 0 and saved['outcome'] == 'calibrated' and saved['source'] == 'simulation'
    assert set(saved['chosen']) == {'vel_p', 'vel_i', 'pos_p'}
    assert 'Saved' in capsys.readouterr().out


def test_launcher_and_calibration_keep_nano_compatible_syntax():
    ast.parse((DEPLOY / 'pid_calibrate.py').read_text(), feature_version=(3, 6))
    script = (DEPLOY / 'run_live.sh').read_text()
    assert '--calibrate' in script and 'pid_calibrate.py' in script and '--saved-pid' in script


def test_friction_stops_short_counts_as_settled_and_the_search_stiffens_the_loop():
    rig = pid.SimulatedRig(friction=.02)                                          # like the camera-mounted pan
    baseline = pid.evaluate(rig.trial(pid.BASE, pid.step_plan(math.radians(6.)), .8), .8)
    assert baseline['overshoot_pct'] < 1. and baseline['unsettled'] == 0         # stops short, but stops
    assert .3 < baseline['steady_error_deg'] < 1.5
    result = pid.calibrate(pid.SimulatedRig(friction=.02), math.radians(6.), .8, log=lambda line: None)
    chosen = [t for t in result['trials'] if t['stage'] == 'confirm'][0]
    assert result['confirmed'] and chosen['steady_error_deg'] < baseline['steady_error_deg']
    assert result['chosen']['vel_p'] > pid.BASE['vel_p'] or result['chosen']['pos_p'] > pid.BASE['pos_p']
