"""Pan motor diagnosis (deploy/jetson_nano/motor_test.py): analysis, findings and the run with a simulated board."""
import ast
import importlib.util
import json
import math
from pathlib import Path
import sys
import threading
import time

import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'
sys.path.insert(0, str(DEPLOY))  # motor_test imports gimbal_link


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


mt = _load('motor_test_test', DEPLOY / 'motor_test.py')


def test_motor_test_keeps_python36_syntax():
    ast.parse((DEPLOY / 'motor_test.py').read_text(), feature_version=(3, 6))


def samples(positions, uq=0., dt=.02, target=0.):
    return [{'host_s': k * dt, 'position_deg': p, 'uq_v': uq if not callable(uq) else uq(k), 'target_deg': target}
            for k, p in enumerate(positions)]


def test_a_step_that_arrives_is_reached_with_its_settle_time():
    pos = [5. * (1 - math.exp(-k * .02 / .08)) for k in range(100)]
    r = mt.analyse_step(samples(pos, uq=.4), 0., 5., 3.)
    assert r['verdict'] == 'reached' and r['moved_fraction'] == pytest.approx(1., abs=.02)
    assert 0 < r['settle_s'] < .5 and r['uq_saturated_share'] == 0.


def test_a_rotor_that_does_not_move_while_the_controller_pushes_is_no_motion_at_the_limit():
    r = mt.analyse_step(samples([.02 * (k % 2) for k in range(100)], uq=-3.), 0., 5., 3.)
    assert r['verdict'] == 'no motion' and r['uq_saturated_share'] == 1. and r['uq_peak_v'] == 3.


def test_wrong_way_and_partial_steps():
    assert mt.analyse_step(samples([-.1 * k for k in range(30)]), 0., 5., 3.)['verdict'] == 'moved the wrong way'
    assert mt.analyse_step(samples([.03 * k for k in range(80)]), 0., 5., 3.)['verdict'] == 'partial'


def spin(follow):
    """Samples over the 10 s open-loop test, the rotor at follow(commanded deg, t)."""
    out, t = [], 0.
    while t < 10.:
        out.append({'host_s': 100. + t, 'position_deg': 20. + follow(mt.open_commanded_deg(t), t), 'uq_v': 0.})
        t += .02
    return out


def test_open_loop_turn_smooth_none_and_jerky():
    assert mt.analyse_spin(spin(lambda c, t: c - 3.), 100.)['verdict'] == 'smooth turn'
    backwards = mt.analyse_spin(spin(lambda c, t: -c), 100.)
    assert backwards['verdict'] == 'smooth turn' and backwards['encoder_counts_backwards']
    assert mt.analyse_spin(spin(lambda c, t: .1 * math.sin(t)), 100.)['verdict'] == 'no motion'

    def one_phase(c, t):  # pulled along only half of each electrical cycle: moves in bursts, then waits
        cycle = 360. / 11.
        return (c // cycle) * cycle + min(c % cycle, cycle / 2.)
    jerky = mt.analyse_spin(spin(one_phase), 100.)
    assert jerky['verdict'] == 'jerky or partial' or jerky['stalls'] > 2


def test_findings_for_no_torque_point_at_power_and_wiring_in_order():
    report = {'board': {'status': {'sensor_ok': '1'}}, 'encoder': {'ack': True, 'read_errors': 0},
              'steps': [{'verdict': 'no motion', 'uq_saturated_share': .9, 'uq_peak_v': 3.}] * 4}
    summary, details, checks = mt.diagnose(report)
    assert summary.startswith('NO TORQUE')
    assert '12 V supply' in checks[0] and '3-wire plug' in checks[1] and 'PWM' in checks[2]
    assert '--spin' in checks[-1]


def test_findings_with_the_open_loop_turn_separate_wiring_from_calibration():
    base = {'board': {'status': {'sensor_ok': '1'}}, 'encoder': {'ack': True, 'read_errors': 0},
            'steps': [{'verdict': 'no motion', 'uq_saturated_share': .9, 'uq_peak_v': 3.}]}
    smooth = dict(base, spin=[{'volts': .7, 'travel_deg': 355., 'stalls': 0, 'back_steps': 0, 'verdict': 'smooth turn'}])
    _, details, checks = mt.diagnose(smooth)
    assert any('calibration or the encoder alignment' in d for d in details)
    jerky = dict(base, spin=[{'volts': 1.5, 'travel_deg': 140., 'stalls': 6, 'back_steps': 3, 'verdict': 'jerky or partial'}])
    _, details, checks = mt.diagnose(jerky)
    assert '3-wire plug' in checks[0]
    dead = dict(base, spin=[{'volts': 1.5, 'travel_deg': 1., 'stalls': 0, 'back_steps': 0, 'verdict': 'no motion'}])
    _, details, checks = mt.diagnose(dead)
    assert any('no current reaches the windings' in d for d in details) and '12 V' in checks[0]


def test_an_encoder_fault_is_reported_before_anything_else():
    summary, _, checks = mt.diagnose({'board': {'status': {'sensor_ok': '0'}}, 'encoder': {'ack': False, 'read_errors': 3}})
    assert summary == 'ENCODER PROBLEM' and 'AS5600' in checks[0]
    prepared = {'board': {'status_prepared': {'sensor_ok': '0'}}, 'encoder': {'ack': True, 'read_errors': 0}}
    assert mt.diagnose(prepared)[0] == 'ENCODER PROBLEM'


def test_a_fresh_board_is_not_an_encoder_fault_and_its_restart_is_reported():
    report = {'board': {'status': {'sensor_ok': '0', 'configured': '0'}, 'fresh_reset': True,
                        'status_prepared': {'sensor_ok': '1'}}, 'encoder': {'ack': True, 'read_errors': 0}}
    summary, details, _ = mt.diagnose(report)
    assert summary != 'ENCODER PROBLEM' and any('restarted' in d for d in details)


# --- the whole run against a simulated board ---------------------------------------------------------------

class FakeBoard(object):
    """Just enough of stm32h7_driver.GimbalDriver: closed-loop dynamics and 50 Hz DATA telemetry."""
    condition = 'healthy'  # healthy | no_power | flipped

    def __init__(self, port):
        self.position = self.goal = self.uq = 0.
        self.enabled = False
        self.stream_until = 0.
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.commands = []
        threading.Thread(target=self._run, daemon=True).start()

    def _receive(self, line):
        pass

    def _run(self):
        seq = 0
        while not self.stop.is_set():
            with self.lock:
                if self.enabled:
                    error = self.goal - self.position
                    self.uq = max(-3., min(3., 40. * error))
                    if self.condition == 'healthy':
                        self.position += error * .25
                    elif self.condition == 'flipped':
                        self.position -= .02 * (1 if error > 0 else -1)
                else:
                    self.uq = 0.
                streaming = time.monotonic() < self.stream_until
                line = 'DATA 1 {} {} {:.6f} 0 0 {:.6f} {:.5f} {} 115 0 140 0 1'.format(
                    seq, seq * 20, self.position, self.goal, self.uq, int(self.enabled))
            if streaming:
                self._receive(line)
                seq += 1
            time.sleep(.02)

    def command(self, line, expected=None):
        self.commands.append(line)
        parts = line.split()
        with self.lock:
            if parts[0] == 'STREAM':
                self.stream_until = 0. if parts[1] == 'OFF' else time.monotonic() + int(parts[3]) / 1000.
            if parts[0] == 'INFO':
                return 'INFO THREE_AXIS_FOC version=12'
            if parts[0] == 'DIAG':
                self._receive('DIAG 1 bus_hz=400000 internal_pullups=0 sda_idle=1 scl_idle=1 ack_0x36=1')
                self._receive('DIAG 1 sample=1 status=0x73 detected=1 weak=1 strong=0 other_bits=0x43 raw=2048')
        return 'OK ' + parts[0]

    def status(self, axis):
        return {'configured': '1', 'calibrated': '1', 'enabled': str(int(self.enabled)), 'fault': 'NONE', 'sensor_ok': '1',
                'weak': '1', 'mag': '0x73', 'i2c_errors': '0', 'loop_us': '140'}

    def positions(self):
        with self.lock:
            sample = {'position': self.position, 'velocity': 0., 'enabled': self.enabled, 'fault': 'NONE'}
        return [sample, dict(sample), dict(sample)]

    def setup_axis(self, axis, **kw):
        self.commands.append('SETUP')

    def enable(self, axis):
        with self.lock:
            self.enabled = True

    def disable(self, axis):
        with self.lock:
            self.enabled = False

    def estop(self):
        with self.lock:
            self.enabled = False
        self.commands.append('ESTOP')

    def target(self, axis, value, rate=None):
        with self.lock:
            self.goal = value

    def close(self):
        self.stop.set()


def run(monkeypatch, tmp_path, condition, extra=()):
    monkeypatch.setattr(mt.gimbal_link, 'find_port', lambda port: '/dev/fake')
    monkeypatch.setattr(FakeBoard, 'condition', condition)
    report = tmp_path / 'motor-test'
    return mt.main(['--step-s', '.6', '--report', str(report)] + list(extra), driver_factory=FakeBoard), report


def test_a_healthy_motor_passes_and_the_report_is_written(monkeypatch, tmp_path, capsys):
    result, report = run(monkeypatch, tmp_path, 'healthy')
    assert result['outcome'] == 'done' and result['diagnosis']['summary'] == 'MOTOR ACTUATES NORMALLY'
    assert [s['verdict'] for s in result['steps']] == ['reached'] * 4
    saved = json.loads(Path(str(report) + '.json').read_text())
    assert saved['diagnosis']['summary'] == 'MOTOR ACTUATES NORMALLY' and saved['telemetry']
    if importlib.util.find_spec('matplotlib'):
        assert Path(str(report) + '.png').stat().st_size > 5000
    assert '=== MOTOR ACTUATES NORMALLY ===' in capsys.readouterr().out


def test_no_power_shows_full_voltage_without_motion_and_lists_what_to_check(monkeypatch, tmp_path, capsys):
    result, _ = run(monkeypatch, tmp_path, 'no_power')
    summary = result['diagnosis']['summary']
    assert summary.startswith('NO TORQUE')
    assert all(s['verdict'] == 'no motion' and s['uq_peak_v'] == pytest.approx(3.) for s in result['steps'][:3:2])
    out = capsys.readouterr().out
    assert 'Check, in this order:' in out and '12 V supply' in out


def test_a_flipped_calibration_is_stopped_before_it_runs_away(monkeypatch, tmp_path):
    monkeypatch.setattr(mt, 'RUNAWAY_MARGIN_DEG', 2.)
    result, _ = run(monkeypatch, tmp_path, 'flipped', ['--step-s', '2'])
    assert result['steps'][0]['verdict'] == 'moved the wrong way' and 'runaway_deg' in result['steps'][0]
    assert result['diagnosis']['summary'] == 'MOTOR MOVES THE WRONG WAY'


def test_laptop_wrapper_and_sync_list():
    wrapper = (ROOT / 'scripts/nano_motor_test.sh').read_text()
    assert 'motor_test.py --report' in wrapper and 'motor_tests' in wrapper and 'America/New_York' in wrapper
    assert 'motor_test.py' in (ROOT / 'scripts/sync_nano.sh').read_text()
