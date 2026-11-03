import math
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import BenchError
from stress_metrics import analyse, RPM_PER_RAD_S
from stress_test import Settings, StressRunner, plan, write_report


def trace(profile='REV', amplitude=1, duration=3000, stalled=False):
    data = []
    position = 0
    for i in range((duration + 400) // 20):
        t = i * 20 / duration
        enabled = i * 20 < duration
        if profile == 'REV':
            target = 0 if t < .1 or t >= .8 else (amplitude if t < .45 else -amplitude)
        elif profile == 'STEP':
            target = amplitude if .1 <= t < .55 else 0
        elif profile == 'SINE':
            target = amplitude * math.sin(i * .02 * 2 * math.pi)
        else:
            target = 0
        velocity = target if profile == 'REV' and not stalled else 0
        position = (position + velocity * .02) if profile == 'REV' else target
        data.append(dict(axis=1, seq=i, ms=i * 20, pos=position, vel_raw=velocity, vel=velocity,
                         target=target, vq=.2 if enabled else 0, enabled=int(enabled), mag=0x73,
                         i2c_errors=0, loop_us=500, tx_dropped=0, sensor_ok=1))
    return data


class FakeLink:
    def __init__(self):
        self.commands = []
    def send(self, line):
        self.commands.append(line)


class FakeBench:
    latest = None
    fail_calibration = False
    def __init__(self, port, axis, directory):
        FakeBench.latest = self
        self.capabilities = {'version': '11', 'stress': '1'}
        self.info = 'INFO THREE_AXIS_FOC version=11 stress=1'
        self.link = FakeLink()
        self.lock = threading.Lock()
        self.samples = []
        self.stage = ''
        self.closed = False
    def command(self, line, expected=None):
        self.link.send(line)
        if line.startswith('TEST '):
            tokens = line.split()
            self.samples.extend(trace(tokens[2], float(tokens[3]), int(tokens[4])))
        if line.startswith('STATUS '):
            return 'STATUS 1 enabled=0 fault=NONE '
        return expected or 'OK ' + line.split()[0]
    def wait(self, prefix, timeout=3):
        if self.fail_calibration and prefix.startswith('EVENT CAL'):
            raise BenchError('Calibration failed')
        return prefix
    def noise(self):
        return {'acceptable': True}
    def close(self):
        self.link.send('ESTOP')
        self.closed = True


class StressMetricTests(unittest.TestCase):
    def test_speed_both_directions_and_rpm_conversion(self):
        result = analyse(trace(), 1, 'REV', 1, 1, 3000)
        self.assertTrue(result['tracking_pass'])
        self.assertEqual(len(result['speed_segments']), 2)
        self.assertAlmostEqual(result['speed_segments'][0]['mean_rpm'], RPM_PER_RAD_S)
        self.assertAlmostEqual(result['speed_segments'][1]['mean_rpm'], -RPM_PER_RAD_S)

    def test_stalled_motor_never_passes_rpm(self):
        self.assertFalse(analyse(trace(stalled=True), 1, 'REV', 1, 1, 3000)['tracking_pass'])

    def test_position_return_must_settle_too(self):
        rows = trace('STEP', .2)
        self.assertTrue(analyse(rows, 1, 'STEP', 1, .2, 3000)['tracking_pass'])
        for row in rows:
            if row['enabled'] and row['ms'] > 1650:
                row['pos'] = .05
        self.assertFalse(analyse(rows, 1, 'STEP', 1, .2, 3000)['tracking_pass'])

    def test_missing_disabled_tail_rejected(self):
        with self.assertRaises(BenchError):
            analyse([r for r in trace() if r['enabled']], 1, 'REV', 1, 1, 3000)

    def test_truncated_test_rejected(self):
        with self.assertRaises(BenchError):
            analyse(trace()[:30], 1, 'REV', 1, 1, 3000)

    def test_voltage_or_sensor_failure_rejected(self):
        for field, value in (('vq', 1.1), ('sensor_ok', 0), ('seq', 999), ('i2c_errors', 1)):
            rows = trace()
            rows[30][field] = value
            with self.subTest(field=field), self.assertRaises(BenchError):
                analyse(rows, 1, 'REV', 1, 1, 3000)

    def test_manual_hold_does_not_invent_torque(self):
        rows = trace('HOLD')
        for r in rows[30:50]:
            r['pos'] = math.radians(20)
        result = analyse(rows, 1, 'HOLD', 1, 0, 3000)
        self.assertAlmostEqual(result['peak_deflection_deg'], 20)
        self.assertIsNone(result['torque_Nm'])
        self.assertAlmostEqual(result['recovery_after_peak_s'], .4)

    def test_sine_tracking_error(self):
        result = analyse(trace('SINE', .1), 1, 'SINE', 1, .1, 3000)
        self.assertAlmostEqual(result['tracking_rms_deg'], 0)
        self.assertAlmostEqual(result['amplitude_ratio'], 1)


class StressLifecycleTests(unittest.TestCase):
    def test_plan_only_never_opens_serial(self):
        with patch('stress_test.Bench') as bench:
            self.assertEqual(plan(Settings())['drive_mode'], 'HALF')
            self.assertFalse(bench.called)

    def test_high_power_decline_before_connect(self):
        runner = StressRunner(Settings(max_voltage=5), on_confirm=lambda _: False)
        with patch('stress_test.Bench') as bench, self.assertRaises(BenchError):
            runner.run()
        self.assertFalse(bench.called)

    def test_invalid_nonfinite_and_headroom(self):
        for changes in ({'max_voltage': float('nan')}, {'max_rpm': 701}, {'supply': 8, 'max_voltage': 3}, {'max_voltage': 6}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                Settings(**changes).validate()

    def test_cancel_sends_estop_immediately(self):
        runner = StressRunner(Settings())
        runner.bench = FakeBench(None, None, None)
        runner.cancel()
        self.assertEqual(runner.bench.link.commands, ['ESTOP'])
        with self.assertRaises(BenchError):
            runner.check()

    def test_noise_only_has_no_motion_and_always_closes_stopped(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder, patch('stress_test.Bench', FakeBench):
            directory = Path(folder) / 'result'
            result = StressRunner(Settings(tests='noise', output=str(directory)), on_message=lambda _: None).run()
            self.assertEqual(result['outcome'], 'noise_only')
            self.assertTrue(FakeBench.latest.closed)
            self.assertFalse(any(c.startswith(('CAL ', 'TEST ', 'ENABLE ')) for c in FakeBench.latest.link.commands))
            self.assertEqual(FakeBench.latest.link.commands[-1], 'ESTOP')
            self.assertTrue((directory / 'report.html').exists())

    def test_calibration_failure_stops_before_any_tests(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder, patch('stress_test.Bench', FakeBench), patch.object(FakeBench, 'fail_calibration', True):
            result = StressRunner(Settings(tests='rpm', output=str(Path(folder) / 'result')), on_message=lambda _: None).run()
            self.assertEqual(result['outcome'], 'aborted')
            self.assertFalse(any(c.startswith('TEST ') for c in FakeBench.latest.link.commands))
            self.assertEqual(FakeBench.latest.link.commands[-1], 'ESTOP')

    def test_extended_burst_is_shortened_and_cooldown_waited(self):
        runner = StressRunner(Settings(max_voltage=5), on_message=lambda _: None)
        runner.bench = FakeBench(None, None, None)
        runner.last_high_end = __import__('time').monotonic()
        waits = []
        runner.pause = waits.append
        runner.test('REV', 1, 5, 7000, 'bounded')
        self.assertGreater(waits[0], 5)
        test_command = next(c for c in runner.bench.link.commands if c.startswith('TEST '))
        self.assertEqual(test_command.split()[4], '2000')
        self.assertFalse(any(c.startswith('ENABLE ') for c in runner.bench.link.commands))

    def test_only_low_voltage_hold_can_opt_out_of_motion_guards(self):
        runner = StressRunner(Settings(), on_message=lambda _: None)
        runner.bench = FakeBench(None, None, None)
        runner.pause = lambda _: None
        runner.test('HOLD', 0, 3, 1000, 'hand_hold', motion_guard=False)
        commands = runner.bench.link.commands
        self.assertIn('TEST 1 HOLD 0 1000 NO_MOTION_GUARD', commands)
        self.assertFalse(any(command.startswith('GUARD ') for command in commands))
        self.assertFalse(runner.report['tests'][0]['motion_guard'])
        with self.assertRaises(ValueError):
            runner.test('STEP', .1, 1, 1000, 'step', motion_guard=False)
        with self.assertRaises(ValueError):
            runner.test('HOLD', 0, 3.1, 1000, 'high_hold', motion_guard=False)

    def test_hand_hold_burst_keeps_guard_and_two_second_deadline(self):
        runner = StressRunner(Settings(max_voltage=5, manual_hold=True, hold_burst=True),
                              on_message=lambda _: None, on_confirm=lambda _: True)
        runner.bench = FakeBench(None, None, None)
        waits = []
        runner.pause = waits.append
        runner.manual_hold()
        commands = runner.bench.link.commands
        self.assertEqual([c for c in commands if c.startswith('TEST ')],
                         ['TEST 1 HOLD 0 8000 1', 'TEST 1 HOLD 0 2000 1'])
        self.assertEqual([c for c in commands if c.startswith('LIMIT ')],
                         ['LIMIT 1 3 5 1.0', 'LIMIT 1 5 5 1.0'])
        self.assertEqual(len([c for c in commands if c.startswith('GUARD ')]), 2)
        self.assertIn(5, waits)

    def test_rpm_stops_each_voltage_after_two_misses(self):
        runner = StressRunner(Settings(max_voltage=1, max_rpm=120), on_message=lambda _: None)
        calls = []
        runner.test = lambda *a, **k: calls.append(a) or {'unstable': False, 'tracking_pass': False}
        runner.rpm_sweep()
        self.assertEqual(len(calls), 2)
        self.assertIsNone(runner.report['max_tested_tracking_rpm'])

    def test_low_speed_misses_do_not_skip_validated_tuning_speed(self):
        runner = StressRunner(Settings(max_voltage=1, max_rpm=60), on_message=lambda _: None)
        runner.report['selected_pid'] = {'velocity_tuning_target_rpm': 19.1}
        targets = []

        def trial(profile, amplitude, *args):
            rpm = round(amplitude * RPM_PER_RAD_S)
            targets.append(rpm)
            return {'unstable': False, 'tracking_pass': rpm == 20, 'speed_segments': []}

        runner.test = trial
        runner.rpm_sweep()
        self.assertEqual(targets, [5, 10, 20, 40, 60])
        self.assertEqual(runner.report['max_tested_tracking_rpm']['target_rpm'], 20)

    def test_test_fault_keeps_partial_metrics_and_sends_estop(self):
        runner = StressRunner(Settings(), on_message=lambda _: None)
        runner.bench = FakeBench(None, None, None)
        runner.pause = lambda _: None
        def abort(prefix, timeout=3):
            runner.bench.samples = runner.bench.samples[:100]
            raise BenchError('EVENT TEST 1 ABORTED')
        runner.bench.wait = abort
        with self.assertRaises(BenchError):
            runner.test('REV', 1, 2, 3000, 'interrupted')
        record = runner.report['tests'][0]
        self.assertEqual(record['outcome'], 'aborted')
        self.assertFalse(record['metrics']['capture_complete'])
        self.assertEqual(runner.bench.link.commands[-1], 'ESTOP')

    def test_cleanup_restores_accepted_not_rejected_pid(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder, patch('stress_test.Bench', FakeBench), patch.object(FakeBench, 'fail_calibration', True):
            runner = StressRunner(Settings(tests='rpm', output=str(Path(folder) / 'result')), on_message=lambda _: None)
            runner.accepted_pid = (.15, .3, 12)
            runner.run()
            commands = FakeBench.latest.link.commands
            self.assertIn('PID 1 VEL 0.15 0.3 0 1000', commands)
            self.assertIn('PID 1 POS 12 0 0 0', commands)

    def test_report_escapes_untrusted_text(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            directory = Path(folder)
            write_report(directory, {'tests': [], 'outcome': '<script>alert(1)</script>'})
            document = (directory / 'report.html').read_text(encoding='utf-8')
            self.assertNotIn('<script>', document)
            self.assertIn('&lt;script&gt;', document)


if __name__ == '__main__':
    unittest.main()
