import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import BenchError, noise_metrics, parse_sample, trial_metrics, validate_capture, watchdog_metrics


def samples(count=150, noise=0):
    return [dict(axis=1, seq=i, ms=i * 20, pos=noise * (-1) ** i,
                 vel_raw=0., vel=0., target=0., vq=0., enabled=0,
                 mag=0x73, i2c_errors=0, loop_us=500, tx_dropped=0, sensor_ok=1)
            for i in range(count)]


def velocity_trial(oscillation=0., stalled=False):
    data = samples(113)
    angle = 0.
    for i, item in enumerate(data):
        item['enabled'] = int(i < 90)
        target = 0. if i < 9 or i >= 81 else (0.25 if i < 45 else -0.25)
        item['target'] = target
        item['vel'] = 0. if stalled else target + oscillation * math.sin(i * 1.7)
        angle += item['vel'] * 0.02
        item['pos'] = angle
        item['vq'] = 0.1 if item['enabled'] else 0
    return data


class TuningTests(unittest.TestCase):
    def test_parser_preserves_integer_status_and_voltage(self):
        item = parse_sample('DATA 1 4 123 0.01 -0.2 -0.1 0.06 0.4 1 115 0 500 0 1')
        self.assertEqual(item['mag'], 0x73)
        self.assertEqual(item['vq'], 0.4)
        self.assertIsNone(parse_sample('OK ESTOP'))

    def test_parser_rejects_nonfinite_and_truncated(self):
        for line in ('DATA 1 2', 'DATA 1 4 123 nan 0 0 0 0 0 115 0 500 0 1'):
            with self.assertRaises(BenchError):
                parse_sample(line)

    def test_stable_weak_field_is_reported_without_claiming_accuracy(self):
        result = noise_metrics(samples(noise=0.001), 1)
        self.assertTrue(result['acceptable'])
        self.assertTrue(result['weak_field'])

    def test_stationary_gate_rejects_movement_and_enabled_motor(self):
        self.assertFalse(noise_metrics(samples(noise=0.02), 1)['acceptable'])
        data = samples()
        data[20]['enabled'] = 1
        with self.assertRaises(BenchError):
            noise_metrics(data, 1)

    def test_stream_gap_and_i2c_error_abort(self):
        for field, value in (('seq', 99), ('ms', 9000), ('i2c_errors', 1),
                             ('tx_dropped', 1), ('sensor_ok', 0), ('mag', 0x28)):
            data = samples()
            data[20][field] = value
            with self.subTest(field=field), self.assertRaises(BenchError):
                validate_capture(data, 1)

    def test_velocity_tracking_accepted(self):
        result = trial_metrics(velocity_trial(), 1, 'VEL')
        self.assertTrue(result['usable'])
        self.assertFalse(result['unstable'])

    def test_stall_is_not_mistaken_for_a_good_controller(self):
        result = trial_metrics(velocity_trial(stalled=True), 1, 'VEL')
        self.assertFalse(result['usable'])

    def test_oscillation_rejected(self):
        result = trial_metrics(velocity_trial(oscillation=0.5), 1, 'VEL')
        self.assertTrue(result['unstable'])
        self.assertFalse(result['usable'])

    def test_voltage_and_travel_abort(self):
        for field, value in (('vq', 1.01), ('pos', 0.5)):
            data = velocity_trial()
            data[20][field] = value
            with self.subTest(field=field), self.assertRaises(BenchError):
                trial_metrics(data, 1, 'VEL')

    def test_partway_position_move_is_not_accepted(self):
        data = samples(275)
        for i, item in enumerate(data):
            item['enabled'] = int(i < 250)
            item['target'] = 0.06 if 25 <= i < 125 else 0.
            item['pos'] = 0.03 if 25 <= i < 125 else 0.
        result = trial_metrics(data, 1, 'POS')
        self.assertFalse(result['usable'])
        self.assertAlmostEqual(result['terminal_position_error'], 0.03)

    def test_position_step_and_return_both_must_settle(self):
        data = samples(275)
        for i, item in enumerate(data):
            item['enabled'] = int(i < 250)
            item['target'] = 0.06 if 25 <= i < 125 else 0.
            item['pos'] = item['target']
        self.assertTrue(trial_metrics(data, 1, 'POS')['usable'])
        for item in data[125:250]:
            item['pos'] = 0.02
        self.assertFalse(trial_metrics(data, 1, 'POS')['usable'])

    def test_watchdog_timing_and_no_automatic_restart(self):
        data = samples()
        for item in data[:50]:
            item['enabled'] = 1
        result = watchdog_metrics(data, 1)
        self.assertEqual(result['shutdown_ms_from_first_active_sample'], 1000)
        data[80]['enabled'] = 1
        with self.assertRaises(BenchError):
            watchdog_metrics(data, 1)

    def test_watchdog_rejects_late_or_absent_shutdown(self):
        for duration in (60, 150):
            data = samples()
            for item in data[:duration]:
                item['enabled'] = 1
            with self.subTest(duration=duration), self.assertRaises(BenchError):
                watchdog_metrics(data, 1)


if __name__ == '__main__':
    unittest.main()
