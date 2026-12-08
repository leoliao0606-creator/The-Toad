"""Unit tests for analysis.py on synthetic telemetry. Run: python -m unittest discover tests"""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import analysis as an  # noqa: E402


def sample(ms, pos, vel=0.0, target=0.0, uq=0.0, enabled=1, vlimit=6.0):
    return {'ms': ms, 'pos': pos, 'vel': vel, 'target': target, 'uq': uq, 'enabled': enabled,
            'fault': 0, 'loop_us': 120, 'heat': 0.0, 'vlimit': vlimit}


class ParseTests(unittest.TestCase):
    def test_parses_data_line(self):
        s = an.parse_data('DATA 1234 0.50000 1.2000 0.52360 2.5000 1 0 118 3.2 6.000')
        self.assertEqual(s['ms'], 1234)
        self.assertAlmostEqual(s['target'], 0.5236)
        self.assertEqual(s['enabled'], 1)

    def test_rejects_short_or_corrupt_lines(self):
        self.assertIsNone(an.parse_data('DATA 1 2 3'))
        self.assertIsNone(an.parse_data('STATUS calibrated=1'))
        self.assertIsNone(an.parse_data('DATA 1 nan 0 0 0 1 0 1 0 6'))


class StepTests(unittest.TestCase):
    def make_step(self, zeta, wn=25.0, amp=0.5):
        out = []
        for i in range(250):  # 2.5 s at 100 Hz, step from 10% to 55%
            t = i / 100
            on = 0.25 <= t < 1.375
            target = amp if on else 0.0
            tau = t - 0.25
            if on and tau >= 0:
                wd = wn * math.sqrt(1 - zeta ** 2)
                y = 1 - math.exp(-zeta * wn * tau) * (math.cos(wd * tau) + zeta / math.sqrt(1 - zeta ** 2) * math.sin(wd * tau))
                pos = amp * y
            else:
                pos = 0.0
            out.append(sample(i * 10, pos, target=target, uq=1.0))
        return out

    def test_well_damped_step_settles(self):
        m = an.step_metrics(self.make_step(0.7), 0.0, 0.5)
        self.assertIsNotNone(m['settle_ms'])
        self.assertLess(m['overshoot_deg'], 2.0)
        self.assertLess(abs(m['final_error_deg']), 0.2)
        self.assertFalse(m['oscillating'])
        self.assertTrue(math.isfinite(an.step_cost(m)))

    def test_underdamped_costs_more(self):
        good = an.step_cost(an.step_metrics(self.make_step(0.7), 0.0, 0.5))
        bouncy = an.step_cost(an.step_metrics(self.make_step(0.15), 0.0, 0.5))
        self.assertGreater(bouncy, good)

    def test_sustained_oscillation_disqualified(self):
        run = [sample(i * 10, 0.5 + (0.05 if i % 4 < 2 else -0.05) * (i > 30), target=0.5 if 25 <= i < 137 else 0)
               for i in range(250)]
        m = an.step_metrics(run, 0.0, 0.5)
        self.assertTrue(m['oscillating'])
        self.assertEqual(an.step_cost(m), float('inf'))


class SpeedTests(unittest.TestCase):
    def test_back_emf_fit_recovers_ke(self):
        pts = []
        for w in (5, 10, 20, 30):
            for sign in (1, -1):
                run = [sample(i * 20, sign * w * i * 0.02, vel=sign * w, target=sign * w, uq=sign * (0.23 * w + 0.4), vlimit=12.0)
                       for i in range(150)]
                pts.append(an.steady_speed(run, sign * w))
        for p in pts:
            self.assertAlmostEqual(p['tracking'], 1.0, places=6)
            self.assertFalse(p['saturated'])
        fit = an.back_emf_fit(pts)
        self.assertAlmostEqual(fit['ke'], 0.23, places=6)
        self.assertAlmostEqual(fit['friction_v'], 0.4, places=6)
        self.assertAlmostEqual(fit['kv_rpm_per_v'], 60 / (2 * math.pi * 0.23), places=3)

    def test_saturation_flag(self):
        run = [sample(i * 20, 3 * i * 0.02, target=10, uq=5.99, vlimit=6.0) for i in range(100)]
        p = an.steady_speed(run, 10)
        self.assertTrue(p['saturated'])
        self.assertAlmostEqual(p['tracking'], 0.3, places=6)


class OtherTests(unittest.TestCase):
    def test_linearity_with_reverse_encoder(self):
        run = [sample(i * 20, -(i / 499) * 2 * math.pi + 0.01 * math.sin(i / 499 * 14 * math.pi),
                      target=(i / 499) * 2 * math.pi, enabled=0) for i in range(1, 500)]
        lin = an.linearity(run, 7)
        self.assertEqual(lin['direction'], -1)
        self.assertTrue(lin['pole_pairs_ok'])
        self.assertAlmostEqual(lin['turns_measured'], 1.0, delta=0.01)
        self.assertLess(lin['error_peak_deg'], 1.0)

    def test_tracking_and_hold(self):
        run = [sample(i * 10, 0.1 + 0.01, target=0.1, uq=2.0) for i in range(200)]
        tr = an.tracking(run)
        self.assertAlmostEqual(tr['rms_deg'], math.degrees(0.01), places=6)
        hd = an.hold_deflection(run, 0.1)
        self.assertAlmostEqual(hd['steady_deg'], math.degrees(0.01), places=6)

    def test_torque_models(self):
        self.assertAlmostEqual(an.stall_torque(12 / math.sqrt(3), 0.23, 7.6), 1.5 * 0.23 * 6.9282 / 7.6, places=4)
        self.assertAlmostEqual(an.load_torque(1000, 100), 0.980665, places=6)
        self.assertAlmostEqual(an.load_torque(1000, 100, 60), 0.4903325, places=6)


if __name__ == '__main__':
    unittest.main()
