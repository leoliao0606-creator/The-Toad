from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motor_profiles import setup_kwargs
import two_axis_test as tat


class TwoAxisPlanTests(unittest.TestCase):
    def test_axes_and_ranges_are_validated(self):
        self.assertEqual(tat.parse_axes('2,1'), [1, 2])
        for bad in ('1', '1,4', '1,1'):
            with self.subTest(axes=bad), self.assertRaises(ValueError):
                tat.parse_axes(bad)
        with self.assertRaises(ValueError):
            tat.build_phases(46, .5, 8, 1.5)

    def test_sine_starts_at_rest_and_axes_are_offset(self):
        sine = tat.build_phases(20, .5, 8, 1.5)[1]
        self.assertEqual(tat.target(sine, 0, 0), (0.0, 0.0))
        a0, _ = tat.target(sine, 2.0, 0)
        a1, _ = tat.target(sine, 2.0, 1)
        self.assertAlmostEqual(a0, 20 * math.sin(2 * math.pi), places=6)
        self.assertAlmostEqual(a1, 20 * math.sin(2 * math.pi + math.pi / 2), places=6)
        # Rate matches the numerical derivative once the ramp is over.
        d = (tat.target(sine, 2.001, 0)[0] - tat.target(sine, 1.999, 0)[0]) / .002
        self.assertAlmostEqual(tat.target(sine, 2.0, 0)[1], d, places=2)

    def test_opposite_steps_mirror_the_axes(self):
        phase = tat.build_phases(20, .5, 8, 1.5)[3]
        self.assertEqual(tat.target(phase, .1, 0)[0], 20)
        self.assertEqual(tat.target(phase, .1, 1)[0], -20)
        self.assertEqual(tat.target(phase, 1.6, 0)[0], -20)
        self.assertEqual(tat.target(phase, 4.4, 1)[0], 0)

    def test_step_metrics_settle_and_final_error(self):
        phase = {'kind': 'steps', 'segment': 1.0, 'levels': [[1, 1]], 'amplitude': 10}
        rows = [{'t': k / 50, 'target': 10, 'error': 5.0 if k < 10 else 0.2} for k in range(50)]
        step = tat.step_metrics(rows, phase)[0]
        self.assertAlmostEqual(step['settle_s'], 0.2)
        self.assertAlmostEqual(step['final_error_deg'], 0.2)
        never = [dict(r, error=3.0) for r in rows]
        self.assertIsNone(tat.step_metrics(never, phase)[0]['settle_s'])

    def test_verdict_reports_misses(self):
        results = {2: {'sine': {'rms_deg': 3.0, 'peak_deg': 5, 'samples': 10},
                       'steps_same': {'steps': [{'target_deg': 20, 'final_error_deg': .1, 'settle_s': 2.0}]}}}
        misses = tat.verdict(results)
        self.assertTrue(any('sine RMS' in m for m in misses))
        self.assertTrue(any('settle' in m for m in misses))

    def test_profiles_feed_setup_axis(self):
        gm = setup_kwargs('gm5208')
        self.assertEqual(gm['pole_pairs'], 7)
        self.assertNotIn('label', gm)
        self.assertEqual(setup_kwargs('fit1036', volts=3)['volts'], 3)
        self.assertEqual(setup_kwargs('gm5208_base')['brake'], 20)
        joint = setup_kwargs('gm5208_joint')
        self.assertEqual((joint['alignment'], joint['filter']), (6, 0.02))   # retuned 2026-12-04
        with self.assertRaises(ValueError):
            setup_kwargs('nope')


if __name__ == '__main__':
    unittest.main()
