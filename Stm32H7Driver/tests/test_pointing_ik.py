import math
import unittest

import numpy as np

from pointing_ik import Geometry, angle_between, az_el, direction, forward, roll, solve

D = math.radians
REF = [0, D(90), D(45)]   # the rig's rest pose (2026-12-04)


class PointingIkTest(unittest.TestCase):
    """The solver, on the level-ahead mount (camera level at rest, the
    2026-12-04 model): pan/tilt aims read directly as joint angles."""

    def setUp(self):
        self.g = Geometry(reference_el_deg=0)

    def test_reference_pose_is_level_ahead_and_upright(self):
        az, el = az_el(forward(self.g, REF))
        self.assertAlmostEqual(az, 0, places=9)
        self.assertAlmostEqual(el, 0, places=9)
        self.assertAlmostEqual(roll(self.g, REF), 0, places=9)

    def test_level_ahead_solves_to_reference_pose(self):
        # Rig, 2026-12-04: az/el (0, 0) should be motors (0, 90, 45).
        for start in (REF, [D(30), D(60), D(10)], [D(-20), D(110), D(70)]):
            q, residual = solve(self.g, direction(0, 0), start)
            self.assertLess(math.degrees(residual), 1e-3)
            np.testing.assert_allclose(np.degrees(q), [0, 90, 45], atol=0.05)

    def test_m3_alone_tilts_at_m2_90(self):
        # Rig, 2026-12-04: with M2 at 90 and the camera level, elevation is
        # M3 alone: no azimuth drift, no roll (a pan/tilt head).
        for q3 in (-30, 0, 15, 45, 75, 100):
            q = [0, D(90), D(q3)]
            az, el = az_el(forward(self.g, q))
            self.assertAlmostEqual(math.degrees(az), 0, places=6)
            self.assertAlmostEqual(math.degrees(el), 45 - q3, places=6)
            self.assertAlmostEqual(math.degrees(roll(self.g, q)), 0, places=6)

    def test_upright_aims_are_pan_and_tilt(self):
        for az, el in ((0, 30), (0, -30), (45, 20), (-90, 60), (120, -10)):
            q, residual = solve(self.g, direction(D(az), D(el)), REF)
            self.assertLess(math.degrees(residual), 0.05)
            np.testing.assert_allclose(np.degrees(q), [-az, 90, 45 - el], atol=0.05)

    def test_roll_setpoint(self):
        for az, el, r in ((0, 0, 20), (0, 0, -15), (30, 20, 15), (0, 50, 30), (-40, -10, -10)):
            q, residual = solve(self.g, direction(D(az), D(el)), REF, roll_target=D(r))
            self.assertLess(math.degrees(residual), 0.05)
            self.assertAlmostEqual(math.degrees(roll(self.g, q)), r, delta=0.1)
            self.assertGreater(abs(math.degrees(q[1]) - 90), 5)          # roll needs M2 off 90

    def test_unreachable_roll_goes_as_far_as_limits_allow(self):
        # Level ahead, roll -30 needs M2 ~135: stops at the 120 limit (~-21)
        # instead of not moving at all (per-joint step clipping did that).
        q, residual = solve(self.g, direction(0, 0), REF, roll_target=D(-30))
        self.assertLess(math.degrees(residual), 0.05)
        self.assertAlmostEqual(math.degrees(q[1]), 120, places=3)
        self.assertLess(math.degrees(roll(self.g, q)), -19)

    def test_measured_geometry(self):
        u1, u2, u3, b, up = self.g.frame()
        self.assertAlmostEqual(math.degrees(angle_between(u1, u2)), 45, places=6)
        self.assertAlmostEqual(math.degrees(angle_between(u1, u3)), 45, places=6)
        self.assertAlmostEqual(math.degrees(angle_between(u2, u3)), 90, places=6)
        self.assertAlmostEqual(math.degrees(angle_between(u3, b)), 90, places=6)   # forward is perpendicular to M3
        self.assertAlmostEqual(float(np.dot(b, up)), 0, places=9)

    def test_base_turns_azimuth_only(self):
        q = [D(70), D(20), D(-30)]
        a0, e0 = az_el(forward(self.g, [0, q[1], q[2]]))
        a1, e1 = az_el(forward(self.g, q))
        self.assertAlmostEqual(math.degrees(a1 - a0), 70 * self.g.signs[0], places=6)
        self.assertAlmostEqual(e1, e0, places=9)

    def test_round_trip_within_limits(self):
        rng = np.random.default_rng(0)
        for _ in range(100):
            q = [D(rng.uniform(lo, hi)) for lo, hi in self.g.limits_deg]
            target = forward(self.g, q)
            sol, residual = solve(self.g, target, REF)
            self.assertLess(math.degrees(residual), 0.05)
            self.assertLess(math.degrees(angle_between(forward(self.g, sol), target)), 0.05)

    def test_mount_stays_upright(self):
        rng = np.random.default_rng(3)
        q = np.array(REF)
        for _ in range(60):
            target = direction(D(rng.uniform(-120, 120)), D(rng.uniform(-20, 60)))
            q, residual = solve(self.g, target, q)
            self.assertLess(math.degrees(residual), 0.05)
            self.assertLess(abs(math.degrees(roll(self.g, q))), 0.5)

    def test_high_aims_are_exact_with_minimal_roll(self):
        for el, max_roll in ((45, 1), (60, 1), (75, 5), (89, 180)):
            q, residual = solve(self.g, direction(0, D(el)), REF)
            self.assertLess(math.degrees(residual), 0.05)
            self.assertLess(abs(math.degrees(roll(self.g, q))), max_roll)

    def test_free_roll_option(self):
        g = Geometry(reference_el_deg=0, level_weight=0)
        q, residual = solve(g, direction(D(40), D(20)), REF)
        self.assertLess(math.degrees(residual), 0.05)

    def test_solution_respects_limits_and_reports_unreachable(self):
        g = Geometry(reference_el_deg=0, limits_deg=((-200, 200), (80, 100), (35, 55)))
        sol, residual = solve(g, direction(0, D(-50)), REF)
        for value, (lo, hi) in zip(sol, g.limits_deg):
            self.assertGreaterEqual(math.degrees(value), lo - 1e-6)
            self.assertLessEqual(math.degrees(value), hi + 1e-6)
        self.assertGreater(math.degrees(residual), 20)

    def test_tracking_is_continuous(self):
        # 1 deg steps along a wave from -10 to 50 deg up. A fold crossing may
        # switch wrist branch once or twice (the GUI's rate limiter turns
        # that into a short swing); everything else is smooth.
        q = solve(self.g, direction(D(-150), D(20 + 30 * math.sin(D(-150)))), REF)[0]
        jumps = 0
        for az in np.arange(-150, 151, 1.0):
            new, residual = solve(self.g, direction(D(az), D(20 + 30 * math.sin(D(az)))), q)
            self.assertLess(math.degrees(residual), 0.05)
            change = math.degrees(np.max(np.abs(new - q)))
            self.assertLess(change, 12)
            jumps += change > 3
            q = new
        self.assertLessEqual(jumps, 3)

    def test_holding_a_target_does_not_jitter(self):
        # Gauss-Newton without a line search wandered several degrees from
        # one 20 ms tick to the next where the mount can't be fully upright.
        target = direction(D(46), D(41.6))
        q = solve(self.g, target, REF)[0]
        for _ in range(20):
            new = solve(self.g, target, q)[0]
            self.assertLess(math.degrees(np.max(np.abs(new - q))), 0.01)
            q = new

    def test_base_stays_inside_cable_limits(self):
        # signs[0] = -1: azimuth = -q1 at the reference pose. Base at -190
        # faces az +190 (-170); az -100 would be q1 = -260 the short way,
        # beyond the limit, so a big re-aim goes the other way round.
        q = np.array([D(-190), REF[1], REF[2]])
        sol, residual = solve(self.g, direction(D(-100), 0), q)
        self.assertLess(math.degrees(residual), 0.05)
        self.assertGreater(math.degrees(sol[0]), 90)            # went the other way round
        self.assertLessEqual(math.degrees(sol[0]), 200 + 1e-6)

    def test_tracking_past_cable_limit_stops_instead_of_unwinding(self):
        # Base near -200 facing az ~+200 (= -160); the aim creeps further.
        q = solve(self.g, direction(D(-162), 0), np.array([D(-197), REF[1], REF[2]]))[0]
        for az in np.arange(-162, -100, 1.0):
            new, residual = solve(self.g, direction(D(az), 0), q, seeds=False)   # as point_gimbal tracks
            self.assertLess(math.degrees(np.max(np.abs(new - q))), 8)   # no full turn
            q = new
        self.assertAlmostEqual(math.degrees(q[0]), -200, places=3)       # parked at the limit
        self.assertGreater(math.degrees(residual), 1)                    # and says so

    def test_lift_posture_prefers_m2_angle(self):
        g = Geometry(reference_el_deg=0, rest_deg=(0, 60, 45), level_weight=0)   # leveling uses the spare freedom otherwise
        ref = solve(Geometry(reference_el_deg=0, level_weight=0), direction(D(30), D(10)), REF)[0]
        sol, residual = solve(g, direction(D(30), D(10)), [0, D(60), D(45)])
        self.assertLess(math.degrees(residual), 0.05)
        self.assertLess(abs(math.degrees(sol[1]) - 60), abs(math.degrees(ref[1]) - 60))

    def test_load_ignores_retired_keys(self):
        import json, os, tempfile
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'g.json')
            data = {**Geometry(signs=(1, -1, 1)).__dict__, 'home_elev_deg': 45, 'depth': 1,
                    'phi_deg': 90, 'cone_deg': 45}
            with open(path, 'w') as f:
                json.dump(data, f)
            g = Geometry.load(path, facing=-1)
        self.assertEqual((g.signs, g.facing), ((1, -1, 1), -1))

    def test_sign_flip_mirrors_joint(self):
        g = Geometry(reference_el_deg=0, signs=(-1, 1, -1), reference_deg=(0, 90, -45))   # same arm, M3 counted the other way
        a = forward(self.g, [D(10), D(50), D(30)])
        b = forward(g, [D(10), D(50), D(-30)])
        self.assertLess(angle_between(a, b), 1e-6)



class CameraDownTest(unittest.TestCase):
    """The rig since the camera went on (2026-12-07): at rest (0, 90, 45) it
    looks straight down, the top of the image toward azimuth 0."""

    def setUp(self):
        self.g = Geometry()

    def test_default_mount_looks_down_at_rest(self):
        self.assertEqual(self.g.reference_el_deg, -90)
        az, el = az_el(forward(self.g, REF))
        self.assertEqual(az, 0.0)                      # defined as 0 at the pole
        self.assertAlmostEqual(math.degrees(el), -90, places=6)

    def test_straight_down_solves_to_rest(self):
        for start in (REF, [D(30), D(60), D(10)], [D(-20), D(110), D(70)]):
            q, residual = solve(self.g, direction(0, D(-90)), start)
            self.assertLess(math.degrees(residual), 1e-3)
            self.assertAlmostEqual(math.degrees(angle_between(forward(self.g, q), forward(self.g, REF))), 0, places=3)
        q, _ = solve(self.g, direction(0, D(-90)), REF)
        np.testing.assert_allclose(np.degrees(q), [0, 90, 45], atol=0.05)

    def test_lowering_m3_raises_the_camera_toward_azimuth_0(self):
        # M2 at 90 lays M3's axis horizontal: M3 alone tilts the camera
        # through the vertical plane of azimuth 0, without roll.
        for q3 in (35, 15, 0, -45, -75):
            az, el = az_el(forward(self.g, [0, D(90), D(q3)]))
            self.assertAlmostEqual(math.degrees(az), 0, places=6)
            self.assertAlmostEqual(math.degrees(el), -45 - q3, places=6)
            self.assertAlmostEqual(math.degrees(roll(self.g, [0, D(90), D(q3)])), 0, places=6)

    def test_pan_tilt_from_looking_down(self):
        for az, el in ((0, 0), (0, -45), (45, -60), (-90, -20), (120, 10)):
            q, residual = solve(self.g, direction(D(az), D(el)), REF)
            self.assertLess(math.degrees(residual), 0.05)
            np.testing.assert_allclose(np.degrees(q), [-az, 90, -45 - el], atol=0.05)

    def test_round_trip_within_limits(self):
        rng = np.random.default_rng(1)
        for _ in range(60):
            q = [D(rng.uniform(lo, hi)) for lo, hi in self.g.limits_deg]
            target = forward(self.g, q)
            sol, residual = solve(self.g, target, REF)
            self.assertLess(math.degrees(residual), 0.05)

    def test_level_mount_is_the_old_model(self):
        # reference_el_deg=0 reproduces the 2026-12-04 level-ahead model.
        g = Geometry(reference_el_deg=0)
        az, el = az_el(forward(g, REF))
        self.assertAlmostEqual(az, 0, places=9)
        self.assertAlmostEqual(el, 0, places=9)


if __name__ == '__main__':
    unittest.main()
