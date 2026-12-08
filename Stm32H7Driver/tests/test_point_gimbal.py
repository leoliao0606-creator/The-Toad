import math
import time
import unittest

import numpy as np

from point_gimbal import MOTION, Controller, Pointer, SimGimbal, chase
from pointing_ik import Geometry, angle_between, direction, forward

D = math.radians


class ChaseTest(unittest.TestCase):
    def test_reaches_goal_without_overshoot_or_limit_breaks(self):
        s, v, dt, vmax, amax = 0.0, 0.0, 0.02, 3.0, 15.0
        peak_v = 0.0
        for _ in range(500):
            prev_v = v
            s, v = chase(s, v, 2.0, vmax, amax, dt)
            self.assertLessEqual(s, 2.0 + 1e-9)
            # One step of amax*dt, or 1.5 on the arrival step (the speed
            # trails the discrete stopping curve by up to one step).
            allowed = amax * dt * (1.5 if s == 2.0 else 1.0)
            self.assertLessEqual(abs(v - prev_v), allowed + 1e-9)
            peak_v = max(peak_v, abs(v))
        self.assertEqual((s, v), (2.0, 0.0))
        self.assertLessEqual(peak_v, vmax + 1e-9)


class PointerTest(unittest.TestCase):
    def test_setpoints_converge_on_ik_goal(self):
        p = Pointer(Geometry())
        p.aim(D(90), D(30))
        for _ in range(300):
            sp, _ = p.step(0.02)
        self.assertLess(angle_between(forward(p.geom, sp), direction(D(90), D(30))), D(0.1))

    def test_joint_speeds_stay_within_limits(self):
        p = Pointer(Geometry())
        prev = np.zeros(3)
        p.aim(D(-170), D(60))   # a big flick
        for _ in range(200):
            sp, _ = p.step(0.02)
            for i, (vmax, _) in enumerate(MOTION):
                self.assertLessEqual(abs(sp[i] - prev[i]) / 0.02, vmax + 1e-6)
            prev = sp


    def test_joint_test_pose_then_aim_again(self):
        p = Pointer(Geometry())
        p.hold_joints([0, D(90), D(45)])         # rest pose
        for _ in range(400):
            sp, _ = p.step(0.02)
        self.assertLess(np.max(np.abs(sp - [0, D(90), D(45)])), 1e-6)
        self.assertAlmostEqual(p.target[2], -1, places=6)         # shown looking straight down
        p.aim(0, D(20))                                           # back to pointing
        for _ in range(400):
            sp, _ = p.step(0.02)
        self.assertLess(angle_between(forward(p.geom, sp), direction(0, D(20))), D(0.1))

    def test_test_pose_is_clipped_to_limits(self):
        p = Pointer(Geometry())
        p.hold_joints([0, D(170), 0])
        self.assertAlmostEqual(p.joints[1], D(Geometry().limits_deg[1][1]))

    def test_reversing_a_motor_mirrors_its_command_only(self):
        p = Pointer(Geometry())
        p.hold_joints([0, D(90), D(-45)])
        for _ in range(400):
            before, _ = p.step(0.02)
        target, goal = p.target.copy(), p.goal.copy()
        p.geom = Geometry(polarity=(1, 1, -1))                    # reverse M3
        prev = before
        for _ in range(400):
            sp, _ = p.step(0.02)
            self.assertLessEqual(abs(sp[2] - prev[2]) / 0.02, MOTION[2][0] + 1e-6)   # glides over
            prev = sp
        np.testing.assert_allclose(sp, [0, D(90), D(45)], atol=1e-6)   # M3 is now sent +45
        np.testing.assert_allclose(p.goal, goal)                        # model pose unchanged
        np.testing.assert_allclose(p.target, target)                    # prediction unchanged

    def test_reversed_motor_still_points_at_target(self):
        g = Geometry(polarity=(-1, 1, -1))
        p = Pointer(g)
        p.aim(D(30), D(10))
        for _ in range(400):
            sp, _ = p.step(0.02)
        model = np.array(g.polarity) * sp                         # what the encoders would read, as model angles
        self.assertLess(angle_between(forward(g, model), direction(D(30), D(10))), D(0.1))


    def test_drag_past_cable_limit_never_swings_round(self):
        # Drag right along the horizon to the map's edge and hold there: the
        # base parks at its limit; no joint setpoint ever makes a big move.
        p = Pointer(Geometry())
        p.aim(0, 0)
        prev = None
        for k in range(900):
            az = max(-180.0, -3.0 * k * 0.02 * 20)          # 60 deg/s, then hold at -180
            p.aim(D(az), D(-50))
            sp, _ = p.step(0.02)
            if prev is not None:
                for i, (vmax, _) in enumerate(MOTION):
                    self.assertLessEqual(abs(sp[i] - prev[i]) / 0.02, vmax + 1e-6)
            prev = sp
        self.assertLess(np.max(np.abs(np.degrees(p.goal - p.prev_goal))), 1e-6)   # settled, not hunting
        self.assertLessEqual(abs(math.degrees(p.goal[0])), 200 + 1e-6)

    def test_aim_is_smoothed_and_joints_stay_in_step(self):
        p = Pointer(Geometry())
        p.aim(0, 0)
        for _ in range(200):
            p.step(0.02)
        p.aim(D(40), D(25))                                   # a sudden jump of the mouse
        worst = 0.0
        for _ in range(300):
            sp, _ = p.step(0.02)
            worst = max(worst, angle_between(forward(p.geom, sp), forward(p.geom, p.goal)))
        self.assertLess(angle_between(forward(p.geom, sp), direction(D(40), D(25))), D(0.1))
        self.assertLess(math.degrees(worst), 3)               # the path, not just the end, is right

    def test_follows_a_moving_goal_without_hunting(self):
        # chase with the goal's speed: once caught up it rides along exactly.
        s, v = 0.0, 0.0
        for k in range(300):
            goal = 0.5 * math.sin(k * 0.02)
            goal_v = 0.5 * math.cos(k * 0.02)
            s, v = chase(s, v, goal, 3.0, 15.0, 0.02, goal_v)
        self.assertAlmostEqual(s, goal, places=9)


class ControllerSimTest(unittest.TestCase):
    def test_points_then_lands_and_releases(self):
        sim = SimGimbal()
        ctrl = Controller(sim, Pointer(Geometry()), lambda g: None)
        ctrl.start()
        ctrl.aim(D(45), D(20))
        deadline = time.time() + 5
        while time.time() < deadline:
            snap = ctrl.snapshot()
            if angle_between(forward(Geometry(), snap['measured']), direction(D(45), D(20))) < D(1):
                break
            time.sleep(0.05)
        else:
            self.fail('simulated gimbal never reached the target')
        ctrl.quit.set()
        ctrl.join(timeout=8)
        snap = ctrl.snapshot()
        self.assertEqual(snap['state'], 'done')
        self.assertLess(np.max(np.abs(snap['measured'])), D(1.0))

    def test_counterweighted_start_holds_and_lands_at_90(self):
        # 2026-12-04: M2 rests on its counterweight at 90. The rig reads
        # (0, 90, 0) at connect, holds it until the first aim and lands there.
        start = np.array([0, D(90), 0])
        sim = SimGimbal(start)
        ctrl = Controller(sim, Pointer(Geometry(), start_deg=(0, 90, 0)), lambda g: None)
        ctrl.start()
        time.sleep(0.3)
        np.testing.assert_allclose(ctrl.snapshot()['set'], start, atol=1e-9)   # no lurch at enable
        ctrl.aim(0, D(20))
        time.sleep(1.5)
        ctrl.quit.set()
        ctrl.join(timeout=8)
        snap = ctrl.snapshot()
        self.assertEqual(snap['state'], 'done')
        self.assertLess(np.max(np.abs(snap['measured'] - start)), D(1.0))



class OpenPointingTest(unittest.TestCase):
    def test_headless_api_aims_and_lands(self):
        from gimbal_pointing import open_pointing
        with open_pointing(dry_run=True, geometry=None) as ctrl:
            ctrl.aim(D(30), D(10))
            deadline = time.time() + 5
            while angle_between(forward(Geometry(), ctrl.snapshot()['measured']), direction(D(30), D(10))) > D(1):
                self.assertLess(time.time(), deadline, 'never reached the aim')
                time.sleep(0.05)
        snap = ctrl.snapshot()
        self.assertEqual(snap['state'], 'done')
        np.testing.assert_allclose(snap['measured'], [0, D(90), D(45)], atol=D(1))


if __name__ == '__main__':
    unittest.main()
