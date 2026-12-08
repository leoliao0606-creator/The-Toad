"""Headless pointing for the three-axis gimbal: az/el in, smooth joint motion out.

The controlling computer's high-level API. A Controller thread owns a
GimbalDriver: it sets the rig up, enables it, runs a 50 Hz loop (aim
smoothing -> inverse kinematics -> rate-limited joint setpoints -> TARGETS)
with fault and tracking-error guards, and glides back to the rest pose
before releasing the motors.

    from gimbal_pointing import open_pointing
    import math
    ctrl = open_pointing('COM5')                  # set up, enable, start the loop
    ctrl.aim(math.radians(30), math.radians(-60)) # azimuth, elevation (rad)
    print(ctrl.snapshot()['measured'])            # joint angles from the encoders
    ctrl.close()                                  # glide home, release, ESTOP

Angles are radians at the API. At the rest pose, joints (0, 90, 45) deg,
the camera looks straight down: el -90 (Geometry.reference_el_deg), with
the top of the image toward az 0, the direction it faces once tilted up.
Level ahead is az 0 / el 0. point_gimbal.py is the mouse GUI on top of this.
"""
import math
import os
import threading
import time

import numpy as np

from dataclasses import asdict

from pointing_ik import Geometry, az_el, direction, forward, roll, solve

D, DEG = math.radians, math.degrees
GEOMETRY_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pointing_geometry.json')
LOOP_S = 0.02
ERROR_STOP = D(25)
# Per-joint setpoint limits (rad/s, rad/s^2): the joint chases its IK goal on
# a braking curve, so a fast flick of the mouse can't slam the arm.
MOTION = ((3.0, 15.0), (1.5, 8.0), (4.0, 30.0))
# The mouse aim is smoothed on the map before the IK sees it: a critically
# damped follower (rad/s natural frequency) with speed and acceleration caps
# in az/el degrees. Mouse jitter and flicks then reach the joints as smooth,
# coordinated moves instead of per-joint lurches.
# Tuned on simulated drags (2026-12-04): gentler settings keep the joints
# in step (M2's 8 rad/s^2 is the bottleneck) at the cost of some lag.
AIM_OMEGA = 8.0
AIM_SPEED = 100.0      # deg/s on the map
AIM_ACCEL = 300.0      # deg/s^2
# While the aim is moving, the IK stays on its wrist branch (continuous
# joints, maybe a little short of an edge aim) unless another branch is
# within BRANCH_JUMP. Once the aim settles it may reconfigure to reach, by
# up to SETTLED_JUMP per joint; past that the aim shows OUT OF REACH rather
# than the arm swinging round by surprise.
BRANCH_JUMP = math.radians(10)
SETTLED_JUMP = math.radians(60)
SETTLED_DEG_S = 2.0
ROLL_SPEED = 60.0      # deg/s: how fast the roll setpoint follows the slider
ROLL_RANGE = 45.0      # slider range, deg (reachable roll depends on the aim)
EL_RANGE = (-90.0, 90.0)   # the camera rests looking straight down
NAMES = ('M1 base', 'M2', 'M3')


def chase(s, v, goal, vmax, amax, dt, goal_v=0.0):
    """Advance setpoint s (velocity v) toward a goal moving at goal_v, with
    speed/accel limits.

    The setpoint closes the gap on a braking curve relative to the goal and
    then rides along at the goal's speed. Without goal_v a moving goal was
    "reached" every tick, the speed snapped to zero and built up again: the
    setpoint's acceleration flipped sign almost every 20 ms.
    """
    h = amax * dt
    goal_v = max(-vmax, min(vmax, goal_v))
    err = goal - s
    # Locked on: if landing exactly on the goal this tick is within the
    # speed and acceleration limits, do it. A smooth goal is then followed
    # exactly, with no hunting around it.
    need = err / dt
    if abs(need) <= vmax and abs(need - v) <= h and abs(goal_v - need) <= h:
        return goal, need
    # Fastest closing speed that can still stop exactly on the goal in whole
    # steps of amax*dt (the discrete braking curve), so arrival is gentle.
    stop = h * (math.sqrt(0.25 + 2 * abs(err) / (h * dt)) - 0.5)
    want = max(-vmax, min(vmax, goal_v + math.copysign(stop, err)))
    v += max(-h, min(h, want - v))
    step = v * dt
    # A still goal: never pass it (the braking curve lands within a step).
    # A moving goal: no snap, which jerked the setpoint by up to 7x the
    # acceleration limit; the braking curve and lock-on settle it smoothly.
    if goal_v == 0 and abs(step) >= abs(err) and step * err > 0:
        return goal, 0.0
    return s + step, v


def smooth_aim(pos, vel, raw, dt, scale=1.0):
    """One step of the critically damped aim follower (degrees, per axis)."""
    w = AIM_OMEGA * math.sqrt(scale)
    acc = np.clip(w * w * (raw - pos) - 2 * w * vel, -AIM_ACCEL * scale, AIM_ACCEL * scale)
    vel = np.clip(vel + acc * dt, -AIM_SPEED * scale, AIM_SPEED * scale)
    return pos + vel * dt, vel


class Pointer:
    """Target direction -> IK goal -> rate-limited motor setpoints.

    The mouse aim (`aim_raw`, az/el degrees) is smoothed on the map
    (`aim_pos`), and the IK points at the smoothed direction (`target`).
    goal and joints are model joint angles; set and vel are motor commands
    (geom.polarity * model angle), rate-limited in motor space so flipping
    a polarity glides the motor over instead of jumping. hold_joints()
    switches to a fixed model pose (test poses, landing) until the next aim().
    """

    def __init__(self, geom, speed=1.0, start_deg=(0, 0, 0)):
        self.geom = geom
        self.start = np.array([D(x) for x in start_deg])   # motor angles at connect = home
        self.speed = speed
        self.motion = [(v * speed, a * speed) for v, a in MOTION]
        self.goal = np.zeros(3)
        self.prev_goal = None
        self.residual = 0.0
        self.set = self.start.copy()
        self.vel = np.zeros(3)
        self.joints = self.home()   # fixed joint goal (radians) or None to point; start holding home
        self.target = forward(geom, self.joints)
        self.aim_raw = self.aim_pos = np.array([DEG(a) for a in az_el(self.target)])
        self.aim_vel = np.zeros(2)
        self.roll_raw = self.roll_now = 0.0   # roll setpoint (slider) and its rate-limited value, deg

    def home(self):
        """The start pose in model joint angles."""
        return self.polarity() * self.start

    def set_roll(self, deg):
        self.roll_raw = max(-ROLL_RANGE, min(ROLL_RANGE, float(deg)))

    @property
    def aim_target(self):
        """The direction the user asked for (before smoothing)."""
        return direction(D(self.aim_raw[0]), D(self.aim_raw[1]))

    def aim(self, az, el):
        if self.joints is not None:
            # Leaving a held pose: the smoothed aim starts where the arm points
            # now; the IK starts from the rest pose, so pointing begins on the
            # reference pose's branch of the wrist.
            here = self.polarity() * self.set
            self.aim_pos = np.array([DEG(a) for a in az_el(forward(self.geom, here))])
            self.aim_vel = np.zeros(2)
            self.goal = np.array([D(r) for r in self.geom.rest_deg])
        self.joints = None
        self.aim_raw = np.array([DEG(az), DEG(el)])

    def hold_joints(self, q):
        lo = [D(l) for l, _ in self.geom.limits_deg]
        hi = [D(h) for _, h in self.geom.limits_deg]
        self.joints = np.clip(np.array(q, float), lo, hi)

    def step(self, dt):
        if self.joints is not None:
            self.goal, self.residual = self.joints.copy(), 0.0
            self.target = forward(self.geom, self.goal)
            self.aim_raw = self.aim_pos = np.array([DEG(a) for a in az_el(self.target)])
        else:
            self.aim_pos, self.aim_vel = smooth_aim(self.aim_pos, self.aim_vel, self.aim_raw, dt, self.speed)
            step = ROLL_SPEED * self.speed * dt
            self.roll_now += max(-step, min(step, self.roll_raw - self.roll_now))
            self.target = direction(D(self.aim_pos[0]), D(self.aim_pos[1]))
            self.goal, self.residual = self.solve_tracking()
        motor_goal = self.polarity() * self.goal
        # The goal's own speed, so the setpoints ride along instead of
        # catching up in lurches. A jump (test pose, polarity flip, wrist
        # branch change) is a step, not a speed.
        goal_v = np.zeros(3) if self.prev_goal is None else (motor_goal - self.prev_goal) / dt
        self.prev_goal = motor_goal
        for i, (vmax, amax) in enumerate(self.motion):
            gv = goal_v[i] if abs(goal_v[i]) <= 1.5 * vmax else 0.0
            self.set[i], self.vel[i] = chase(self.set[i], self.vel[i], motor_goal[i], vmax, amax, dt, gv)
        return self.set.copy(), self.vel.copy()

    def solve_tracking(self):
        tol = D(0.05)
        roll_t = D(self.roll_now)
        local = solve(self.geom, self.target, self.goal, seeds=False, roll_target=roll_t)
        self.ticks = getattr(self, 'ticks', 0) + 1
        settled = (np.linalg.norm(self.aim_vel) < SETTLED_DEG_S
                   and np.linalg.norm(self.aim_raw - self.aim_pos) < 0.5 and self.roll_now == self.roll_raw)
        # The multi-start search is costly: run it when settled, else every 10th tick.
        if local[1] <= tol or not (settled or self.ticks % 10 == 0):
            return local
        best = solve(self.geom, self.target, self.goal, roll_target=roll_t)
        jump = np.max(np.abs(best[0] - self.goal))
        if best[1] < local[1] - D(0.5) and (jump <= BRANCH_JUMP or (settled and jump <= SETTLED_JUMP)):
            return best
        return local

    def polarity(self):
        return np.array(self.geom.polarity, float)


class SimGimbal:
    """Stand-in for GimbalDriver: each joint lags its target by ~60 ms."""

    def __init__(self, start=(0, 0, 0)):
        self.q = np.array(start, float); self.t = time.perf_counter(); self.goal = self.q.copy()

    def targets(self, a, b, c, rates=None):
        self.goal = np.array([a, b, c])

    def positions(self):
        now = time.perf_counter()
        self.q += (self.goal - self.q) * min(1.0, (now - self.t) / 0.06)
        self.t = now
        return [dict(position=float(p), velocity=0.0, enabled=True, fault='NONE') for p in self.q]

    def enable(self, axis): pass
    def disable(self, axis): pass
    def command(self, line, expected=None): pass
    def estop(self): pass
    def close(self): pass


class Controller(threading.Thread):
    """Owns the gimbal: setup, the 50 Hz loop, guards and the landing."""

    LOG_HEADER = ('t_s,dt_s,tick_ms,aim_az,aim_el,smooth_az,smooth_el,goal1,goal2,goal3,'
                  'set1,set2,set3,rate1,rate2,rate3,pos1,pos2,pos3,residual_deg,holding')

    def __init__(self, gimbal, pointer, setup, log_path=None):
        super().__init__(daemon=True)
        self.g, self.p, self.setup = gimbal, pointer, setup
        self.log_path, self.rows = log_path, []
        self.t0 = time.perf_counter()
        self.lock = threading.Lock()
        self.measured = np.zeros(3)
        self.state = 'starting'      # starting, running, landing, done, stopped
        self.message = 'Loading calibration...'
        self.quit = threading.Event()
        self.rate_hz = 0.0

    def aim(self, az, el):
        with self.lock:
            if self.state != 'landing':
                self.p.aim(az, el)

    def hold_joints(self, q):
        with self.lock:
            if self.state != 'landing':
                self.p.hold_joints(q)

    def set_roll(self, deg):
        with self.lock:
            self.p.set_roll(deg)

    def set_geometry(self, geom):
        """Swap the geometry live: a new motor polarity glides that motor to
        the mirrored command."""
        with self.lock:
            self.p.geom = geom

    def snapshot(self):
        """measured and set are motor angles; model is the measured pose in
        model joint angles (what the kinematics use)."""
        with self.lock:
            return dict(target=self.p.aim_target, goal=self.p.goal.copy(), set=self.p.set.copy(),
                        measured=self.measured.copy(), model=self.p.polarity() * self.measured,
                        residual=self.p.residual, geom=self.p.geom, roll_set=self.p.roll_now,
                        holding=self.p.joints is not None,
                        state=self.state, message=self.message, rate=self.rate_hz)

    def run(self):
        try:
            self.setup(self.g)
            for axis in (1, 2, 3):
                self.g.enable(axis)
            with self.lock:
                self.state, self.message = 'running', 'Running: aim() to steer.'
            self.loop()
            self.land()
            with self.lock:
                self.state, self.message = 'done', 'Released. Close the window.'
        except Exception as exc:          # fault, guard or link error: stop everything
            try:
                self.g.estop()
            except Exception:
                pass
            with self.lock:
                self.state, self.message = 'stopped', f'STOPPED: {exc}'
            print(f'STOPPED: {exc}', flush=True)
        finally:
            self.write_log()

    def write_log(self):
        """Per-tick CSV (angles in degrees) for finding where motion went wrong."""
        if not self.log_path or not self.rows:
            return
        os.makedirs(os.path.dirname(self.log_path) or '.', exist_ok=True)
        with open(self.log_path, 'w') as f:
            f.write(self.LOG_HEADER + '\n')
            f.writelines(','.join(f'{v:.4f}' for v in row) + '\n' for row in self.rows)
        print(f'Log: {self.log_path} ({len(self.rows)} ticks)', flush=True)

    def tick(self, dt, streamed):
        now = time.perf_counter()
        if now - streamed > 30:     # steady telemetry avoids Windows USB stalls
            self.g.command('STREAM 1 50 35000', expected='OK STREAM 1'); streamed = now
        with self.lock:
            sp, rates = self.p.step(dt)
            p = self.p
            row = [now - self.t0, dt, 0.0, *p.aim_raw, *p.aim_pos, *np.degrees(p.goal), *np.degrees(sp),
                   *np.degrees(rates)]
            extra = [DEG(p.residual), float(p.joints is not None)]
        self.g.targets(*sp, rates=list(rates))
        fb = self.g.positions()
        q = np.array([f['position'] for f in fb])
        if self.log_path:
            row[2] = (time.perf_counter() - now) * 1e3
            self.rows.append(row + list(np.degrees(q)) + extra)
        for i, f in enumerate(fb):
            if f['fault'] != 'NONE' or not f['enabled']:
                raise RuntimeError(f'axis {i + 1} stopped: {f["fault"]}')
            if abs(q[i] - sp[i]) > ERROR_STOP:
                raise RuntimeError(f'axis {i + 1} tracking error {DEG(q[i] - sp[i]):+.0f} deg')
        with self.lock:
            self.measured = q
        return streamed

    def loop(self):
        last = time.perf_counter(); streamed = -99.0; count, window = 0, last
        while not self.quit.is_set():
            now = time.perf_counter()
            streamed = self.tick(min(now - last, 0.05), streamed); last = now
            count += 1
            if now - window >= 1.0:
                self.rate_hz, count, window = count / (now - window), 0, now
            time.sleep(max(0.0, LOOP_S - (time.perf_counter() - now)))

    def land(self):
        with self.lock:
            self.state, self.message = 'landing', 'Gliding home...'
            self.p.hold_joints(self.p.home())
        last = time.perf_counter(); streamed = -99.0
        while (np.max(np.abs(self.measured - self.p.start)) > D(1.0)
               or np.max(np.abs(self.p.set - self.p.start)) > 1e-4):
            now = time.perf_counter()
            streamed = self.tick(min(now - last, 0.05), streamed); last = now
            time.sleep(LOOP_S)
        for _ in range(15):
            self.tick(LOOP_S, streamed); time.sleep(LOOP_S)
        self.g.disable(3); self.g.disable(2); self.g.disable(1)


    def wait_running(self, timeout=15.0):
        """Block until setup finished and the loop runs; raise if it stopped."""
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            with self.lock:
                state, message = self.state, self.message
            if state == 'running':
                return
            if state in ('stopped', 'done'):
                raise RuntimeError(message)
            time.sleep(0.05)
        raise TimeoutError('gimbal setup did not finish')

    def close(self, timeout=8.0):
        """Glide back to the rest pose, release the motors, ESTOP and close the port."""
        self.quit.set()
        if self.is_alive():
            self.join(timeout=timeout)
        try:
            self.g.estop()
        except Exception:
            pass
        self.g.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def open_pointing(port='COM5', geometry=GEOMETRY_FILE, start_deg=None, speed=1.0,
                  log_path=None, dry_run=False, camera_el_deg=None):
    """Connect to the rig, set it up at its rest pose, enable it and start
    the pointing loop. Returns the running Controller (also a context
    manager); call close() to land and release.

    geometry: pointing_geometry.json path (None or missing = defaults).
    start_deg: what the axes read at connect (default AXIS_HOME_DEG, 0/90/45).
    speed: scales the joint speed/accel limits (0 < speed <= 1.5).
    dry_run: a simulated gimbal instead of the serial port.
    camera_el_deg: the camera's elevation at the rest pose (default from the
    geometry: -90, straight down).
    """
    from motor_profiles import AXIS_HOME_DEG
    if not 0 < speed <= 1.5:
        raise ValueError('speed must be in (0, 1.5]')
    geom = Geometry.load(geometry) if geometry and os.path.exists(geometry) else Geometry()
    if camera_el_deg is not None:
        geom = Geometry(**{**asdict(geom), 'reference_el_deg': float(camera_el_deg)})
    start = tuple(float(AXIS_HOME_DEG[a]) for a in (1, 2, 3)) if start_deg is None else tuple(start_deg)
    if dry_run:
        gimbal, setup = SimGimbal([math.radians(x) for x in start]), (lambda g: None)
    else:
        from stm32h7_driver import GimbalDriver
        gimbal = GimbalDriver(port)
        setup = lambda g: g.setup_rig(home=[math.radians(x) for x in start])
    ctrl = Controller(gimbal, Pointer(geom, speed, start), setup, log_path)
    ctrl.start()
    try:
        ctrl.wait_running()
    except BaseException:
        ctrl.close()
        raise
    return ctrl
