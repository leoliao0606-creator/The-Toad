"""Two-axis object tracking with the three-axis Teensy arm (firmware 18+) for the Nano live loop.

The camera rests looking straight down (Stm32H7Driver/RUNBOOK.md), so the pan-only planner
(gimbal_bridge.py) and its one-axis link (gimbal_link.py) do not fit this rig: turning the base
only rotates the picture. Here every frame goes

    pixel (u, v) at exposure t_e = t_c - capture_lead
      -> camera ray r (photo calibration K, distortion; image_rotation_deg / image_mirror)
      -> world direction d = R(q(t_e)) r, with q(t_e) the encoder joint angles at the exposure
      -> rest-plane point p = (d . x0, d . y0) / (d . z0)   (the rest camera's normalised image plane)
      -> constant-velocity Kalman of p (gimbal_bridge.BaseKalman per axis, restarted together)
      -> prediction over horizon = (t_now - t_c) + capture_lead + predict_extra, decaying rate
      -> play band (keep the goal still for a still target), clamp to cone_deg around the rest pose
      -> ArmPointer: critically damped follower with velocity feed-forward on the plane
      -> tracking IK (pointing_ik.solve, align_base=False, no level term, base pulled to rest)
      -> gimbal_pointing's rate-limited joint setpoints -> TARGETS at 50 Hz

Because d removes the camera's own motion, the filter sees the target's motion only (the
"base-frame" idea of gimbal_bridge.BaseKalman, in two dimensions). p is gnomonic about the rest
boresight: it has no singularity near straight down (az/el has one there), and a ball rolling on
the floor below moves in a straight line in it.

Modes (realtime.py --arm): dry-run (simulated arm, no serial port; the camera does not move, so
the frame's camera pose is the rest pose; the preview shows where the arm would point),
observe (reads the real joint angles with every axis disabled and ESTOP latched: move the
camera by hand over a still object and the mapping check says whether the image orientation is
right), serial (the motors are enabled at the first fresh target and track).

Run a closed-loop simulation (synthetic camera, target and arm lag) without any hardware:

    python3 arm_tracking.py --sim circle            # also: still, line, step, figure8
    python3 arm_tracking.py --sim still --sim-mirror  # a mirrored camera: the check must stop it
"""
import argparse
from collections import Counter, deque
import glob
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np

HERE = Path(__file__).resolve().parent
# The driver modules sit beside this file on the Nano (scripts/sync_nano.sh) and in
# Stm32H7Driver/ in the repository.
for _candidate in (HERE, HERE.parent.parent / 'Stm32H7Driver'):
    if (_candidate / 'gimbal_pointing.py').exists() and str(_candidate) not in sys.path:
        sys.path.insert(0, str(_candidate))
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from dataclasses import asdict  # noqa: E402  (Python 3.6 on the Nano: the bundle's dataclasses.py backport)

import gimbal_pointing  # noqa: E402
from gimbal_pointing import Controller, Pointer, SimGimbal, chase  # noqa: E402
import pointing_ik  # noqa: E402
from pointing_ik import Geometry, az_el, body_rotation, forward, up_home  # noqa: E402
from gimbal_bridge import BaseKalman  # noqa: E402

D, DEG = math.radians, math.degrees
MODES = ('dry-run', 'observe', 'serial')
LOST_ACTIONS = ('hold', 'rest')
CAMERA_POSES = ('measured', 'rest')
CHECK_MODES = ('stop', 'warn', 'off')
POINT_SOURCES = ('raw', 'filtered')
CAPTURE_TIMES = ('host', 'driver')
# Velocity handed to the aim follower with each goal: current = the filtered target rate (the goal
# then moves on at the target's speed between frames, no steady lag); decayed = the rate predicted
# at the goal time (rate*exp(-h/tau), about 0.4 of it on the Nano), steadier but lagging.
FEED_FORWARD = ('current', 'decayed')
IK_ITERATIONS = 4
# The pose the arm tracks around and holds while it has no target. The arm still connects at its
# balance point (0, 90, 45 deg: camera straight down), glides to the neutral after enabling and back
# to the balance point before releasing. level = camera horizontal, M3 at -45 (RUNBOOK: level ahead).
NEUTRALS = ('level', 'down')
NEUTRAL_DEG = {'level': (0., 90., -45.), 'down': (0., 90., 45.)}
FORMULA = {
    'ray': 'r = mount * normalise(undistort(u, v), 1)',
    'world': 'd = R_camera(q(t_e)) r,  t_e = t_c - capture_lead',
    'plane': 'p = (d.x0, d.y0) / (d.z0), x0 y0 z0 = rest camera axes',
    'predict': 'p_now = k_p + k_v*tau*(1 - exp(-h/tau)), h = (t_now - t_c) + capture_lead + predict_extra',
    'follow': "a = w^2 (p_goal - p) + 2w (v_goal - v), |a| <= follow_accel, |v| <= follow_speed",
}


def _finite(value):
    return (not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value))


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _angle(a, b):
    return math.acos(max(-1., min(1., float(np.dot(_unit(a), _unit(b))))))


class ArmConfig(object):
    """Validated tracking settings. Angles in degrees at the interface, radians inside."""

    def __init__(self, cone_deg=20., capture_time='driver', capture_lead_s=.085, predict_extra_s=.04,
                 max_horizon_s=.5, kalman_sigma_deg=.4, kalman_accel=1., kalman_tau_s=.15, kalman_min_updates=5,
                 kalman_stop_sigma=3., kalman_reset_s=.5, max_target_rate_deg_s=120., play_deg=.6,
                 play_speed_deg_s=3., follow_omega=10., follow_speed_deg_s=90., follow_accel_deg_s2=400.,
                 coast_s=.12, lost_s=.3, lost_hold_s=3., lost_action='hold', idle_action='hold',
                 image_rotation_deg=0., image_mirror=False, camera_pose='measured', base_weight=.05,
                 speed=1., check='stop', supply_v=None, point='raw', geometry_path=None, feed_forward='current',
                 ray_scale=1., neutral='level', m3_speed=1.):
        if neutral not in NEUTRALS:
            raise ValueError('neutral must be level or down')
        self.neutral = neutral
        self.m3_speed = float(m3_speed)   # extra scale on M3's speed/acceleration limits (friction on the rig)
        if not 0 < self.m3_speed <= 1.:
            raise ValueError('m3_speed must be in (0, 1]')
        self.cone_deg = float(cone_deg)
        if not 0 < self.cone_deg <= (60 if neutral == 'level' else 30):
            raise ValueError('cone_deg must be in (0, 60] around level (0, 30] around straight down, where M2 '
                             'meets its 120 deg limit near 22 deg sideways')
        if capture_time not in CAPTURE_TIMES:
            raise ValueError('capture_time must be host or driver')
        self.capture_time = capture_time
        self.capture_lead_s, self.predict_extra_s = float(capture_lead_s), float(predict_extra_s)
        self.max_horizon_s = float(max_horizon_s)
        if not (0 <= self.capture_lead_s <= .3 and 0 <= self.predict_extra_s <= .3 and 0 < self.max_horizon_s <= 1.):
            raise ValueError('capture lead and extra prediction must be 0-0.3 s, the horizon cap 0-1 s')
        self.kalman_sigma_deg, self.kalman_accel = float(kalman_sigma_deg), float(kalman_accel)
        self.kalman_tau_s, self.kalman_min_updates = float(kalman_tau_s), int(kalman_min_updates)
        self.kalman_stop_sigma, self.kalman_reset_s = float(kalman_stop_sigma), float(kalman_reset_s)
        if self.kalman_sigma_deg <= 0 or self.kalman_accel <= 0 or self.kalman_tau_s <= 0:
            raise ValueError('Kalman sigma, acceleration and tau must be positive')
        self.max_target_rate_deg_s = float(max_target_rate_deg_s)
        self.play_deg, self.play_speed_deg_s = float(play_deg), float(play_speed_deg_s)
        self.follow_omega = float(follow_omega)
        self.follow_speed_deg_s, self.follow_accel_deg_s2 = float(follow_speed_deg_s), float(follow_accel_deg_s2)
        if not (0 < self.follow_omega <= 40 and 0 < self.follow_speed_deg_s <= 200 and 0 < self.follow_accel_deg_s2 <= 2000):
            raise ValueError('follower: omega 0-40 rad/s, speed 0-200 deg/s, acceleration 0-2000 deg/s^2')
        self.coast_s, self.lost_s, self.lost_hold_s = float(coast_s), float(lost_s), float(lost_hold_s)
        if lost_action not in LOST_ACTIONS or idle_action not in LOST_ACTIONS:
            raise ValueError('lost_action and idle_action must be hold or rest')
        self.lost_action, self.idle_action = lost_action, idle_action
        self.image_rotation_deg, self.image_mirror = float(image_rotation_deg) % 360., bool(image_mirror)
        if camera_pose not in CAMERA_POSES:
            raise ValueError('camera_pose must be measured or rest')
        self.camera_pose = camera_pose
        self.base_weight = float(base_weight)
        self.speed = float(speed)
        if not 0 < self.speed <= 1.5:
            raise ValueError('speed must be in (0, 1.5]')
        if check not in CHECK_MODES:
            raise ValueError('check must be stop, warn or off')
        self.check = check
        self.supply_v = None if supply_v is None else float(supply_v)
        if self.supply_v is not None and not 5 <= self.supply_v <= 30:
            raise ValueError('supply_v must be the real motor supply, 5-30 V')
        if point not in POINT_SOURCES:
            raise ValueError('point must be raw or filtered')
        self.point = point
        self.geometry_path = geometry_path
        if feed_forward not in FEED_FORWARD:
            raise ValueError('feed_forward must be current or decayed')
        self.feed_forward = feed_forward
        self.ray_scale = float(ray_scale)
        if not .5 <= self.ray_scale <= 1.5:
            raise ValueError('ray_scale must be 0.5-1.5')

    @property
    def cone_tan(self):
        return math.tan(D(self.cone_deg))

    def as_dict(self):
        return {k: v for k, v in sorted(vars(self).items())}


# --- geometry -------------------------------------------------------------------------------------

class CameraModel(object):
    """Pixel <-> ray in the arm's camera frame (x right, y down, z forward = boresight).

    mount turns the picture's own axes into the model's: image_rotation_deg about the optical
    axis, after a left-right flip if image_mirror. The mapping check reports the values to use.
    """

    def __init__(self, K, distortion, width, height, rotation_deg=0., mirror=False, ray_scale=1.):
        import cv2
        self.ray_scale = float(ray_scale)  # true angle tangent / calibrated one (the pan rig measured 0.80 at 720p)
        self.cv2 = cv2
        self.K = np.asarray(K, float).reshape(3, 3)
        self.distortion = np.asarray(distortion, float).reshape(-1)
        self.width, self.height = int(width), int(height)
        c, s = math.cos(D(rotation_deg)), math.sin(D(rotation_deg))
        turn = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        flip = np.diag([-1. if mirror else 1., 1., 1.])
        self.mount = turn @ flip

    @classmethod
    def from_calibration(cls, calibration, rotation_deg=0., mirror=False, ray_scale=1.):
        return cls(calibration.K, calibration.distortion, calibration.width, calibration.height, rotation_deg, mirror,
                   ray_scale)

    def ray(self, u, v):
        point = self.cv2.undistortPoints(np.array([[[float(u), float(v)]]]), self.K, self.distortion).reshape(2)
        return self.mount @ _unit([point[0] * self.ray_scale, point[1] * self.ray_scale, 1.])

    def pixel(self, ray, margin=.5):
        """Pixel of a model-frame ray, or None behind the camera or beyond margin*size outside the image."""
        r = self.mount.T @ np.asarray(ray, float)
        if r[2] <= 1e-3:
            return None
        x, y = r[0] / r[2] / self.ray_scale, r[1] / r[2] / self.ray_scale
        if self.distortion.any():
            pixels = self.cv2.projectPoints(np.array([[[x, y, 1.]]]), np.zeros(3), np.zeros(3), self.K,
                                            self.distortion)[0].reshape(2)
            u, v = float(pixels[0]), float(pixels[1])
        else:
            u, v = self.K[0, 0] * x + self.K[0, 2], self.K[1, 1] * y + self.K[1, 2]
        if not (-margin * self.width <= u <= (1 + margin) * self.width
                and -margin * self.height <= v <= (1 + margin) * self.height):
            return None
        return [u, v]


def tracking_geometry(path=None, base_weight=.05, heading_hold=True):
    """The rig's kinematic model with the roll term off and the base pulled to rest.

    Near straight down "upright" is undefined: pointing_ik's level term then turns the base
    toward the target azimuth (a pan/tilt head), which spins the base by up to 180 deg when a
    target crosses under the camera. Without it, and with the base held near rest, M2 and M3
    tilt the camera both ways and the picture keeps its orientation.
    """
    geom = Geometry.load(path) if path and os.path.exists(path) else Geometry()
    if not heading_hold:
        return geom   # around level the stock upright pan/tilt solution is the right one
    values = asdict(geom)
    weights = list(values['rest_weights'])
    weights[0] = float(base_weight)
    values.update(level_weight=0., rest_weights=tuple(weights))
    return Geometry(**values)


def camera_rotation(geom, q_model):
    """Columns: the camera's x (image right), y (image down), z (boresight) in the world frame."""
    r = body_rotation(geom, q_model)
    b = r @ geom.boresight_home()
    y = -(r @ up_home(geom))
    return np.column_stack([np.cross(y, b), y, b])


class RestPlane(object):
    """Gnomonic coordinates about the rest boresight, along the rest picture's axes."""

    def __init__(self, geom, q_rest_model):
        self.R0 = camera_rotation(geom, np.asarray(q_rest_model, float))

    def to_plane(self, direction):
        local = self.R0.T @ np.asarray(direction, float)
        if local[2] <= .05:
            return None  # more than ~87 deg from the rest boresight
        return local[:2] / local[2]

    def to_direction(self, p):
        return self.R0 @ _unit([p[0], p[1], 1.])

    @staticmethod
    def off_rest_deg(p):
        return DEG(math.atan(math.hypot(p[0], p[1])))


def clamp_cone(p, limit):
    norm = math.hypot(p[0], p[1])
    if norm <= limit:
        return np.asarray(p, float), False
    return np.asarray(p, float) * (limit / norm), True


# --- joint history and filters --------------------------------------------------------------------

class JointHistory(object):
    """Timestamped model joint angles; linear interpolation, short hold past the newest sample."""

    def __init__(self, max_samples=600, max_extrapolate_s=.1, max_gap_s=.25):
        self.samples = deque(maxlen=max_samples)
        self.max_extrapolate_s, self.max_gap_s = max_extrapolate_s, max_gap_s
        self.lock = threading.Lock()

    def add(self, time_s, q):
        with self.lock:
            if self.samples and time_s <= self.samples[-1][0]:
                return
            self.samples.append((float(time_s), np.array(q, float)))

    def at(self, time_s):
        with self.lock:
            samples = list(self.samples)
        if not samples or time_s < samples[0][0]:
            return None
        if time_s >= samples[-1][0]:
            return samples[-1][1].copy() if time_s - samples[-1][0] <= self.max_extrapolate_s else None
        low, high = 0, len(samples) - 1
        while high - low > 1:
            middle = (low + high) // 2
            if samples[middle][0] <= time_s:
                low = middle
            else:
                high = middle
        (t0, q0), (t1, q1) = samples[low], samples[high]
        if t1 - t0 > self.max_gap_s:
            return None
        return q0 + (time_s - t0) / (t1 - t0) * (q1 - q0)

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None


class PlaneKalman(object):
    """Two BaseKalman filters (x, y of the rest plane) that restart together."""

    def __init__(self, config):
        kwargs = dict(tau_s=config.kalman_tau_s, sigma_rad=D(config.kalman_sigma_deg), accel=config.kalman_accel,
                      reset_s=config.kalman_reset_s, stop_sigma=config.kalman_stop_sigma,
                      min_updates=config.kalman_min_updates)
        self.axes = (BaseKalman(**kwargs), BaseKalman(**kwargs))

    def reset(self):
        for axis in self.axes:
            axis.reset()

    def update(self, time_s, p):
        results = [axis.update(time_s, float(value)) for axis, value in zip(self.axes, p)]
        reasons = [info['reset'] for _, _, info in results]
        if any(reasons) and not all(reasons):
            # One axis restarted (gap or innovation gate): restart the other from its measurement too.
            for axis, value, (_, _, info) in zip(self.axes, p, results):
                if not info['reset']:
                    axis._restart(time_s, float(value), 'partner')
        reason = next((r for r in reasons if r), None)
        return (np.array([a.angle for a in self.axes]), np.array([a.rate for a in self.axes]),
                {'reset': reason, 'updates': min(a.updates for a in self.axes),
                 'stop_cut': any(info.get('stop_cut') for _, _, info in results)})

    def predict(self, horizon_s, max_rate):
        values = [axis.predict(horizon_s) for axis in self.axes]
        p = np.array([v[0] for v in values])
        v = np.array([v[1] for v in values])
        speed = float(np.linalg.norm(v))
        if speed > max_rate:
            # Limit the speed as a vector, and the extrapolated distance with it.
            base = np.array([a.angle for a in self.axes])
            scale = max_rate / speed
            p, v = base + (p - base) * scale, v * scale
        return p, v

    @property
    def rate_trusted(self):
        return all(a.rate_trusted for a in self.axes)


class MappingCheck(object):
    """Is the picture turned or mirrored against the arm model? Needs camera motion and a still target.

    For each candidate mount correction M (rotation about the optical axis, optionally mirrored)
    the world directions d_t = R_t M r_t of a still target collapse to one point when M is right
    and spread with the camera's own motion when it is wrong. The candidate with the smallest
    spread wins; it must beat the configured mapping clearly before the verdict is "mismatch".
    """

    def __init__(self, window_s=4., min_motion_deg=4., step_deg=10., min_samples=20, every_s=.5,
                 identity_tolerance_deg=25., mismatch_ratio=.35, min_spread_deg=1.5):
        self.window_s, self.min_motion = window_s, D(min_motion_deg)
        self.min_samples, self.every_s = min_samples, every_s
        self.identity_tolerance_deg, self.mismatch_ratio = identity_tolerance_deg, mismatch_ratio
        self.min_spread = D(min_spread_deg)
        self.samples = deque()
        self.last_eval = None
        self.result = {'verdict': 'unclear', 'reason': 'no samples'}
        self.candidates = []
        for mirror in (False, True):
            for k in range(int(round(360. / step_deg))):
                angle = k * step_deg
                c, s = math.cos(D(angle)), math.sin(D(angle))
                m = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]) @ np.diag([-1. if mirror else 1., 1., 1.])
                self.candidates.append((angle, mirror, m))

    def reset(self):
        self.samples.clear()

    def add(self, time_s, rotation, ray):
        self.samples.append((time_s, rotation, np.asarray(ray, float)))
        while self.samples and time_s - self.samples[0][0] > self.window_s:
            self.samples.popleft()
        if self.last_eval is None or time_s - self.last_eval >= self.every_s:
            self.last_eval = time_s
            self.result = self.evaluate()
        return self.result

    def evaluate(self):
        if len(self.samples) < self.min_samples:
            return {'verdict': 'unclear', 'reason': 'few samples', 'samples': len(self.samples)}
        rotations = np.array([s[1] for s in self.samples])          # (n, 3, 3)
        rays = np.array([s[2] for s in self.samples])               # (n, 3)
        boresights = rotations[:, :, 2]
        mean_b = _unit(boresights.mean(axis=0))
        motion = max(_angle(b, mean_b) for b in boresights)
        if motion < self.min_motion:
            return {'verdict': 'unclear', 'reason': 'camera moved too little', 'camera_motion_deg': DEG(motion),
                    'samples': len(rays)}
        spreads = []
        for angle, mirror, m in self.candidates:
            d = np.einsum('nij,nj->ni', rotations, rays @ m.T)
            spreads.append((float(np.mean(np.linalg.norm(d - d.mean(axis=0), axis=1))), angle, mirror))
        identity = spreads[0][0]
        best = min(spreads)
        offset = ((best[1] + 180.) % 360.) - 180.
        near_identity = not best[2] and abs(offset) <= self.identity_tolerance_deg
        if near_identity:
            verdict = 'ok'
        elif identity > self.min_spread and best[0] < self.mismatch_ratio * identity:
            verdict = 'mismatch'
        else:
            verdict = 'unclear'
        return {'verdict': verdict, 'rotation_deg': offset, 'mirrored': best[2], 'spread_deg': DEG(best[0]),
                'identity_spread_deg': DEG(identity), 'camera_motion_deg': DEG(motion), 'samples': len(rays)}


# --- pointer and controller -----------------------------------------------------------------------

class ArmPointer(Pointer):
    """gimbal_pointing.Pointer steered on the rest plane instead of az/el.

    aim_plane(p, v, t) sets a goal point and its velocity (rest-plane units per second); between
    frames the goal moves on at that velocity for coast_s. A critically damped follower with
    velocity feed-forward (zero lag for a steady target speed) and speed/acceleration caps
    smooths it; the tracking IK and the parent's rate-limited joint chase do the rest.
    """

    def __init__(self, geom, plane, config, start_deg, clock=time.monotonic):
        super(ArmPointer, self).__init__(geom, config.speed, start_deg)
        self.plane, self.cfg, self.clock = plane, config, clock
        self.goal_p = None
        self.neutral = self.home()
        self.align_base = config.neutral == 'level'
        vmax, amax = self.motion[2]
        self.motion[2] = (vmax * config.m3_speed, amax * config.m3_speed)
        self.follow_p = np.zeros(2)
        self.follow_v = np.zeros(2)
        self.limited = False

    def aim_plane(self, p, v, time_s):
        if self.joints is not None:
            here = self.polarity() * self.set
            start = self.plane.to_plane(forward(self.geom, here))
            self.follow_p = np.zeros(2) if start is None else start
            self.follow_v = np.zeros(2)
            self.goal = here.copy()  # warm start from where the arm is, not from rest
        self.joints = None
        self.goal_p = (np.array(p, float), np.array(v, float), float(time_s))

    def follow(self, dt):
        p, v, t = self.goal_p
        age = self.clock() - t
        if age <= self.cfg.coast_s:
            target, target_v = p + v * max(age, 0.), v
        else:
            target, target_v = p + v * self.cfg.coast_s, np.zeros(2)
        target, _ = clamp_cone(target, self.cfg.cone_tan)
        w = self.cfg.follow_omega
        accel = w * w * (target - self.follow_p) + 2. * w * (target_v - self.follow_v)
        cap = D(self.cfg.follow_accel_deg_s2) * self.speed
        size = float(np.linalg.norm(accel))
        if size > cap:
            accel *= cap / size
        self.follow_v = self.follow_v + accel * dt
        vmax = D(self.cfg.follow_speed_deg_s) * self.speed
        size = float(np.linalg.norm(self.follow_v))
        if size > vmax:
            self.follow_v *= vmax / size
        self.follow_p, self.limited = clamp_cone(self.follow_p + self.follow_v * dt, self.cfg.cone_tan)
        if self.limited:
            self.follow_v = np.zeros(2)

    def step(self, dt):
        if self.joints is not None or self.goal_p is None:
            if self.joints is None:
                self.joints = self.home()
            self.goal, self.residual = self.joints.copy(), 0.
            self.target = forward(self.geom, self.goal)
        else:
            self.follow(dt)
            self.target = self.plane.to_direction(self.follow_p)
            # Warm-started from the last tick's solution a few Gauss-Newton steps suffice; the full 40
            # cost 25 ms per tick on the Nano's A57, more than the 20 ms loop.
            self.goal, self.residual = pointing_ik._solve_from(self.geom, _unit(self.target), self.goal,
                                                               iterations=IK_ITERATIONS, unwind=False,
                                                               align_base=self.align_base)
        self.aim_raw = self.aim_pos = np.array([DEG(a) for a in az_el(self.target)])
        motor_goal = self.polarity() * self.goal
        goal_v = np.zeros(3) if self.prev_goal is None else (motor_goal - self.prev_goal) / dt
        self.prev_goal = motor_goal
        for i, (vmax, amax) in enumerate(self.motion):
            gv = goal_v[i] if abs(goal_v[i]) <= 1.5 * vmax else 0.
            self.set[i], self.vel[i] = chase(self.set[i], self.vel[i], motor_goal[i], vmax, amax, dt, gv)
        return self.set.copy(), self.vel.copy()


class ArmController(Controller):
    """gimbal_pointing.Controller with deferred enabling, a monotonic joint history and observe mode.

    After setup the axes stay disabled; positions are polled into the history. arm() enables
    the three axes (each holds where it is: the rest pose) and starts the 50 Hz pointing loop.
    observe never arms. close() lands at the rest pose only if the axes were enabled.
    """

    def __init__(self, gimbal, pointer, setup, log_path=None, observe=False, clock=time.monotonic):
        super(ArmController, self).__init__(gimbal, pointer, setup, log_path)
        self.history = JointHistory()
        self.observe, self.clock = observe, clock
        self.armed = threading.Event()
        self.ready = threading.Event()
        self.enabled = False
        self.ticks = 0

    # The bridge's controller interface (also implemented by SteppedArm for simulations).
    def arm(self):
        if not self.observe:
            self.armed.set()

    def aim_plane(self, p, v, time_s):
        with self.lock:
            if self.state == 'running':
                self.p.aim_plane(p, v, time_s)

    def hold_here(self):
        with self.lock:
            if self.state == 'running':
                self.p.hold_joints(self.p.polarity() * self.p.set)

    def rest(self):
        self.hold_joints(self.p.neutral)

    def status(self):
        with self.lock:
            return self.state, self.message

    def measured_model(self):
        with self.lock:
            return self.p.polarity() * self.measured

    def pointer_state(self):
        with self.lock:
            return {'follow_p': self.p.follow_p.copy(), 'holding': self.p.joints is not None,
                    'residual_deg': DEG(self.p.residual), 'limited': self.p.limited,
                    'goal_deg': np.degrees(self.p.goal).tolist(), 'set_deg': np.degrees(self.p.set).tolist()}

    def _record(self, started, finished, feedback):
        q = np.array([f['position'] for f in feedback])
        self.history.add((started + finished) / 2., self.p.polarity() * q)
        return q

    def poll(self):
        started = self.clock()
        feedback = self.g.positions()
        q = self._record(started, self.clock(), feedback)
        with self.lock:
            self.measured = q
        return feedback

    def tick(self, dt, streamed):
        now = time.perf_counter()
        if now - streamed > 30:
            self.g.command('STREAM 1 50 35000', expected='OK STREAM 1')
            streamed = now
        with self.lock:
            sp, rates = self.p.step(dt)
            p = self.p
            row = [now - self.t0, dt, 0., p.aim_raw[0], p.aim_raw[1], p.aim_pos[0], p.aim_pos[1]]
            row += list(np.degrees(p.goal)) + list(np.degrees(sp)) + list(np.degrees(rates))
            extra = [DEG(p.residual), float(p.joints is not None)]
        self.g.targets(*sp, rates=list(rates))
        started = self.clock()
        feedback = self.g.positions()
        q = self._record(started, self.clock(), feedback)
        self.ticks += 1
        if self.log_path:
            row[2] = (time.perf_counter() - now) * 1e3
            self.rows.append(row + list(np.degrees(q)) + extra)
        for i, f in enumerate(feedback):
            if f['fault'] != 'NONE' or not f['enabled']:
                raise RuntimeError('axis {} stopped: {}'.format(i + 1, f['fault']))
            if abs(q[i] - sp[i]) > gimbal_pointing.ERROR_STOP:
                raise RuntimeError('axis {} tracking error {:+.0f} deg'.format(i + 1, DEG(q[i] - sp[i])))
        with self.lock:
            self.measured = q
        return streamed

    def run(self):
        try:
            self.setup(self.g)
            with self.lock:
                self.state = 'ready'
                self.message = ('Observing: axes disabled, ESTOP latched' if self.observe
                                else 'Ready: motors enable at the first fresh target')
            self.ready.set()
            while not self.quit.is_set() and not self.armed.is_set():
                self.poll()
                self.quit.wait(.02)
            if self.quit.is_set():
                with self.lock:
                    self.state, self.message = 'done', 'Closed before the motors were enabled'
                return
            for axis in (1, 2, 3):
                self.g.enable(axis)
            self.enabled = True
            with self.lock:
                self.p.hold_joints(self.p.neutral)   # glide from the balance point to the neutral pose
                self.state, self.message = 'running', 'Tracking'
            self.loop()
            self.land()
            with self.lock:
                self.state, self.message = 'done', 'Landed at rest and released'
        except Exception as exc:
            try:
                self.g.estop()
            except Exception:
                pass
            with self.lock:
                self.state, self.message = 'stopped', 'STOPPED: {}'.format(exc)
            print('Arm STOPPED: {}'.format(exc), flush=True)
        finally:
            self.ready.set()
            self.write_log()


class SteppedArm(object):
    """Deterministic stand-in for ArmController in simulations: steps on a simulated clock.

    The joints follow their setpoints with a first-order lag (lag_s, as SimGimbal) plus an
    optional encoder report delay; nothing runs in a thread.
    """

    def __init__(self, pointer, lag_s=.06, clock=None):
        self.p = pointer
        self.lag_s = lag_s
        self.history = JointHistory()
        self.q_motor = pointer.set.copy()
        self.state, self.message = 'ready', 'Simulated arm'
        self.enabled = False
        self.ticks = 0

    def arm(self):
        if self.state == 'ready':
            self.state, self.message, self.enabled = 'running', 'Tracking (simulated)', True

    def aim_plane(self, p, v, time_s):
        if self.state == 'running':
            self.p.aim_plane(p, v, time_s)

    def hold_here(self):
        if self.state == 'running':
            self.p.hold_joints(self.p.polarity() * self.p.set)

    def rest(self):
        self.p.hold_joints(self.p.neutral)

    def status(self):
        return self.state, self.message

    def measured_model(self):
        return self.p.polarity() * self.q_motor

    def pointer_state(self):
        return {'follow_p': self.p.follow_p.copy(), 'holding': self.p.joints is not None,
                'residual_deg': DEG(self.p.residual), 'limited': self.p.limited,
                'goal_deg': np.degrees(self.p.goal).tolist(), 'set_deg': np.degrees(self.p.set).tolist()}

    def advance(self, time_s, dt):
        if self.state == 'running':
            sp, _ = self.p.step(dt)
            self.q_motor = self.q_motor + (sp - self.q_motor) * min(1., dt / self.lag_s)
            self.ticks += 1
        self.history.add(time_s, self.p.polarity() * self.q_motor)

    def close(self):
        self.state = 'done'


# --- the per-frame bridge -------------------------------------------------------------------------

def _round(values, places=5):
    if values is None:
        return None
    return [round(float(v), places) for v in values]


class ArmBridge(object):
    """realtime.py's per-frame interface: update(row, now) -> the row's 'arm' decision."""

    def __init__(self, config, mode, controller, plane, camera_provider, rest_model, clock=time.monotonic,
                 echo=None, port=None, setup_info=None):
        if mode not in MODES:
            raise ValueError('mode must be one of ' + ', '.join(MODES))
        self.cfg, self.mode, self.ctrl, self.plane = config, mode, controller, plane
        self.camera_provider, self.clock, self.echo = camera_provider, clock, echo
        self.rest_model = np.asarray(rest_model, float)
        self.rest_rotation = camera_rotation(controller.p.geom, self.rest_model)
        self.port, self.setup_info = port, setup_info or {}
        self.kalman = PlaneKalman(config)
        self.check = MappingCheck()
        self.camera = None
        self.last_valid_s = None
        self.last_goal = None     # (p, v) last handed to the pointer
        self.lost_since = None
        self.idle = False
        self.check_failed = None
        self.counts = Counter()
        self.errors_deg = []
        self.started = False
        self.last_echo_s = None

    @property
    def metadata(self):
        return {'mode': self.mode, 'port': self.port, 'config': self.cfg.as_dict(), 'formula': FORMULA,
                'setup': self.setup_info, 'module': 'arm_tracking',
                'geometry': {k: (list(v) if isinstance(v, tuple) else v) for k, v in asdict(self.ctrl.p.geom).items()},
                'motion_possible': self.mode == 'serial'}

    def start(self, wait_for_target=False):
        if not self.started and hasattr(self.ctrl, 'start'):
            self.ctrl.start()
        if not wait_for_target and self.cfg.neutral == 'level' and self.mode in ('serial', 'dry-run'):
            self.ctrl.arm()   # the camera must turn level before it can see a target in front
        self.started = True

    def close(self):
        if hasattr(self.ctrl, 'close'):
            self.ctrl.close()

    def _camera(self):
        if self.camera is None:
            calibration = self.camera_provider()
            if calibration is None:
                return None
            self.camera = CameraModel.from_calibration(calibration, self.cfg.image_rotation_deg, self.cfg.image_mirror,
                                                       self.cfg.ray_scale)
        return self.camera

    def _frame_rotation(self, exposure_s):
        if self.cfg.camera_pose == 'rest':
            return self.rest_rotation, self.rest_model
        q = self.ctrl.history.at(exposure_s)
        if q is None:
            return None, None
        return camera_rotation(self.ctrl.p.geom, q), q

    def _read(self, row, now_s):
        """(reason, values): reason None means the row carries a usable observation."""
        if row.get('fresh') is False:
            return 'stale_frame', {}
        selected = row.get('selected')
        if not selected:
            return 'no_target', {}
        if self.cfg.point == 'filtered':
            motion = row.get('motion') or {}
            if motion.get('status') != 'observed' or motion.get('estimate_timestamp_ms') != row.get('timestamp_ms'):
                return 'motion_unavailable', {}
            point = motion.get('filtered_center_px')
        else:
            point = selected.get('center_px')
        if not isinstance(point, (list, tuple)) or len(point) != 2 or not all(_finite(v) for v in point):
            return 'invalid_point', {}
        capture = row.get('capture_driver_monotonic_s' if self.cfg.capture_time == 'driver' else 'capture_monotonic_s')
        if not _finite(capture):
            return 'driver_timestamp_missing' if self.cfg.capture_time == 'driver' else 'capture_time_missing', {}
        horizon = (now_s - capture) + self.cfg.capture_lead_s + self.cfg.predict_extra_s
        values = {'point_px': [float(point[0]), float(point[1])], 'capture_s': capture,
                  'exposure_s': capture - self.cfg.capture_lead_s, 'horizon_s': horizon}
        if now_s < capture:
            return 'clock_order', values
        if horizon > self.cfg.max_horizon_s:
            return 'prediction_horizon_exceeded', values
        return None, values

    def _overlay(self, camera, rotation, aim_direction=None):
        """Pixels (in this frame) of the arm's measured boresight and of the planned aim."""
        def project(direction):
            if direction is None or camera is None or rotation is None:
                return None
            pixel = camera.pixel(rotation.T @ direction)
            return None if pixel is None else [round(pixel[0], 1), round(pixel[1], 1)]
        boresight = forward(self.ctrl.p.geom, self.ctrl.measured_model())
        return {'boresight_px': project(boresight), 'aim_px': project(aim_direction)}

    def _hold_or_rest(self, action):
        if action == 'rest':
            self.ctrl.rest()
        else:
            self.ctrl.hold_here()

    def _decision(self, state, now_s, reason=None, **extra):
        ctrl_state, message = self.ctrl.status()
        decision = {'state': state, 'reason': reason, 'controller': ctrl_state, 'message': message,
                    'mode': self.mode, 'monotonic_s': now_s, 'enabled': bool(getattr(self.ctrl, 'enabled', False)),
                    'mapping': self.check.result if self.mode != 'dry-run' else None}
        if self.check_failed:
            decision['check_failed'] = self.check_failed
        decision.update(extra)
        self.counts[state] += 1
        if self.echo is not None and (self.last_echo_s is None or now_s - self.last_echo_s >= 1.):
            self.last_echo_s = now_s
            self.echo(decision)
        return decision

    def _lost(self, now_s, reason):
        """No usable observation this frame: freeze, then hold or go to rest."""
        if self.lost_since is None:
            self.lost_since = now_s
        lost_for = now_s - self.lost_since
        state = 'searching'
        if self.last_goal is not None and lost_for >= self.cfg.lost_s:
            p, _ = self.last_goal
            self.ctrl.aim_plane(p, np.zeros(2), now_s)   # stop where the prediction ran out
            self.last_goal = None
            self.kalman.reset()
            state = 'holding'
        elif self.last_goal is None and lost_for >= self.cfg.lost_s:
            state = 'holding'
        if lost_for >= self.cfg.lost_hold_s and self.cfg.lost_action == 'rest':
            self.ctrl.rest()
            state = 'resting'
        return state

    def tick(self, now_s):
        """Between frames: the same loss handling, so a stalled camera still freezes the aim."""
        if self.last_valid_s is not None and now_s - self.last_valid_s >= self.cfg.lost_s:
            self._lost(now_s, 'no_frames')

    def update(self, row, now_s, target_ok=True, idle=False):
        """One frame. target_ok False: the touch picker is searching (or choosing); idle True: cleared."""
        ctrl_state, message = self.ctrl.status()
        if ctrl_state == 'stopped':
            return self._decision('stopped', now_s, 'controller_stopped')
        if self.check_failed:
            return self._decision('check_failed', now_s, 'mapping_check')
        camera = self._camera()
        if camera is None:
            return self._decision('waiting', now_s, 'no_calibration')
        if idle and not self.idle:
            self._hold_or_rest(self.cfg.idle_action)
            self.kalman.reset()
            self.check.reset()
            self.last_goal = None
            self.last_valid_s = None
            self.lost_since = None
        self.idle = idle
        if idle:
            return self._decision('idle', now_s, 'no_selection')
        reason, values = self._read(row, now_s) if target_ok else ('touch_searching', {})
        rotation, q_frame = (None, None)
        if reason is None:
            rotation, q_frame = self._frame_rotation(values['exposure_s'])
            if rotation is None:
                reason = 'no_joint_history'
        if reason is not None:
            state = self._lost(now_s, reason) if self.last_valid_s is not None else 'waiting'
            frame_rotation = rotation if rotation is not None else self._frame_rotation(now_s)[0]
            return self._decision(state, now_s, reason, overlay=self._overlay(camera, frame_rotation))
        ray = camera.ray(*values['point_px'])
        direction = rotation @ ray
        p_measured = self.plane.to_plane(direction)
        if p_measured is None:
            return self._decision('waiting', now_s, 'behind_rest_plane')
        if self.mode != 'dry-run' and self.cfg.camera_pose == 'measured':
            result = self.check.add(values['exposure_s'], rotation, ray)
            # Passive only: with a moving target the camera's catch-up looks like a turned picture
            # (simulated circle, 2026-12-07), so it reports and never stops on its own.
            if False:
                self.check_failed = dict(result, suggestion=self.suggestion(result))
                self.ctrl.rest()
                return self._decision('check_failed', now_s, 'mapping_check')
        p_filtered, v_filtered, info = self.kalman.update(values['exposure_s'], p_measured)
        p_now, v_now = self.kalman.predict(values['horizon_s'], D(self.cfg.max_target_rate_deg_s))
        p_goal, out_of_cone = clamp_cone(p_now, self.cfg.cone_tan)
        held = False
        if self.last_goal is not None:
            p_last, _ = self.last_goal
            if (math.hypot(*(p_goal - p_last)) < D(self.cfg.play_deg)
                    and float(np.linalg.norm(v_now)) < D(self.cfg.play_speed_deg_s)):
                p_goal, held = p_last, True
        if out_of_cone or held:
            v_goal = np.zeros(2)
        elif self.cfg.feed_forward == 'current' and self.kalman.rate_trusted:
            v_goal = v_filtered
            speed = float(np.linalg.norm(v_goal))
            if speed > D(self.cfg.max_target_rate_deg_s):
                v_goal = v_goal * (D(self.cfg.max_target_rate_deg_s) / speed)
        else:
            v_goal = v_now
        if not self.ctrl.enabled and self.mode in ('serial', 'dry-run'):
            self.ctrl.arm()
        self.ctrl.aim_plane(p_goal, v_goal, now_s)
        self.last_goal = (p_goal, v_goal)
        self.last_valid_s, self.lost_since = now_s, None
        boresight_now = forward(self.ctrl.p.geom, self.ctrl.measured_model())
        target_now = self.plane.to_direction(p_now)
        error_deg = DEG(_angle(boresight_now, target_now))
        if ctrl_state == 'running':
            self.errors_deg.append(error_deg)
        state = 'tracking' if ctrl_state == 'running' else ('observing' if self.mode == 'observe' else 'arming')
        return self._decision(
            state, now_s, None,
            plane_measured=_round(p_measured), plane_filtered=_round(p_filtered), plane_goal=_round(p_goal),
            rate_deg_s=_round(np.degrees(v_now), 2), horizon_s=round(values['horizon_s'], 4),
            exposure_s=values['exposure_s'], point_px=values['point_px'],
            target_off_rest_deg=round(RestPlane.off_rest_deg(p_now), 2), out_of_cone=out_of_cone, play_hold=held,
            error_deg=round(error_deg, 3), kalman=info, joints_frame_deg=_round(np.degrees(q_frame), 3),
            pointer=self._pointer_state(), overlay=self._overlay(camera, rotation, self.plane.to_direction(p_goal)))

    def _pointer_state(self):
        state = self.ctrl.pointer_state()
        state['follow_p'] = _round(state['follow_p'])
        state['goal_deg'] = _round(state['goal_deg'], 3)
        state['set_deg'] = _round(state['set_deg'], 3)
        return state

    def suggestion(self, result):
        rotation = (self.cfg.image_rotation_deg + result.get('rotation_deg', 0.)) % 360.
        mirror = self.cfg.image_mirror != bool(result.get('mirrored'))
        return 'TOAD_ARM_IMAGE_ROTATION={:g} TOAD_ARM_IMAGE_MIRROR={}'.format(round(rotation / 10.) * 10., int(mirror))

    def summary(self):
        errors = sorted(self.errors_deg)
        def pct(q):
            return None if not errors else round(errors[min(len(errors) - 1, int(q * len(errors)))], 3)
        state, message = self.ctrl.status()
        return {'mode': self.mode, 'states': dict(self.counts), 'controller': state, 'message': message,
                'error_deg': {'median': pct(.5), 'p90': pct(.9), 'max': pct(1.) if errors else None,
                              'frames': len(errors)},
                'mapping': self.check.result if self.mode != 'dry-run' else None,
                'check_failed': self.check_failed, 'ticks': getattr(self.ctrl, 'ticks', None)}


def echo_decision(decision):
    if decision['state'] == 'tracking':
        text = 'Arm {mode}: tracking, {err:.2f} deg off, target {off:.1f} deg from rest{cone}'.format(
            mode=decision['mode'], err=decision['error_deg'], off=decision['target_off_rest_deg'],
            cone=' (cone limit)' if decision['out_of_cone'] else '')
    else:
        text = 'Arm {}: {} ({}; {})'.format(decision['mode'], decision['state'], decision['reason'], decision['message'])
    mapping = decision.get('mapping') or {}
    if mapping.get('verdict') in ('ok', 'mismatch'):
        text += ' | mapping {} (turned {:+.0f} deg{}, camera moved {:.1f} deg)'.format(
            mapping['verdict'], mapping['rotation_deg'], ', mirrored' if mapping['mirrored'] else '',
            mapping['camera_motion_deg'])
    print(text, flush=True)


# --- opening the rig ------------------------------------------------------------------------------

BALANCE_TOLERANCE_DEG = 5.


class ArmLinkError(RuntimeError):
    """The board could not be prepared safely."""


def _check_start_pose(now_deg, home_deg):
    """Keep the camera-down joint pose, but allow the base's starting yaw to vary."""
    offsets = [now - home for now, home in zip(now_deg, home_deg)]
    if max(abs(offset) for offset in offsets[1:]) > BALANCE_TOLERANCE_DEG:
        raise ArmLinkError('The arm is not at its camera-down pose: joints read {} deg, expected {} '
                           '(off by {} on M2/M3). Move M2 to its counterweight and the camera straight down; '
                           'the current base yaw will be adopted as the new zero.'.format(
                               [round(n, 1) for n in now_deg], list(home_deg),
                               [round(o, 1) for o in offsets[1:]]))


def find_port(port='auto'):
    """Explicit path, else the Teensy's USB serial port."""
    if port != 'auto':
        if not Path(port).exists():
            raise ArmLinkError('Serial port does not exist: ' + port)
        return port
    for pattern in ('/dev/serial/by-id/*Teensy*', '/dev/serial/by-id/*teensy*', '/dev/serial/by-id/*16C0*'):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    found = sorted(glob.glob('/dev/ttyACM*'))
    if len(found) == 1:
        return found[0]
    raise ArmLinkError('No unique Teensy serial port; pass --arm-port (found: {}). Is the Teensy USB cable in?'
                       .format(found or 'none'))


def connect_driver(port, attempts=3, pause_s=.6):
    """GimbalDriver on a fresh port: retry the first ERR, then drop late replies to the opening ESTOP.

    On the Nano a just-closed session's ESTOP answer (EVENT FAULT n ESTOP) can arrive in the next
    session after its OK ESTOP, and the first command then fails on it.
    """
    from queue import Empty
    from stm32h7_driver import DriverError, GimbalDriver
    for attempt in range(attempts):
        try:
            driver = GimbalDriver(port)
        except DriverError:
            if attempt + 1 == attempts:
                raise
            time.sleep(pause_s)
            continue
        try:
            driver._link.serial.write_timeout = 1.   # usb_control's 0.2 s tripped while the Nano was busy
        except Exception:
            pass
        time.sleep(.3)
        while True:
            try:
                driver._lines.get_nowait()
            except Empty:
                break
        return driver


def rig_setup(supply_v, home_deg, observe):
    """Setup function for the controller thread: firmware check, saved calibrations only, rest angles.

    Never calibrates (CAL sweeps a motor): an axis without a saved calibration stops the setup.
    observe latches ESTOP afterwards, so nothing can be enabled.
    """
    from motor_profiles import AXIS_PROFILES, PROFILES, SUPPLY_V
    from stm32h7_driver import FIRMWARE_VERSION
    supply = SUPPLY_V if supply_v is None else supply_v

    def setup(driver):
        info = driver.info()
        if info.get('version', 0) < FIRMWARE_VERSION:
            raise ArmLinkError('firmware {} is too old for the three-axis arm (needs {}+)'.format(
                info.get('version'), FIRMWARE_VERSION))
        # M2 and M3 define the camera-down pose. Base yaw is arbitrary at this pose and can settle
        # differently between runs; setup_motor below adopts its current reading as the new zero.
        trust = os.environ.get('TOAD_ARM_TRUST_POSE') == '1'   # the operator says the arm is at its balance pose
        if not trust and all(driver.status(axis).get('configured') == '1' for axis in (1, 2, 3)):
            now = [DEG(p['position']) for p in driver.positions()]
            _check_start_pose(now, home_deg)
        for axis in (1, 2, 3):
            profile = PROFILES[AXIS_PROFILES[axis]]
            # No motion: configure just enough to load the saved calibration, which must exist.
            driver.command('CLEARSTOP')
            driver.command('ALLOWWEAK {} {}'.format(axis, 'ON' if profile.get('allow_weak') else 'OFF'))
            driver.command('CLEAR {}'.format(axis))
            driver.command('LIMIT {} 1 0.5 1'.format(axis))
            driver.command('CONFIG {} {:g} {}'.format(axis, supply, profile['pole_pairs']))
            try:
                driver.command('LOAD_CAL {}'.format(axis), expected='OK LOAD_CAL {}'.format(axis))
            except Exception as error:
                if 'NO_SAVED_CAL' in str(error):
                    raise ArmLinkError('Axis {} has no saved calibration. Calibrate it once on the bench '
                                       '(Stm32H7Driver/RUNBOOK.md), then retry.'.format(axis))
                raise
        for axis in (1, 2, 3):
            driver.setup_motor(axis, AXIS_PROFILES[axis], supply=supply, home=D(home_deg[axis - 1]))
        if observe:
            driver.estop()
    return setup


def open_arm(config, mode, camera_provider, port='auto', log_path=None, echo=None, start_deg=None):
    """The ArmBridge for realtime.py. Nothing moves before ArmBridge.update arms it (serial only)."""
    from motor_profiles import AXIS_HOME_DEG, SUPPLY_V
    start = tuple(float(AXIS_HOME_DEG[a]) for a in (1, 2, 3)) if start_deg is None else tuple(start_deg)
    geom = tracking_geometry(config.geometry_path, config.base_weight, heading_hold=config.neutral == 'down')
    rest_model = np.array(geom.polarity, float) * np.radians(NEUTRAL_DEG[config.neutral])
    plane = RestPlane(geom, rest_model)
    pointer = ArmPointer(geom, plane, config, start)
    pointer.neutral = rest_model.copy()
    setup_info = {'neutral_deg': list(NEUTRAL_DEG[config.neutral]), 'supply_v': SUPPLY_V if config.supply_v is None else config.supply_v, 'start_deg': list(start)}
    if mode == 'dry-run':
        gimbal, setup, device = SimGimbal(np.radians(start)), (lambda g: None), None
    else:
        device = find_port(port)
        gimbal = connect_driver(device)   # opening sends ESTOP
        setup = rig_setup(config.supply_v, start, observe=(mode == 'observe'))
    ctrl = ArmController(gimbal, pointer, setup, log_path=log_path, observe=(mode == 'observe'))
    return ArmBridge(config, mode, ctrl, plane, camera_provider, rest_model, echo=echo, port=device,
                     setup_info=setup_info)


# --- command line options -------------------------------------------------------------------------

ARGUMENTS = (
    # (flag, dest, type, default, help)
    ('--arm-neutral', 'neutral', str, 'level', 'level (camera horizontal) or down: the pose tracked around'),
    ('--arm-cone-deg', 'cone_deg', float, 30., 'Largest aim off the neutral pose (deg; <=60 level, <=30 down)'),
    ('--arm-capture-time', 'capture_time', str, 'driver', 'host or driver (V4L2 buffer) frame times'),
    ('--arm-capture-lead-ms', 'capture_lead_s', float, 85., 'Exposure to frame-time delay (ms)'),
    ('--arm-predict-extra-ms', 'predict_extra_s', float, 40., 'Prediction beyond the frame age (ms): loop and motor'),
    ('--arm-kalman-sigma-deg', 'kalman_sigma_deg', float, .4, 'Measurement sigma of the target direction (deg)'),
    ('--arm-kalman-accel', 'kalman_accel', float, 1., 'White-acceleration noise of the target (rad^2/s^3)'),
    ('--arm-kalman-tau-ms', 'kalman_tau_s', float, 150., 'Decay of the predicted rate (ms)'),
    ('--arm-play-deg', 'play_deg', float, .6, 'Keep the goal still while a slow target stays this close (deg)'),
    ('--arm-follow-omega', 'follow_omega', float, 10., 'Aim follower natural frequency (rad/s)'),
    ('--arm-follow-speed', 'follow_speed_deg_s', float, 90., 'Aim follower speed cap (deg/s)'),
    ('--arm-follow-accel', 'follow_accel_deg_s2', float, 400., 'Aim follower acceleration cap (deg/s^2)'),
    ('--arm-lost-hold-s', 'lost_hold_s', float, 3., 'After this long without the target, apply --arm-lost'),
    ('--arm-lost', 'lost_action', str, 'hold', 'hold (stay) or rest (glide back) when the target is lost'),
    ('--arm-idle', 'idle_action', str, 'hold', 'hold or rest after Choose again'),
    ('--arm-image-rotation', 'image_rotation_deg', float, 0., 'Picture turned against the arm model (deg)'),
    ('--arm-camera-pose', 'camera_pose', str, None, 'measured or rest (default: rest for dry-run)'),
    ('--arm-speed', 'speed', float, 1., 'Scale of the joint speed/acceleration limits (<=1.5)'),
    ('--arm-check', 'check', str, 'stop', 'Mapping check: stop, warn or off'),
    ('--arm-supply-v', 'supply_v', float, None, 'Real motor supply (V); default motor_profiles.SUPPLY_V'),
    ('--arm-point', 'point', str, 'raw', 'raw detection centre or the pixel filter\'s filtered centre'),
    ('--arm-geometry', 'geometry_path', str, None, 'pointing_geometry.json from point_gimbal.py'),
    ('--arm-ray-scale', 'ray_scale', float, 1., 'Scale of the calibrated ray angles (pan rig: 0.80 at 720p)'),
    ('--arm-m3-speed', 'm3_speed', float, 1., 'Extra scale (0-1] on M3 speed and acceleration'),
    ('--arm-feed-forward', 'feed_forward', str, 'current', 'current (filtered) or decayed target rate to the follower'),
)
MS_FIELDS = ('capture_lead_s', 'predict_extra_s', 'kalman_tau_s')


def add_arm_arguments(parser):
    group = parser.add_argument_group('three-axis arm (arm_tracking.py)')
    group.add_argument('--arm', choices=['off'] + list(MODES), default='off',
                       help='dry-run: simulated arm; observe: read joints, motors off; serial: track')
    group.add_argument('--arm-port', default='auto', help='Teensy serial device; auto finds it')
    group.add_argument('--arm-wait-for-target', action='store_true',
                       help='Keep motors disabled until the first usable target')
    group.add_argument('--arm-print', action='store_true', help='Print the arm state once a second')
    group.add_argument('--arm-image-mirror', action='store_true', help='The picture is mirrored left-right')
    for flag, dest, kind, default, text in ARGUMENTS:
        group.add_argument(flag, dest='arm_' + dest, type=kind, default=default, help=text)
    return group


def config_from_args(args):
    values = {}
    for _, dest, _, _, _ in ARGUMENTS:
        value = getattr(args, 'arm_' + dest)
        if dest in MS_FIELDS and value is not None:
            value = value / 1000.
        values[dest] = value
    if values['camera_pose'] is None:
        values['camera_pose'] = 'rest' if args.arm == 'dry-run' else 'measured'
    values['image_mirror'] = args.arm_image_mirror
    return ArmConfig(**values)


# --- closed-loop simulation -----------------------------------------------------------------------

def _scenario(name):
    """Target direction on the rest plane over time (tan units), and its label."""
    t12 = math.tan(D(12))
    if name == 'still':
        return lambda t: np.array([math.tan(D(8)), -math.tan(D(5))])
    if name == 'circle':
        return lambda t: t12 * np.array([math.cos(2 * math.pi * t / 4.), math.sin(2 * math.pi * t / 4.)])
    if name == 'line':
        return lambda t: np.array([t12 * math.sin(2 * math.pi * t / 5.), math.tan(D(3))])
    if name == 'step':
        return lambda t: np.array([math.tan(D(10)) if (t % 6.) >= 3. else -math.tan(D(4)), math.tan(D(4))])
    if name == 'figure8':
        return lambda t: t12 * np.array([math.sin(2 * math.pi * t / 6.), .7 * math.sin(4 * math.pi * t / 6.)])
    raise ValueError('scenario must be still, circle, line, step or figure8')


def simulate(scenario='circle', seconds=12., config=None, fps=50., latency_s=.085, jitter_s=.01, pixel_noise=1.5,
             lag_s=.06, true_rotation_deg=0., true_mirror=False, seed=1, size=(1280, 720), focal_px=930.):
    """Closed loop without hardware: a synthetic camera rides the simulated arm.

    The detector sees the true target through the camera pose at each exposure (the real camera
    may be turned by true_rotation_deg / mirrored), and its row arrives latency_s (+ jitter) later.
    Returns metrics: error between where the arm points and the target, joint speeds, reversals.
    """
    from motor_profiles import AXIS_HOME_DEG
    rng = np.random.RandomState(seed)
    capture_lead = min(.04, latency_s)   # exposure -> host read; the rest of latency_s is processing
    config = config or ArmConfig(capture_time='host', capture_lead_s=capture_lead, neutral='down')
    path = _scenario(scenario)
    clock = {'t': 0.}
    start = tuple(float(AXIS_HOME_DEG[a]) for a in (1, 2, 3))
    geom = tracking_geometry(None, config.base_weight)
    rest_model = np.array(geom.polarity, float) * np.radians(start)
    plane = RestPlane(geom, rest_model)
    pointer = ArmPointer(geom, plane, config, start, clock=lambda: clock['t'])
    arm = SteppedArm(pointer, lag_s=lag_s)
    width, height = size
    K = np.array([[focal_px, 0, width / 2.], [0, focal_px, height / 2.], [0, 0, 1]])

    class Calibration(object):
        pass
    calibration = Calibration()
    calibration.K, calibration.distortion, calibration.width, calibration.height = K, np.zeros(5), width, height
    bridge = ArmBridge(config, 'serial', arm, plane, lambda: calibration, rest_model, clock=lambda: clock['t'])
    # The real picture's axes against the model camera frame; plain projects with K alone.
    true_mount = CameraModel(K, np.zeros(5), width, height, true_rotation_deg, true_mirror).mount
    plain = CameraModel(K, np.zeros(5), width, height)
    dt_ctrl, dt_frame = .02, 1. / fps
    pending, next_frame, sequence = [], 0., 0
    errors, joint_rates, image_errors, visible = [], [], [], 0
    prev_q, prev_rate_sign, reversals = None, None, 0
    steps = int(round(seconds / dt_ctrl))
    decision = None
    for k in range(steps + 1):
        t = k * dt_ctrl
        clock['t'] = t
        arm.advance(t, dt_ctrl)
        q = arm.measured_model()
        while next_frame <= t:
            q_e = arm.history.at(next_frame)
            if q_e is not None:
                ray_model = camera_rotation(geom, q_e).T @ plane.to_direction(path(next_frame))
                pixel = plain.pixel(true_mount.T @ ray_model, margin=0.)
                row = {'sequence': sequence, 'fresh': True, 'timestamp_ms': next_frame * 1000.,
                       'capture_monotonic_s': next_frame + capture_lead, 'selected': None}
                if pixel is not None:
                    pixel = [pixel[0] + rng.randn() * pixel_noise, pixel[1] + rng.randn() * pixel_noise]
                    row['selected'] = {'center_px': pixel, 'logical_target_id': 'T1', 'confidence': .9}
                    visible += 1
                pending.append((next_frame + latency_s + abs(rng.randn()) * jitter_s, row))
            sequence += 1
            next_frame += dt_frame
        for item in sorted([p for p in pending if p[0] <= t], key=lambda p: p[0]):
            pending.remove(item)
            decision = bridge.update(item[1], t)
            if decision['state'] == 'check_failed':
                break
        bridge.tick(t)
        if t >= 2. and arm.state == 'running':
            truth = plane.to_direction(path(t))
            errors.append(DEG(_angle(forward(geom, q), truth)))
        if prev_q is not None and t >= 2.:
            rate = (q - prev_q) / dt_ctrl
            joint_rates.append(np.abs(rate))
            sign = np.sign(np.where(np.abs(rate) > D(2.), rate, 0.))
            if prev_rate_sign is not None:
                reversals += int(np.sum((sign * prev_rate_sign) < 0))
            prev_rate_sign = np.where(sign != 0, sign, prev_rate_sign if prev_rate_sign is not None else sign)
        prev_q = q
        if decision is not None and decision['state'] == 'check_failed':
            break
    errors = np.array(errors) if errors else np.array([float('nan')])
    rates = np.degrees(np.array(joint_rates)) if joint_rates else np.zeros((1, 3))
    joints = np.degrees(np.array([s[1] for s in arm.history.samples]))
    return {'scenario': scenario, 'seconds': seconds, 'frames_with_target': visible,
            'error_deg': {'median': float(np.median(errors)), 'p90': float(np.percentile(errors, 90)),
                          'max': float(np.max(errors))},
            'joint_rate_p99_deg_s': np.percentile(rates, 99, axis=0).round(1).tolist(),
            'joint_range_deg': [[round(float(joints[:, i].min()), 1), round(float(joints[:, i].max()), 1)]
                                for i in range(3)],
            'reversals_per_s': round(reversals / max(seconds - 2., 1e-9), 2),
            'final_state': decision['state'] if decision else None, 'summary': bridge.summary()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--sim', default='circle', help='still, circle, line, step or figure8')
    parser.add_argument('--seconds', type=float, default=12.)
    parser.add_argument('--sim-rotation', type=float, default=0., help='True picture rotation the config does not know')
    parser.add_argument('--sim-mirror', action='store_true', help='The true picture is mirrored')
    parser.add_argument('--latency-ms', type=float, default=85.)
    args = parser.parse_args(argv)
    result = simulate(args.sim, args.seconds, latency_s=args.latency_ms / 1000., true_rotation_deg=args.sim_rotation,
                      true_mirror=args.sim_mirror)
    print(json.dumps(result, indent=1, default=str))


if __name__ == '__main__':
    main()
