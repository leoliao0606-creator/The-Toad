"""Pan-only gimbal command planning for the Nano live loop.

Each frame plans both firmware 12 command paths from the same input and marks
one as active. Modes: dry_run (fixed pan feedback, no serial port), observe
(real pan feedback from gimbal_link.py, nothing sent) and serial (the active
line is handed to gimbal_link's sender). With the camera riding on the pan axis
and t_e = t_c - capture_lead the estimated exposure time:

    target_pan(t_e) = motor_pan(t_e) + sign * bearing
    target_rate     = motor_rate(t_e) + sign * camera_rate
    (optional smoothing of target_pan and target_rate over exposure times)
    target_now      = target_pan + target_rate * horizon
    horizon         = t_now - t_e = (t_now - t_c) + capture_lead

Position path, firmware MODE POS:  TARGET axis target_now target_rate
    The board feeds the rate forward and extrapolates it for at most 100 ms,
    then holds the point. Unusable frames send nothing.

Velocity path, firmware MODE VEL:  TARGET axis omega
    omega = target_rate + velocity_gain * (target_now - motor_pan(t_now))
    A velocity persists on the board while PING heartbeats continue, so an
    unusable frame, or no new frame, sends TARGET axis 0 after velocity_hold.

t_c is the frame's host read-completion time (capture_monotonic_s), not its
exposure; capture_lead is the unmeasured exposure-to-read delay. sign maps
"target right of the image centre" onto motor-positive motion; SignCheck
estimates it from a hand rotation in observe mode. Dry-run motor feedback is a
fixed angle: the camera is not moved.

Replay a saved realtime record without the Nano or the motor board:

    python3 gimbal_bridge.py --replay results/gh5-live-....jsonl --pan-smooth-ms 150
"""
import argparse
from collections import Counter, deque
import hashlib
import json
import math
from pathlib import Path
import threading

PATHS = ('position', 'velocity')
MODES = ('dry_run', 'observe', 'serial')
FIRMWARE_MODE = {'position': 'POS', 'velocity': 'VEL'}
FIRMWARE_EXTRAPOLATE_S = .1  # Stm32H7Driver/include/board_config.h TARGET_EXTRAPOLATE_MS
FORMULA = {
    'target': 'target_now = motor_pan(t_c) + sign*bearing + (motor_rate(t_c) + sign*camera_rate) * horizon',
    'position': 'TARGET axis target_now target_rate',
    'velocity': 'TARGET axis target_rate + velocity_gain*(target_now - motor_pan(t_now))',
    'smoothing': 'predict = s_angle + s_rate*dt; s_angle = predict + a*(angle - predict); '
                 's_rate += a*(rate - s_rate); a = 1 - exp(-dt/tau)',
    'kalman': 'rate_mode kalman: constant-velocity Kalman filter on the base-frame target angle '
              'motor_pan(t_e) + sign*bearing; target_now = k_angle + k_rate*tau*(1 - exp(-horizon/tau)), '
              'feed-forward rate k_rate*exp(-horizon/tau)',
}
RATE_MODES = ('full', 'none', 'kalman')
# decayed: rate*exp(-horizon/tau), the predicted rate at target_now (about 0.1 of the rate on the Nano);
# current: the filtered rate itself, so the board keeps moving the set point between commands
# (it extrapolates a TARGET rate for at most FIRMWARE_EXTRAPOLATE_S).
KALMAN_FEED_FORWARD = ('decayed', 'current')
# Position path only. motor: TARGET motor_now + gain*(target - motor_now), a new start point every frame
# (the set point jumps; motor_now closes a sampled loop through the motor's own lag).
# ramp: a host set-point trajectory; each frame starts from where it is and ramps over one frame
# interval to start + gain*(predicted target at the next frame - start); the link re-sends it.
# smooth: a continuous set-point generator (SmoothSetpoint) that frames only steer: the Kalman estimate
# goes through a play band, a speed limit and three critically damped stages, and the link samples the
# generator every smooth_refresh_s, so the commanded velocity has one hump per correction.
SETPOINT_MODES = ('motor', 'ramp', 'smooth')
# Time base of t_c for t_e = t_c - capture_lead: host read completion, or the V4L2 buffer timestamp
# (row['capture_driver_monotonic_s'], realtime.driver_timestamp).
CAPTURE_TIMES = ('host', 'driver')


def _finite(value):
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and math.isfinite(value))


class PanConfig(object):
    """Validated pan settings: radians, rad/s and seconds."""

    def __init__(self, axis=1, sign=1, path='position', capture_lead_s=0., max_horizon_s=.5,
                 deadband_rad=math.radians(.25), max_rate_rad_s=6., max_step_rad=math.radians(20.),
                 limit_rad=math.radians(85.), smooth_tau_s=0., smooth_reset_s=.5,
                 velocity_gain=2., velocity_hold_s=.1, sign_explicit=False, rate_mode='full',
                 correction_gain=1., kalman_tau_s=.12, kalman_sigma_rad=math.radians(.2), kalman_accel=10.,
                 kalman_feed_forward='decayed', kalman_ff_deadband_rad_s=0., bearing_scale=1.,
                 setpoint_mode='motor', ramp_hold_s=.25, ramp_refresh_s=.04, capture_time='host',
                 still_window_s=0., still_band_rad=math.radians(2.), correction_deadband_rad=0.,
                 kalman_stop_sigma=0., kalman_stop_keep=.3, kalman_min_updates=0, correction_deadband_gain=0.,
                 ramp_hold_on_loss=False, lead_detect='off', gain_schedule=(), gain_step_s=20.,
                 smooth_response_s=.17, smooth_lead=1., smooth_play_rad=math.radians(.5), smooth_relax_s=1.,
                 smooth_max_rate_rad_s=math.radians(90.), smooth_rate_fade=10, smooth_predict=.7,
                 smooth_refresh_s=.02, smooth_schedule=(), smooth_loss_coast_s=.15, smooth_steady_s=.05):
        if isinstance(axis, bool) or axis not in (1, 2, 3):
            raise ValueError('Pan axis must be 1, 2 or 3')
        if isinstance(sign, bool) or sign not in (1, -1):
            raise ValueError('Pan sign must be +1 or -1')
        if path not in PATHS:
            raise ValueError('Pan path must be position or velocity')
        if rate_mode not in RATE_MODES:
            raise ValueError('Pan rate mode must be full, none or kalman')
        if not _finite(correction_gain) or not 0 < correction_gain <= 1:
            raise ValueError('Correction gain must be in (0, 1]')
        kalman = (kalman_tau_s, kalman_sigma_rad, kalman_accel)
        if not all(_finite(v) and v > 0 for v in kalman):
            raise ValueError('Kalman tau, measurement sigma and acceleration noise must be positive')
        if kalman_tau_s > 2. or kalman_sigma_rad > math.radians(5.) or kalman_accel > 1e4:
            raise ValueError('Kalman tau <=2 s, measurement sigma <=5 deg, acceleration noise <=1e4 rad^2/s^3')
        if kalman_feed_forward not in KALMAN_FEED_FORWARD:
            raise ValueError('Kalman feed-forward must be decayed or current')
        if not _finite(kalman_ff_deadband_rad_s) or not 0 <= kalman_ff_deadband_rad_s <= 2.:
            raise ValueError('Kalman feed-forward deadband must be in [0, 2] rad/s')
        self.kalman_ff_deadband_rad_s = float(kalman_ff_deadband_rad_s)
        if not (_finite(kalman_stop_sigma) and 0 <= kalman_stop_sigma <= 10. and _finite(kalman_stop_keep)
                and 0 <= kalman_stop_keep < 1):
            raise ValueError('Kalman stop threshold must be in [0, 10] sigma and stop keep in [0, 1)')
        self.kalman_stop_sigma, self.kalman_stop_keep = float(kalman_stop_sigma), float(kalman_stop_keep)
        if isinstance(kalman_min_updates, bool) or not isinstance(kalman_min_updates, int) or not 0 <= kalman_min_updates <= 50:
            raise ValueError('Kalman minimum updates must be an integer in [0, 50]')
        self.kalman_min_updates = kalman_min_updates
        if not _finite(bearing_scale) or not .5 <= bearing_scale <= 2.:
            raise ValueError('Bearing scale must be in [0.5, 2]')
        self.bearing_scale = float(bearing_scale)
        if setpoint_mode not in SETPOINT_MODES:
            raise ValueError('Set-point mode must be motor or ramp')
        if not (_finite(ramp_hold_s) and .05 <= ramp_hold_s <= .5 and _finite(ramp_refresh_s)
                and .01 <= ramp_refresh_s <= .1):
            raise ValueError('Ramp hold must be in [0.05, 0.5] s and ramp refresh in [0.01, 0.1] s')
        self.setpoint_mode, self.ramp_hold_s, self.ramp_refresh_s = setpoint_mode, float(ramp_hold_s), float(ramp_refresh_s)
        if capture_time not in CAPTURE_TIMES:
            raise ValueError('Capture time must be host or driver')
        self.capture_time = capture_time
        if not (_finite(still_window_s) and 0 <= still_window_s <= 2. and _finite(still_band_rad)
                and 0 < still_band_rad <= math.radians(10.)):
            raise ValueError('Still window must be in [0, 2] s and still band in (0, 10] deg')
        self.still_window_s, self.still_band_rad = float(still_window_s), float(still_band_rad)
        if not _finite(correction_deadband_rad) or not 0 <= correction_deadband_rad <= math.radians(5.):
            raise ValueError('Correction deadband must be in [0, 5] deg')
        self.correction_deadband_rad = float(correction_deadband_rad)
        if not _finite(correction_deadband_gain) or not 0 <= correction_deadband_gain <= correction_gain:
            raise ValueError('Dead-zone gain must be in [0, correction gain]')
        self.correction_deadband_gain = float(correction_deadband_gain)
        if not isinstance(ramp_hold_on_loss, bool):
            raise ValueError('Ramp hold on loss must be True or False')
        self.ramp_hold_on_loss = ramp_hold_on_loss
        if lead_detect not in LEAD_DETECT_MODES:
            raise ValueError('Lead detection must be off, report or on')
        self.lead_detect = lead_detect
        # Gain sweep: correction gains used in turn for gain_step_s each from the first planned frame, then the
        # last one is kept. Every decision records the gain in use, so gain_sweep.py can score each step.
        gain_schedule = tuple(float(g) for g in gain_schedule)
        if gain_schedule and (setpoint_mode != 'ramp' or not all(_finite(g) and correction_deadband_gain <= g <= 1
                                                                 and g > 0 for g in gain_schedule)):
            raise ValueError('A gain schedule needs setpoint_mode ramp and gains in (0, 1], at least the dead-zone gain')
        if not _finite(gain_step_s) or not 2. <= gain_step_s <= 600.:
            raise ValueError('Gain step must be in [2, 600] s')
        self.gain_schedule, self.gain_step_s = gain_schedule, float(gain_step_s)
        smooth = setpoint_mode == 'smooth'
        if smooth and (rate_mode != 'kalman' or path != 'position'):
            raise ValueError('Set-point mode smooth needs rate mode kalman and the position path')
        smooth_schedule = tuple(float(s) for s in smooth_schedule)
        if smooth_schedule and not smooth:
            raise ValueError('A response schedule needs set-point mode smooth')
        for response in (smooth_response_s,) + smooth_schedule:
            if not _finite(response) or not .03 <= response <= 1.:
                raise ValueError('Smooth response must be in [0.03, 1] s')
        if not _finite(smooth_lead) or not 0 <= smooth_lead <= 1:
            raise ValueError('Smooth lead must be in [0, 1]')
        if not _finite(smooth_play_rad) or not 0 <= smooth_play_rad <= math.radians(3.):
            raise ValueError('Smooth play must be in [0, 3] deg')
        if not _finite(smooth_relax_s) or not (smooth_relax_s == 0 or .1 <= smooth_relax_s <= 30.):
            raise ValueError('Smooth relax must be 0 (off) or in [0.1, 30] s')
        if not _finite(smooth_max_rate_rad_s) or smooth_max_rate_rad_s <= 0:
            raise ValueError('Smooth speed limit must be positive')
        if _finite(max_rate_rad_s):  # never above the rate limit the board was set up for
            smooth_max_rate_rad_s = min(smooth_max_rate_rad_s, max_rate_rad_s)
        if isinstance(smooth_rate_fade, bool) or not isinstance(smooth_rate_fade, int) or not 0 <= smooth_rate_fade <= 100:
            raise ValueError('Smooth rate fade must be an integer number of updates in [0, 100]')
        if not _finite(smooth_predict) or not 0 <= smooth_predict <= 1:
            raise ValueError('Smooth prediction must be a fraction of the horizon in [0, 1]')
        if not _finite(smooth_refresh_s) or not .01 <= smooth_refresh_s <= .1:
            raise ValueError('Smooth refresh must be in [0.01, 0.1] s')
        if not _finite(smooth_loss_coast_s) or not 0 <= smooth_loss_coast_s <= .5:
            raise ValueError('Smooth loss coast must be in [0, 0.5] s')
        self.smooth_loss_coast_s = float(smooth_loss_coast_s)
        if not _finite(smooth_steady_s) or not 0 <= smooth_steady_s <= .2:
            raise ValueError('Smooth steady time must be in [0, 0.2] s')
        self.smooth_steady_s = float(smooth_steady_s)
        self.smooth_response_s, self.smooth_lead = float(smooth_response_s), float(smooth_lead)
        self.smooth_play_rad, self.smooth_relax_s = float(smooth_play_rad), float(smooth_relax_s)
        self.smooth_max_rate_rad_s, self.smooth_rate_fade = float(smooth_max_rate_rad_s), smooth_rate_fade
        self.smooth_predict, self.smooth_refresh_s = float(smooth_predict), float(smooth_refresh_s)
        self.smooth_schedule = smooth_schedule
        self.rate_mode, self.correction_gain = rate_mode, float(correction_gain)
        self.kalman_tau_s, self.kalman_sigma_rad, self.kalman_accel = (float(v) for v in kalman)
        self.kalman_feed_forward = kalman_feed_forward
        numbers = dict(capture_lead_s=capture_lead_s, max_horizon_s=max_horizon_s,
                       deadband_rad=deadband_rad, max_rate_rad_s=max_rate_rad_s,
                       max_step_rad=max_step_rad, limit_rad=limit_rad, smooth_tau_s=smooth_tau_s,
                       smooth_reset_s=smooth_reset_s, velocity_gain=velocity_gain,
                       velocity_hold_s=velocity_hold_s)
        for name, value in numbers.items():
            if not _finite(value):
                raise ValueError(name + ' must be a finite number')
        if min(capture_lead_s, deadband_rad, smooth_tau_s, velocity_hold_s) < 0:
            raise ValueError('Capture lead, deadband, smoothing and velocity hold must be nonnegative')
        if min(max_horizon_s, max_rate_rad_s, max_step_rad, limit_rad, smooth_reset_s, velocity_gain) <= 0:
            raise ValueError('Horizon, rate, step, angle, smoothing reset and gain limits must be positive')
        if max_rate_rad_s > 8.:
            raise ValueError('Rate limit must stay within the driver default 8 rad/s speed limit')
        if smooth_tau_s > 2. or velocity_gain > 10. or velocity_hold_s > .5:
            raise ValueError('Smoothing <=2 s, velocity gain <=10 1/s and velocity hold <=0.5 s')
        self.axis, self.sign, self.path, self.sign_explicit = axis, sign, path, bool(sign_explicit)
        for name, value in numbers.items():
            setattr(self, name, float(value))

    def as_dict(self):
        result = {'axis': self.axis, 'sign': self.sign, 'sign_explicit': self.sign_explicit, 'path': self.path,
                  'firmware_mode_required': FIRMWARE_MODE[self.path], 'capture_lead_measured': False,
                  'rate_mode': self.rate_mode, 'correction_gain': self.correction_gain,
                  'gain_schedule': list(self.gain_schedule), 'gain_step_s': self.gain_step_s,
                  'bearing_scale': self.bearing_scale, 'setpoint_mode': self.setpoint_mode,
                  'capture_time': self.capture_time, 'lead_detect': self.lead_detect}
        if self.setpoint_mode == 'ramp':
            result.update(ramp_hold_s=self.ramp_hold_s, ramp_refresh_s=self.ramp_refresh_s,
                          still_window_s=self.still_window_s, still_band_rad=self.still_band_rad,
                          correction_deadband_rad=self.correction_deadband_rad,
                          correction_deadband_gain=self.correction_deadband_gain,
                          ramp_hold_on_loss=self.ramp_hold_on_loss)
        if self.setpoint_mode == 'smooth':
            result.update(smooth_response_s=self.smooth_response_s, smooth_lead=self.smooth_lead,
                          smooth_play_rad=self.smooth_play_rad, smooth_relax_s=self.smooth_relax_s,
                          smooth_max_rate_rad_s=self.smooth_max_rate_rad_s, smooth_rate_fade=self.smooth_rate_fade,
                          smooth_predict=self.smooth_predict, smooth_refresh_s=self.smooth_refresh_s,
                          smooth_schedule=list(self.smooth_schedule), gain_step_s=self.gain_step_s,
                          smooth_loss_coast_s=self.smooth_loss_coast_s, smooth_steady_s=self.smooth_steady_s,
                          ramp_hold_s=self.ramp_hold_s, ramp_hold_on_loss=self.ramp_hold_on_loss)
        if self.rate_mode == 'kalman':
            result.update(kalman_tau_s=self.kalman_tau_s, kalman_sigma_rad=self.kalman_sigma_rad,
                          kalman_accel=self.kalman_accel, kalman_feed_forward=self.kalman_feed_forward,
                          kalman_ff_deadband_rad_s=self.kalman_ff_deadband_rad_s,
                          kalman_stop_sigma=self.kalman_stop_sigma, kalman_stop_keep=self.kalman_stop_keep,
                          kalman_min_updates=self.kalman_min_updates)
        for name in ('capture_lead_s', 'max_horizon_s', 'deadband_rad', 'max_rate_rad_s', 'max_step_rad',
                     'limit_rad', 'smooth_tau_s', 'smooth_reset_s', 'velocity_gain', 'velocity_hold_s'):
            result[name] = getattr(self, name)
        return result


class FixedFeedback(object):
    """Dry-run stand-in for motor feedback: the pan does not move."""
    source = 'dry_run_fixed'

    def __init__(self, position_rad=0., velocity_rad_s=0.):
        if not _finite(position_rad) or not _finite(velocity_rad_s):
            raise ValueError('Fixed feedback must be finite')
        self.position_rad, self.velocity_rad_s = float(position_rad), float(velocity_rad_s)

    def at(self, monotonic_s):
        """Pan angle and rate at a host monotonic time."""
        return self.position_rad, self.velocity_rad_s

    def snapshot(self, now_s=None):
        return {'source': self.source, 'position_rad': self.position_rad, 'rate_rad_s': self.velocity_rad_s,
                'age_s': None, 'enabled': False, 'fault': None, 'failure': None}


class SignCheck(object):
    """Estimate --pan-sign from a hand rotation while the target stays still.

    A stationary target has bearing = sign * (target - motor), so between two
    usable frames d_bearing = -sign * d_motor. The least-squares slope
    -sum(db*dm)/sum(dm^2) estimates sign. A magnitude far from 1 points at the
    angular calibration scale or a capture-lead (timing) mismatch.
    """

    def __init__(self, min_step_rad=math.radians(.2), max_gap_s=.3, window=300):
        self.min_step_rad, self.max_gap_s, self.window = min_step_rad, max_gap_s, window
        self.pairs = []
        self.previous = None

    def interrupt(self):
        self.previous = None

    def update(self, time_s, bearing, motor):
        previous, self.previous = self.previous, (time_s, bearing, motor)
        if previous is None or not 0 < time_s - previous[0] <= self.max_gap_s:
            return
        d_bearing, d_motor = bearing - previous[1], motor - previous[2]
        if abs(d_motor) >= self.min_step_rad:
            self.pairs.append((d_bearing, d_motor))
            del self.pairs[:-self.window]

    def result(self):
        count = len(self.pairs)
        result = {'pairs': count, 'slope': None, 'fit_r2': None, 'suggested_sign': None}
        if count < 5:
            return result
        sxy = sum(db * dm for db, dm in self.pairs)
        sxx = sum(dm * dm for _, dm in self.pairs)
        syy = sum(db * db for db, _ in self.pairs)
        slope = -sxy / sxx
        residual = sum((db + slope * dm) ** 2 for db, dm in self.pairs)
        result.update(slope=slope, fit_r2=None if syy == 0 else 1. - residual / syy,
                      suggested_sign=1 if slope > .5 else -1 if slope < -.5 else None)
        return result


class TargetSmoother(object):
    """Predict-then-blend first-order smoothing of target angle and rate.

    A plain low-pass lags a constant-speed target by rate*tau. Predicting the
    previous smoothed angle forward by its smoothed rate before blending removes
    that steady lag. tau 0 disables it; gaps over reset_s restart from the input.
    """

    def __init__(self, tau_s, reset_s=.5):
        self.tau_s, self.reset_s = float(tau_s), float(reset_s)
        self.reset()

    def reset(self):
        self.time_s = self.angle = self.rate = None

    def update(self, time_s, angle, rate):
        dt = None if self.time_s is None else time_s - self.time_s
        if self.tau_s == 0 or dt is None or dt <= 0 or dt > self.reset_s:
            self.time_s, self.angle, self.rate = time_s, angle, rate
            return angle, rate, 1.
        alpha = 1. - math.exp(-dt / self.tau_s)
        predicted = self.angle + self.rate * dt
        self.angle = predicted + alpha * (angle - predicted)
        self.rate += alpha * (rate - self.rate)
        self.time_s = time_s
        return self.angle, self.rate, alpha


class BaseKalman(object):
    """Constant-velocity Kalman filter of the target angle in the gimbal base frame.

    The measurement motor_pan(t_e) + sign*bearing already removes the camera's own
    rotation, so the filtered rate is the target's motion, not ego-motion (the
    camera-relative rate of rate_mode full is). State: angle (rad), rate (rad/s);
    white-acceleration process noise accel (rad^2/s^3); measurement sigma (rad).
    Gaps over reset_s, or a non-increasing time, restart from the measurement.
    So does an innovation beyond gate_sigma standard deviations and gate_min_rad
    (a target switch or detector outlier): with a small measurement sigma one
    such jump would otherwise become a large rate and a jerk of the gimbal.

    predict(horizon) extrapolates with a rate that decays with time constant tau:
    hand-moved targets reverse within a few hundred ms, and on the 2026-11-11
    laptop record full-rate extrapolation over 0.4 s was worse than none.

    Stop cut (stop_sigma > 0): a measurement behind the prediction by more than
    stop_sigma measurement sigmas, against the current rate, while the updated
    rate is still above stop_min_rate, multiplies the rate by stop_keep and
    re-opens the rate variance to stop_rate_sigma, so the next frames re-estimate
    it. Deceleration evidence then acts at once while acceleration still goes
    through the filter. It is not a pure stop detector: on recorded 448x256 Nano
    runs 3 sigma fired 1.6-2.0 times/s during any motion. Replayed (ideal 80 ms
    motor, 19 sudden stops), 3 sigma with keep 0.3 cut overshoot past the stopped
    ball 0.73 -> 0.39 deg (median) and reversals 3.1 -> 1.8 per stop, for +0.9%
    tracking RMS error.

    Minimum updates (min_updates > 0): after a restart the rate rests on a few
    noisy frames; until this many updates predict() extrapolates no rate and
    rate_trusted is False, so the planner neither coasts nor feeds it forward.
    On the 2026-11-14 still-ball record a push restarted the filter, and four
    frames taken while the camera swung gave -42 deg/s for a ball that never
    moved; the ramp coasted the set point 10 deg off the ball.
    """

    def __init__(self, tau_s=.12, sigma_rad=math.radians(.2), accel=10., reset_s=.5, initial_rate_sigma=1.,
                 gate_sigma=5., gate_min_rad=math.radians(3.), stop_sigma=0., stop_keep=.3,
                 stop_min_rate=math.radians(10.), stop_rate_sigma=math.radians(30.), min_updates=0):
        self.tau_s, self.r, self.q, self.reset_s = float(tau_s), float(sigma_rad) ** 2, float(accel), float(reset_s)
        self.initial_rate_var = float(initial_rate_sigma) ** 2
        self.gate_sigma, self.gate_min_rad = float(gate_sigma), float(gate_min_rad)
        self.stop_sigma, self.stop_keep = float(stop_sigma), float(stop_keep)
        self.stop_min_rate, self.stop_rate_var = float(stop_min_rate), float(stop_rate_sigma) ** 2
        self.min_updates = int(min_updates)
        self.reset()

    @property
    def rate_trusted(self):
        return self.updates >= self.min_updates

    def _restart(self, time_s, angle, reason):
        self.time_s, self.angle, self.rate, self.updates = time_s, angle, 0., 0
        self.p00, self.p01, self.p11 = self.r, 0., self.initial_rate_var
        return self.angle, self.rate, {'reset': reason, 'gain': 1., 'innovation_rad': 0., 'stop_cut': False,
                                       'updates': 0}

    def reset(self):
        self.time_s = None
        self.angle = self.rate = 0.
        self.p00 = self.p01 = self.p11 = 0.
        self.updates = 0

    def update(self, time_s, angle):
        """Add one measurement; returns (angle, rate, info)."""
        r = self.r
        dt = None if self.time_s is None else time_s - self.time_s
        if dt is None:
            return self._restart(time_s, angle, 'start')
        if dt <= 0 or dt > self.reset_s:
            return self._restart(time_s, angle, 'gap')
        q = self.q
        # predict
        predicted = self.angle + self.rate * dt
        p00 = self.p00 + 2. * dt * self.p01 + dt * dt * self.p11 + q * dt ** 3 / 3.
        p01 = self.p01 + dt * self.p11 + q * dt * dt / 2.
        p11 = self.p11 + q * dt
        s = p00 + r
        innovation = angle - predicted
        if abs(innovation) > max(self.gate_sigma * math.sqrt(s), self.gate_min_rad):
            return self._restart(time_s, angle, 'innovation_gate')
        # update
        rate_before = self.rate
        k0, k1 = p00 / s, p01 / s
        self.angle = predicted + k0 * innovation
        self.rate += k1 * innovation
        self.p00, self.p01, self.p11 = (1. - k0) * p00, (1. - k0) * p01, p11 - k1 * p01
        self.time_s = time_s
        self.updates += 1
        cut = (self.stop_sigma > 0 and rate_before * innovation < 0 and abs(self.rate) > self.stop_min_rate
               and abs(innovation) > self.stop_sigma * math.sqrt(r))
        if cut:
            self.rate *= self.stop_keep
            self.p01, self.p11 = 0., max(self.p11, self.stop_rate_var)
        return self.angle, self.rate, {'reset': None, 'gain': k0, 'innovation_rad': innovation, 'stop_cut': cut,
                                       'updates': self.updates}

    def predict(self, horizon_s, max_rate=None):
        """(angle, rate) after horizon_s with the rate decaying by exp(-t/tau); rate clipped to max_rate.

        Before min_updates updates since a restart the rate is not trusted and counts as 0.
        """
        rate = self.rate if self.rate_trusted else 0.
        rate = rate if max_rate is None else max(-max_rate, min(max_rate, rate))
        decay = math.exp(-max(horizon_s, 0.) / self.tau_s)
        return self.angle + rate * self.tau_s * (1. - decay), rate * decay


LEAD_DETECT_MODES = ('off', 'report', 'on')


class LeadEstimator(object):
    """Detect the capture lead (exposure to frame reference time) from the run's own frames.

    With the right lead, z = motor(t_ref - lead) + sign*kb*bearing is the target's angle in the base
    frame and changes only when the target moves. With a wrong lead every camera movement leaks into
    z as about motor_rate * lead_error, so z gets rougher. For every candidate lead this keeps an
    exponentially forgotten (memory_s) sum of squared second-difference residuals of z over three
    consecutive usable frames; the detected lead is the smoothest candidate (parabolic refinement).

    The estimate is used only when it is clear: at least min_evidence_s seconds (forgotten) of
    consecutive usable frames, the minimum at least 30 ms inside the candidate range, and the roughness 30 ms either side at least
    min_sharpness times the minimum. A still camera carries no information (a flat curve), so until
    then the configured lead stays in use. Once clear, the lead in use moves toward each new estimate
    by at most max_step_s and stays within max_offset_s of the configured lead (the estimate itself
    is reported unclamped). Replayed on Nano records from 2026-11-05/14 with detection on: three 720p
    runs with driver timestamps switched after 20-22 s to 87-100 ms (configured 85, still-ball fit
    98); two 1080p runs with host timestamps to 133 and 161 ms (configured and observe-mode fit 130);
    a still-ball run with the ball found 26% of the time and one run without a clear minimum kept 85.
    """

    def __init__(self, fallback_s, low_s=.02, high_s=.30, step_s=.005, memory_s=60., min_evidence_s=15.,
                 min_sharpness=1.15, max_step_s=.01, max_offset_s=.08, every=25):
        count = int(round((high_s - low_s) / step_s)) + 1
        self.leads = [low_s + index * step_s for index in range(count)]
        self.step_s, self.memory_s, self.every = float(step_s), float(memory_s), int(every)
        self.min_evidence_s, self.min_sharpness, self.max_step_s = float(min_evidence_s), float(min_sharpness), float(max_step_s)
        self.max_offset_s = float(max_offset_s)
        self.fallback_s = self.lead_s = float(fallback_s)
        self.score = [0.] * count
        self.evidence_s = 0.  # forgotten seconds covered by frame triplets
        self.recent = deque(maxlen=3)
        self.gaps = deque(maxlen=60)
        self.estimate_s = self.sharpness = None
        self.clear = self.detected = False
        self.pending = 0

    def interrupt(self):
        """An unusable frame: the next residual needs three new consecutive frames."""
        self.recent.clear()

    def query_times(self, time_s):
        return [time_s - lead for lead in self.leads]

    def add(self, time_s, offset_rad, motor_angles):
        """One usable frame: reference time, sign*kb*bearing, motor angle at time_s - lead for every lead."""
        if not all(_finite(angle) for angle in motor_angles) or not _finite(offset_rad):
            self.recent.clear()
            return
        if self.recent:
            gap = time_s - self.recent[-1][0]
            if gap <= 0:
                return
            self.gaps.append(gap)
        self.recent.append((time_s, [angle + offset_rad for angle in motor_angles]))
        if len(self.recent) < 3:
            return
        (t0, z0), (t1, z1), (t2, z2) = self.recent
        dt0, dt1 = t1 - t0, t2 - t1
        limit = min(.3, max(.05, 2.5 * _median(self.gaps)))
        if dt0 > limit or dt1 > limit:
            return
        w0, w2 = dt1 / (dt0 + dt1), dt0 / (dt0 + dt1)
        decay = math.exp(-dt1 / self.memory_s)
        score = self.score
        for index in range(len(score)):
            residual = z1[index] - w0 * z0[index] - w2 * z2[index]
            score[index] = score[index] * decay + residual * residual
        self.evidence_s = self.evidence_s * decay + dt1
        self.pending += 1
        if self.pending >= self.every:
            self._estimate()

    def _estimate(self):
        self.pending = 0
        score, count = self.score, len(self.score)
        best = min(range(count), key=score.__getitem__)
        if score[best] <= 0:
            return
        shift = 0.
        if 0 < best < count - 1:
            curvature = score[best - 1] - 2. * score[best] + score[best + 1]
            if curvature > 0:
                shift = .5 * (score[best - 1] - score[best + 1]) / curvature
        self.estimate_s = self.leads[best] + shift * self.step_s
        side = int(round(.03 / self.step_s))
        self.sharpness = min(score[max(0, best - side)], score[min(count - 1, best + side)]) / score[best]
        self.clear = (self.evidence_s >= self.min_evidence_s and side <= best <= count - 1 - side
                      and self.sharpness >= self.min_sharpness)
        if self.clear:
            self.detected = True
            target = max(self.fallback_s - self.max_offset_s, min(self.fallback_s + self.max_offset_s, self.estimate_s))
            self.lead_s += max(-self.max_step_s, min(self.max_step_s, target - self.lead_s))

    def used_s(self, applied):
        """The lead the planner uses: the detected one once clear when applied, else the configured one."""
        return self.lead_s if applied else self.fallback_s

    def snapshot(self, applied):
        return {'used_ms': self.used_s(applied) * 1000., 'fallback_ms': self.fallback_s * 1000.,
                'source': 'detected' if applied and self.detected else 'configured',
                'estimate_ms': None if self.estimate_s is None else self.estimate_s * 1000.,
                'sharpness': self.sharpness, 'clear': self.clear,
                'progress': self.progress}

    @property
    def progress(self):
        return min(1., self.evidence_s / self.min_evidence_s)


def ramp_angle(ramp, time_s):
    """Set point of a two-segment ramp: 'rate' from t0 to t1, then 'follow_rate' until 'until', then held.

    Same formula as gimbal_link.CommandSender, which re-sends it between frames; clipped to +-limit.
    """
    t = min(time_s, ramp['until'])
    angle = (ramp['angle'] + ramp['rate'] * (min(t, ramp['t1']) - ramp['t0'])
             + ramp['follow_rate'] * max(0., t - ramp['t1']))
    return max(-ramp['limit'], min(ramp['limit'], angle))


SMOOTH_SUBSTEP_S = .002  # integration step of SmoothSetpoint
SMOOTH_IDLE_RAD = 1e-5   # every stage within this of the reference: the set point has arrived
SMOOTH_CATCH_UP_S = 2.   # after a longer pause only this much is integrated (the stages settle in about 1 s)


class SmoothSetpoint(object):
    """Continuous pan set point that new frames steer instead of restart (setpoint_mode smooth).

    The reference r(t) starts from the newest Kalman estimate predicted to the frame's planning time t_f (the
    planner: angle + v*tau*(1 - exp(-k*(t_f - t_e)/tau)) with v = trust*rate, the rate trust fading in after a
    filter restart, t_e the exposure and k the smooth_predict fraction of the horizon) and keeps moving at v for
    steady_s, then slows with time constant decay_s, until hold_until: r(t) = r_f + v*g(t - t_f) with g(d) = d up
    to steady_s and steady_s + decay_s*(1 - exp(-(d - steady_s)/decay_s)) after it. So a late frame (two dropped
    camera frames) does not slow the reference down, while a stalled vision loop moves it at most
    v*(steady_s + decay_s). Then, on every 2 ms substep:

      play     r_p follows r only once r leaves the band r_p +- play (backlash), and otherwise relaxes toward
               r with time constant relax_s. Reversals of r smaller than twice the play (detector jitter of a
               still ball, the prediction overshooting a stop) never reach the motor; a steady offset still
               closes slowly.
      speed    r_l follows r_p at no more than max_rate (a reacquired ball or a filter restart becomes a ramp).
      stages   x1, x2, x3: three equal first-order lags, x_i' = w*(x_(i-1) - x_i), with x_0 = r_l.
      output   s = x3 + lead*(x2 - x3), rate s' = w*((x2 - x3) + lead*(x1 - 2*x2 + x3)).

    The output is r_l convolved with a kernel w^3 t e^(-wt) (lead/w + t(1 - lead)/2), which for lead in [0, 1]
    is non-negative and log-concave (lead 0: gamma of order 3; lead 1: order 2). Hence (Ibragimov's strong
    unimodality): a reference velocity with a single hump gives a set-point velocity with a single hump, a
    monotone reference gives a monotone set point, and the set point never overshoots a reference that has
    stopped. The mean delay behind the reference is (3 - lead)/w = response_s. The velocity is continuous; the
    acceleration is continuous and at most max_rate * w * (0.27 to 0.37) because only the reference speed is
    limited. Nothing inside the stages is clamped, so these properties hold at the limits too.

    Thread-safe: the planner sets the reference on frames, the serial sender samples line() every refresh.
    """

    def __init__(self, axis, response_s, lead, play_rad, relax_s, max_rate_rad_s, limit_rad, rate_limit_rad_s,
                 period_s, steady_s=.05, decay_s=.12):
        self.axis, self.lead, self.play, self.relax_s = axis, float(lead), float(play_rad), float(relax_s)
        self.steady_s, self.decay_s = float(steady_s), float(decay_s)
        self.max_rate, self.limit, self.rate_limit = float(max_rate_rad_s), float(limit_rad), float(rate_limit_rad_s)
        self.period = float(period_s)
        self.lock = threading.Lock()
        self.set_response(response_s)
        self.time_s = None  # inactive until restart()
        self.reference = None  # (frame time, angle there, rate, hold_until)
        self.frozen_s = None
        self.x1 = self.x2 = self.x3 = self.played = self.limited = 0.
        self.restarts = 0

    def set_response(self, response_s):
        """Mean delay behind the reference, (3 - lead)/w; the stages keep their state."""
        self.response_s = float(response_s)
        self.omega = (3. - self.lead) / self.response_s

    @property
    def active(self):
        return self.time_s is not None

    def restart(self, time_s, angle):
        """Start at rest at angle (the motor angle): every stage, the play and the speed limit."""
        with self.lock:
            self.time_s = float(time_s)
            self.x1 = self.x2 = self.x3 = self.played = self.limited = float(angle)
            self.frozen_s = None
            self.restarts += 1

    def set_reference(self, frame_s, angle, rate, hold_until_s):
        """A new frame: the estimate predicted to frame_s and its rate (rad, rad/s), extrapolated until hold_until_s.

        The generator first runs up to frame_s on the old reference, so the new one is only ever used forward."""
        with self.lock:
            self._advance(frame_s)
            self.reference = (float(frame_s), float(angle), float(rate), float(hold_until_s))
            self.frozen_s = None

    def freeze(self, time_s):
        """Stop predicting the reference forward from time_s (the target is lost): the set point eases to a stop."""
        with self.lock:
            if self.frozen_s is None:
                self.frozen_s = float(time_s)

    def reference_at(self, time_s):
        ref = self.reference
        if ref is None:
            return None
        frame, angle, rate, hold = ref
        d = max(0., min(time_s, hold, self.frozen_s if self.frozen_s is not None else time_s) - frame)  # never backwards
        if d > self.steady_s:
            d = self.steady_s + (self.decay_s * (1. - math.exp(-(d - self.steady_s) / self.decay_s)) if self.decay_s > 0 else 0.)
        return max(-self.limit, min(self.limit, angle + rate * d))

    def _advance(self, time_s):
        if self.time_s is None or time_s <= self.time_s:
            return
        if time_s - self.time_s > SMOOTH_CATCH_UP_S:  # after a long pause the reference has long been still
            self.time_s = time_s - SMOOTH_CATCH_UP_S
        play, relax = self.play, self.relax_s
        while self.time_s < time_s - 1e-9:
            h = min(SMOOTH_SUBSTEP_S, time_s - self.time_s)
            self.time_s += h
            r = self.reference_at(self.time_s)
            if r is None:
                r = self.played
            if r > self.played + play:
                self.played = r - play
            elif r < self.played - play:
                self.played = r + play
            elif relax > 0:
                self.played += (r - self.played) * (1. - math.exp(-h / relax))
            step = self.max_rate * h
            self.limited += max(-step, min(step, self.played - self.limited))
            # exact solution of the three stages over h with the input u held (no discretisation bias:
            # the reported rate is the true derivative of the set point)
            u, e, wh = self.limited, math.exp(-self.omega * h), self.omega * h
            y1, y2, y3 = self.x1 - u, self.x2 - u, self.x3 - u
            self.x1 = u + y1 * e
            self.x2 = u + (y2 + wh * y1) * e
            self.x3 = u + (y3 + wh * y2 + .5 * wh * wh * y1) * e

    def _output(self):
        w, lead = self.omega, self.lead
        x1, x2, x3, r = self.x1, self.x2, self.x3, self.limited
        angle = x3 + lead * (x2 - x3)
        rate = w * ((x2 - x3) + lead * (x1 - 2. * x2 + x3))
        accel = w * w * ((x1 - 2. * x2 + x3) + lead * (r - 3. * x1 + 3. * x2 - x3))
        return angle, rate, accel

    def sample(self, time_s):
        """(angle, rate, accel) of the set point at time_s; rate clipped to the board-safe rate limit."""
        with self.lock:
            self._advance(time_s)
            angle, rate, accel = self._output()
        angle = max(-self.limit, min(self.limit, angle))
        return angle, max(-self.rate_limit, min(self.rate_limit, rate)), accel

    @property
    def idle(self):
        """Arrived and nothing left to do: the reference no longer moves and every stage sits on it."""
        if self.time_s is None:
            return True
        r = self.reference_at(self.time_s)
        moving = self.reference is not None and self.reference[2] != 0 and self.frozen_s is None \
            and self.time_s < self.reference[3]
        settled = all(abs(v - self.limited) < SMOOTH_IDLE_RAD for v in (self.x1, self.x2, self.x3))
        return not moving and settled and abs(self.limited - self.played) < SMOOTH_IDLE_RAD and (
            r is None or abs(r - self.played) < SMOOTH_IDLE_RAD or self.relax_s == 0)

    def line(self, time_s):
        """(TARGET line at time_s, idle) for the serial sender's refresh."""
        angle, rate, _ = self.sample(time_s)
        with self.lock:
            idle = self.idle
        return format_target(self.axis, angle, 0. if idle else rate), idle

    def snapshot(self):
        with self.lock:
            r = self.reference_at(self.time_s) if self.time_s is not None else None
            return {'reference_rad': r, 'played_rad': self.played, 'limited_rad': self.limited,
                    'response_s': self.response_s, 'omega': self.omega, 'frozen': self.frozen_s is not None,
                    'restarts': self.restarts}


def format_target(axis, value, rate=None):
    """Exactly the line stm32h7_driver.GimbalDriver.target sends."""
    suffix = '' if rate is None else ' ' + format(float(rate), '.7g')
    return 'TARGET {} {}{}'.format(axis, format(float(value), '.7g'), suffix)


def read_input(row, config, now_s, lead_s=None):
    """(reason, values): reason None means the frame can drive the pan. lead_s overrides the configured lead."""
    lead_s = config.capture_lead_s if lead_s is None else lead_s
    angular = row.get('angular_motion') or {}
    if row.get('fresh') is False:
        return 'stale_frame', {}
    if angular.get('status') != 'available':
        return angular.get('reason') or 'angular_unavailable', {}
    bearing, camera_rate = angular.get('bearing_yaw_rad_filtered'), angular.get('yaw_rate_rad_s')
    capture = row.get('capture_monotonic_s')
    if config.capture_time == 'driver':
        # The V4L2 buffer time excludes decode and queue jitter; its lead must be measured for it.
        # Never fall back to the host read time: the two need different leads.
        capture = row.get('capture_driver_monotonic_s')
        if not _finite(capture):
            return 'driver_timestamp_missing', {}
    if not all(_finite(v) for v in (bearing, camera_rate, capture, now_s)):
        return 'invalid_numbers', {}
    if angular.get('timestamp_ms') != row.get('timestamp_ms'):
        return 'angular_timestamp_mismatch', {}
    horizon = (now_s - capture) + lead_s
    values = {'bearing_rad': bearing, 'camera_rate_rad_s': camera_rate, 'capture_monotonic_s': capture,
              'exposure_estimate_s': capture - lead_s, 'capture_lead_s': lead_s,
              'horizon_s': horizon, 'deadband': abs(bearing) < config.deadband_rad,
              'calibration_quality': angular.get('calibration_quality')}
    if now_s < capture:
        return 'clock_order', values
    if horizon > config.max_horizon_s:
        return 'prediction_horizon_exceeded', values
    return None, values


def position_command(config, target_now, rate, motor_now):
    clamped = []
    if abs(rate) > config.max_rate_rad_s:
        rate = math.copysign(config.max_rate_rad_s, rate)
        clamped.append('rate')
    # A gain below 1 moves only part of the way each frame: damping for the camera-to-command delay.
    angle = motor_now + config.correction_gain * (target_now - motor_now)
    low, high = motor_now - config.max_step_rad, motor_now + config.max_step_rad
    if not low <= angle <= high:
        angle = min(max(angle, low), high)
        clamped.append('step')
    if abs(angle) > config.limit_rad:
        angle = math.copysign(config.limit_rad, angle)
        clamped.append('soft_limit')
        if rate * angle > 0:  # the board would extrapolate past the limit
            rate = 0.
    return {'action': 'send', 'reason': 'tracking', 'command': format_target(config.axis, angle, rate),
            'angle_rad': angle, 'rate_rad_s': rate, 'clamped': clamped}


def velocity_command(config, target_now, rate, motor_now):
    clamped = []
    goal = target_now
    if abs(goal) > config.limit_rad:
        goal = math.copysign(config.limit_rad, goal)
        clamped.append('soft_limit')
        if rate * goal > 0:
            rate = 0.
    error = goal - motor_now
    omega = rate + config.velocity_gain * error
    if abs(omega) > config.max_rate_rad_s:
        omega = math.copysign(config.max_rate_rad_s, omega)
        clamped.append('rate')
    if abs(motor_now) >= config.limit_rad and omega * motor_now > 0:
        omega = 0.
        if 'soft_limit' not in clamped:
            clamped.append('soft_limit')
    return {'action': 'send', 'reason': 'tracking', 'command': format_target(config.axis, omega),
            'rate_rad_s': omega, 'error_rad': error, 'feed_forward_rad_s': rate, 'clamped': clamped}


def _hold(reason):
    return {'action': 'hold', 'reason': reason, 'command': None}


class PanBridge(object):
    """Per-frame planner for both paths.

    dry_run and observe never send. serial hands the active path's line to
    sender.submit(); acknowledgement happens on the sender's own thread.
    """

    def __init__(self, config, feedback=None, echo=None, mode='dry_run', sender=None, sign_check=None, link=None):
        if mode not in MODES:
            raise ValueError('Gimbal mode must be dry_run, observe or serial')
        if (mode == 'serial') != (sender is not None):
            raise ValueError('Only serial mode has a command sender')
        if mode != 'dry_run' and feedback is None:
            raise ValueError('observe and serial need real motor feedback')
        self.config, self.mode, self.sender, self.link = config, mode, sender, link
        self.feedback = feedback or FixedFeedback()
        self.echo = echo
        self.sign_check = sign_check
        self.smoother = TargetSmoother(config.smooth_tau_s, config.smooth_reset_s)
        self.kalman = BaseKalman(config.kalman_tau_s, config.kalman_sigma_rad, config.kalman_accel,
                                 config.smooth_reset_s, stop_sigma=config.kalman_stop_sigma,
                                 stop_keep=config.kalman_stop_keep, min_updates=config.kalman_min_updates)
        self.velocity_last = None  # (host monotonic s, rad/s) of the last velocity line
        self.ramp = None  # setpoint_mode ramp: {'t0', 'angle', 'rate', 'until'} of the last ramp
        self.ramp_last_s, self.ramp_interval_s = None, .12
        self.schedule_start_s, self.schedule_step = None, None
        self.smooth = (SmoothSetpoint(config.axis, config.smooth_response_s, config.smooth_lead, config.smooth_play_rad,
                                      config.smooth_relax_s, config.smooth_max_rate_rad_s, config.limit_rad,
                                      config.max_rate_rad_s, config.smooth_refresh_s, config.smooth_steady_s,
                                      config.kalman_tau_s)
                       if config.setpoint_mode == 'smooth' else None)
        self.smooth_last_usable_s = None
        self.still_history = deque()  # (exposure time, filtered base-frame angle) for the still test
        # Lead detection needs a motor history (observe/serial); dry-run's fixed angle carries no information.
        self.lead = (LeadEstimator(config.capture_lead_s)
                     if config.lead_detect != 'off' and hasattr(self.feedback, 'positions_at') else None)
        self.stats = dict((path, {'planned': 0, 'reasons': Counter(), 'clamps': Counter()}) for path in PATHS)
        self.submitted = 0

    @property
    def metadata(self):
        result = {'mode': self.mode, 'serial_opened': self.mode != 'dry_run', 'config': self.config.as_dict(),
                  'feedback': self.feedback.source, 'formula': FORMULA,
                  'firmware_extrapolate_s': FIRMWARE_EXTRAPOLATE_S,
                  'module_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
        if self.link is not None:
            result['link'] = self.link.metadata
        return result

    def start(self):
        """Begin feedback polling and, in serial mode, enable the axis."""
        if self.link is not None:
            self.link.start()

    def close(self):
        """Stop sending and polling; the link's close sends ESTOP."""
        if self.link is not None:
            self.link.close()

    def _base(self, reason, sequence=None, timestamp_ms=None, now_s=None):
        decision = {'mode': self.mode, 'sent': False, 'submitted': False, 'active_path': self.config.path,
                    'axis': self.config.axis, 'sequence': sequence, 'timestamp_ms': timestamp_ms,
                    'usable': reason is None, 'reason': reason or 'tracking',
                    'motor': self.feedback.snapshot(now_s)}
        if self.sign_check is not None:
            decision['sign_check'] = self.sign_check.result()
        return decision

    def _velocity_without_target(self, now_s, cause):
        last = self.velocity_last
        if last is None or last[1] == 0.:
            return _hold(cause)
        if now_s - last[0] < self.config.velocity_hold_s:
            return _hold('keep_last_velocity')
        self.velocity_last = (now_s, 0.)
        return {'action': 'send', 'reason': 'stop', 'cause': cause,
                'command': format_target(self.config.axis, 0.), 'rate_rad_s': 0., 'clamped': []}

    def _position_without_target(self, now_s, cause):
        """A frame without a usable target. By default the current ramp plays out until its hold time;
        ramp_hold_on_loss stops it where it is now, so a rate the filter got wrong (for example during a
        push of the camera) does not coast the set point away while the target cannot be seen."""
        if self.smooth is not None:
            return self._smooth_without_target(now_s, cause)
        ramp = self.ramp
        if not (self.config.setpoint_mode == 'ramp' and self.config.ramp_hold_on_loss and ramp is not None
                and now_s < ramp['until']):
            return _hold(cause)
        here = ramp_angle(ramp, now_s)
        self.ramp = dict(ramp, angle=here, rate=0., follow_rate=0., t0=now_s, t1=now_s, until=now_s)
        return {'action': 'send', 'reason': 'hold_on_loss', 'cause': cause,
                'command': format_target(self.config.axis, here, 0.), 'angle_rad': here, 'rate_rad_s': 0.,
                'clamped': []}

    def _smooth_without_target(self, now_s, cause):
        """setpoint_mode smooth, no usable target: the generator keeps running (the sender samples it). A lost
        target (hold on loss) freezes the reference where it is now, so the set point eases to a stop there
        instead of stopping abruptly; a repeated (stale) frame changes nothing."""
        gen = self.smooth
        if not gen.active:
            return _hold(cause)
        lost = cause != 'stale_frame'
        if lost and self.config.ramp_hold_on_loss:
            # a short loss (the detector misses a fast ball for a few frames) coasts on the decaying prediction
            # for smooth_loss_coast_s after the last usable frame, so the set point does not stop and restart
            last = self.smooth_last_usable_s
            gen.freeze(max(now_s, (last if last is not None else now_s) + self.config.smooth_loss_coast_s))
        angle, rate, _ = gen.sample(now_s)
        return {'action': 'send', 'reason': 'hold_on_loss' if lost and self.config.ramp_hold_on_loss else 'coast',
                'cause': cause, 'command': format_target(self.config.axis, angle, rate), 'angle_rad': angle,
                'rate_rad_s': rate, 'clamped': [], 'smooth': gen.snapshot()}

    def rate_trust(self):
        """Weight of the Kalman rate in the smooth reference: 0 until min_updates after a restart, then
        rising linearly to 1 over smooth_rate_fade updates (0: at once), so the rate never switches on in a step."""
        updates, start, fade = self.kalman.updates, self.config.kalman_min_updates, self.config.smooth_rate_fade
        if updates < start:
            return 0.
        return 1. if fade == 0 else min(1., (updates - start + 1.) / fade)

    def smooth_response_at(self, now_s):
        """(response s, schedule step or None) at now_s; the schedule clock starts at the first planned frame."""
        config = self.config
        if not config.smooth_schedule:
            return config.smooth_response_s, None
        if self.schedule_start_s is None:
            self.schedule_start_s = now_s
        schedule = config.smooth_schedule
        step = min(int(max(0., now_s - self.schedule_start_s) // config.gain_step_s), len(schedule) - 1)
        if step != self.schedule_step:
            self.schedule_step = step
            print('[response sweep] step {}/{}: smooth response {:g} ms for {:g} s'.format(
                step + 1, len(schedule), schedule[step] * 1000.,
                config.gain_step_s if step < len(schedule) - 1 else float('inf')), flush=True)
        return schedule[step], step

    def _smooth_command(self, now_s, exposure, motor_now):
        """setpoint_mode smooth: steer the generator with this frame's Kalman estimate, then sample it."""
        config, gen, kalman = self.config, self.smooth, self.kalman
        response, step = self.smooth_response_at(now_s)
        gen.set_response(response)
        trust = self.rate_trust()
        rate = max(-config.max_rate_rad_s, min(config.max_rate_rad_s, kalman.rate * trust))
        tau = config.kalman_tau_s
        horizon = max(0., now_s - exposure) * config.smooth_predict
        here = kalman.angle + rate * tau * (1. - math.exp(-horizon / tau))
        gen.set_reference(now_s, here, rate, now_s + config.ramp_hold_s)
        self.smooth_last_usable_s = now_s
        clamped = []
        if not gen.active:
            gen.restart(now_s, motor_now)
        else:
            here = gen.sample(now_s)[0]
            if abs(here - motor_now) > config.max_step_rad:
                gen.restart(now_s, motor_now)  # the motor did not follow; never wind the set point up
                clamped.append('restart')
        angle, rate_out, accel = gen.sample(now_s)
        if abs(angle) >= config.limit_rad:
            clamped.append('soft_limit')
        snapshot = gen.snapshot()
        snapshot.update(trust=trust, accel_rad_s2=accel)
        result = {'action': 'send', 'reason': 'tracking', 'command': format_target(config.axis, angle, rate_out),
                  'angle_rad': angle, 'rate_rad_s': rate_out, 'clamped': clamped, 'smooth': snapshot,
                  'response_s': response}
        if step is not None:
            result.update(gain_step=step, sweep_value=response)
        return result

    def _still_angle(self, time_s, angle):
        """Mean of the recent filtered angles if they span less than still_band over still_window, else None."""
        window = self.config.still_window_s
        if not window:
            return None
        history = self.still_history
        if history and not 0 < time_s - history[-1][0] <= self.config.smooth_reset_s:
            history.clear()
        history.append((time_s, angle))
        while history and time_s - history[0][0] > window:
            history.popleft()
        if len(history) < 3 or history[-1][0] - history[0][0] < .6 * window:
            return None
        angles = [a for _, a in history]
        return sum(angles) / len(angles) if max(angles) - min(angles) < self.config.still_band_rad else None

    def ramp_setpoint(self, now_s):
        """Where the host ramp has the set point now (its end point after 'until'), or None."""
        return None if self.ramp is None else ramp_angle(self.ramp, now_s)

    def correction_gain_at(self, now_s):
        """(gain, schedule step or None) at now_s; the schedule clock starts at the first planned frame."""
        config = self.config
        if not config.gain_schedule:
            return config.correction_gain, None
        if self.schedule_start_s is None:
            self.schedule_start_s = now_s
        step = min(int(max(0., now_s - self.schedule_start_s) // config.gain_step_s), len(config.gain_schedule) - 1)
        if step != self.schedule_step:
            self.schedule_step = step
            print('[gain sweep] step {}/{}: correction gain {:g} for {:g} s'.format(
                step + 1, len(config.gain_schedule), config.gain_schedule[step],
                config.gain_step_s if step < len(config.gain_schedule) - 1 else float('inf')), flush=True)
        return config.gain_schedule[step], step

    def _ramp_command(self, now_s, target_next, motor_now, follow_rate):
        config = self.config
        gain, step = self.correction_gain_at(now_s)
        if self.ramp_last_s is not None and 0 < now_s - self.ramp_last_s < .5:
            self.ramp_interval_s = .8 * self.ramp_interval_s + .2 * (now_s - self.ramp_last_s)
        self.ramp_last_s = now_s
        interval = min(max(self.ramp_interval_s, .05), .25)
        clamped = []
        start = self.ramp_setpoint(now_s)
        if start is None or abs(start - motor_now) > config.max_step_rad:
            if start is not None:
                clamped.append('restart')  # the motor did not follow; never wind the set point up
            start = motor_now
        start = max(-config.limit_rad, min(config.limit_rad, start))
        error = target_next - start
        # Soft dead zone: the first correction_deadband of every per-frame correction gets only the small
        # correction_deadband_gain (0: ignored), continuously (no mode switch, so no jump). A resting ball's
        # frame-to-frame jitter then moves almost nothing, while a steady offset inside the zone still closes.
        outside = math.copysign(max(0., abs(error) - config.correction_deadband_rad), error)
        goal = start + gain * outside + config.correction_deadband_gain * (error - outside)
        if abs(goal - start) > config.max_step_rad:
            goal = start + math.copysign(config.max_step_rad, goal - start)
            clamped.append('step')
        if abs(goal) > config.limit_rad:
            goal = math.copysign(config.limit_rad, goal)
            clamped.append('soft_limit')
        rate = (goal - start) / interval
        if abs(rate) > config.max_rate_rad_s:
            rate = math.copysign(config.max_rate_rad_s, rate)
            clamped.append('rate')
        # Catch-up segment for one frame interval, then only the target's own rate until 'until':
        # without new frames the set point must not keep the catch-up rate (it would overshoot).
        follow = max(-config.max_rate_rad_s, min(config.max_rate_rad_s, follow_rate))
        t1 = now_s + interval
        until = max(t1, now_s + config.ramp_hold_s)
        self.ramp = {'axis': config.axis, 'angle': start, 'rate': rate, 't0': now_s, 't1': t1,
                     'follow_rate': follow, 'until': until, 'limit': config.limit_rad,
                     'period': config.ramp_refresh_s}
        ramp = dict(self.ramp, goal_rad=goal, interval_s=interval)
        result = {'action': 'send', 'reason': 'tracking', 'command': format_target(config.axis, start, rate),
                  'angle_rad': start, 'rate_rad_s': rate, 'clamped': clamped, 'ramp': ramp, 'correction_gain': gain}
        if step is not None:
            result['gain_step'] = step
        return result

    def _finish(self, decision):
        decision['command'] = decision[self.config.path]['command']
        if self.sender is not None:
            if decision['command'] is not None:
                # smooth: the sender samples the generator itself every refresh; the line only wakes it.
                ramp = self.smooth if self.smooth is not None else decision[self.config.path].get('ramp')
                decision['submitted'] = (self.sender.submit(decision['command'], ramp) if ramp is not None
                                         else self.sender.submit(decision['command']))
                self.submitted += decision['submitted']
            decision['link'] = self.sender.snapshot()
        for path in PATHS:
            result, stats = decision[path], self.stats[path]
            stats['planned'] += result['action'] == 'send'
            stats['reasons'][result['reason']] += 1
            stats['clamps'].update(result.get('clamped', ()))
        if self.echo:
            self.echo(decision)
        return decision

    @property
    def lead_s(self):
        """Capture lead in use: detected (lead_detect on, once clear) or the configured fallback."""
        if self.lead is None:
            return self.config.capture_lead_s
        return self.lead.used_s(self.config.lead_detect == 'on')

    def lead_snapshot(self):
        if self.lead is None:
            return {'used_ms': self.config.capture_lead_s * 1000., 'source': 'configured',
                    'detect': self.config.lead_detect}
        result = self.lead.snapshot(self.config.lead_detect == 'on')
        result['detect'] = self.config.lead_detect
        return result

    def _feed_lead(self, values):
        if self.lead is None:
            return
        times = self.lead.query_times(values['capture_monotonic_s'])
        offset = self.config.sign * self.config.bearing_scale * values['bearing_rad']
        self.lead.add(values['capture_monotonic_s'], offset, self.feedback.positions_at(times))

    def update(self, row, now_s):
        reason, values = read_input(row, self.config, now_s, self.lead_s)
        if reason is None:
            exposure = values['exposure_estimate_s']
            motor_capture, motor_rate = self.feedback.at(exposure)
            motor_now = self.feedback.at(now_s)[0]
            if not all(_finite(v) for v in (motor_capture, motor_rate, motor_now)):
                reason = 'motor_feedback_unavailable'
        if self.sign_check is not None:
            if reason is None:
                self.sign_check.update(exposure, values['bearing_rad'], motor_capture)
            else:
                self.sign_check.interrupt()
        decision = self._base(reason, row.get('sequence'), row.get('timestamp_ms'), now_s)
        decision['input'] = values
        decision['ball'] = ball_info(row)
        if reason is None:
            decision['ball']['offset_rad'] = self.config.sign * self.config.bearing_scale * values['bearing_rad']
            self._feed_lead(values)
        elif self.lead is not None:
            self.lead.interrupt()
        decision['lead'] = self.lead_snapshot()
        if reason is not None:
            self.smoother.reset()
            decision['position'] = self._position_without_target(now_s, reason)
            decision['velocity'] = self._velocity_without_target(now_s, reason)
            return self._finish(decision)
        # bearing_scale corrects the photo-derived calibration on the rig (2026-11-11: a static ball and
        # a hand-turned pan gave d(bearing)/d(pan) = -1.13, i.e. bearings 12% too large in video mode).
        # The smooth generator's play band replaces the bearing deadband (whose 0.25 deg jump would reach it).
        deadband = values['deadband'] and self.smooth is None
        bearing = 0. if deadband else self.config.bearing_scale * values['bearing_rad']
        raw_angle = motor_capture + self.config.sign * bearing
        raw_rate = motor_rate + self.config.sign * values['camera_rate_rad_s']
        kalman = None
        if self.config.rate_mode == 'kalman':
            # Filter the base-frame angle itself; unusable frames do not reset it, gaps over
            # smooth_reset_s and gated jumps do. The camera-relative rate is not used.
            angle, smooth_rate, kalman = self.kalman.update(exposure, raw_angle)
            alpha = kalman['gain']
            kalman['rate_trusted'] = self.kalman.rate_trusted
            target_now, rate = self.kalman.predict(values['horizon_s'], self.config.max_rate_rad_s)
            if self.config.kalman_feed_forward == 'current':
                limit = self.config.max_rate_rad_s
                rate = max(-limit, min(limit, smooth_rate if self.kalman.rate_trusted else 0.))
            # Soft threshold: a still target's rate noise (about 9 deg/s std on the Nano) is not fed
            # forward; faster rates lose the deadband, continuously. The angle prediction is unchanged.
            band = self.config.kalman_ff_deadband_rad_s
            rate = math.copysign(max(0., abs(rate) - band), rate) if band else rate
            kalman['predicted_shift_rad'] = target_now - angle
        else:
            angle, smooth_rate, alpha = self.smoother.update(exposure, raw_angle, raw_rate)
            # rate_mode none: the noisy camera-relative rate neither extrapolates nor feeds forward.
            rate = smooth_rate if self.config.rate_mode == 'full' else 0.
            target_now = angle + rate * values['horizon_s']
        decision['feedback'] = {'source': self.feedback.source, 'capture_position_rad': motor_capture,
                                'capture_rate_rad_s': motor_rate, 'now_position_rad': motor_now,
                                'lookup': 'exposure_estimate = capture - capture_lead'}
        decision['target'] = {'raw_angle_rad': raw_angle, 'raw_rate_rad_s': raw_rate,
                              'smooth_angle_rad': angle, 'smooth_rate_rad_s': smooth_rate, 'used_rate_rad_s': rate,
                              'smoothing_alpha': alpha,
                              'predicted_angle_rad': target_now}
        if kalman is not None:
            decision['target']['kalman'] = kalman
        if self.smooth is not None:
            decision['position'] = self._smooth_command(now_s, exposure, motor_now)
        elif self.config.setpoint_mode == 'ramp':
            interval = min(max(self.ramp_interval_s, .05), .25)
            if kalman is not None:
                target_next = self.kalman.predict(values['horizon_s'] + interval, self.config.max_rate_rad_s)[0]
            else:
                target_next = target_now + rate * interval
            follow = rate
            still = self._still_angle(exposure, angle)
            if still is not None:
                # The filtered angle stayed inside still_band for still_window: aim at its recent mean and
                # stop feeding the rate forward, so per-frame jitter of a resting ball is not chased.
                target_next, follow = still, 0.
            decision['target']['still'] = still is not None
            decision['target']['next_frame_angle_rad'] = target_next
            decision['position'] = self._ramp_command(now_s, target_next, motor_now, follow)
        else:
            decision['position'] = position_command(self.config, target_now, rate, motor_now)
        decision['velocity'] = velocity_command(self.config, target_now, rate, motor_now)
        self.velocity_last = (now_s, decision['velocity']['rate_rad_s'])
        return self._finish(decision)

    def tick(self, now_s):
        """Call when no new frame arrived; only the velocity path needs a stop."""
        velocity = self._velocity_without_target(now_s, 'no_new_frames')
        if velocity['action'] != 'send':
            return None
        decision = self._base('no_new_frames', now_s=now_s)
        decision.update(usable=False, input={}, position=_hold('no_new_frames'), velocity=velocity)
        return self._finish(decision)

    def summary(self):
        result = {'mode': self.mode, 'active_path': self.config.path,
                  'submitted_commands': self.submitted,
                  'sent_commands': self.sender.snapshot()['acked'] if self.sender is not None else 0,
                  'paths': dict((path, {'planned': stats['planned'], 'reasons': dict(stats['reasons']),
                                        'clamps': dict(stats['clamps'])}) for path, stats in self.stats.items())}
        if self.sender is not None:
            result['link'] = self.sender.snapshot()
        if self.sign_check is not None:
            result['sign_check'] = self.sign_check.result()
        result['motor'] = self.feedback.snapshot()
        result['lead'] = self.lead_snapshot()
        return result


def ball_info(row):
    """Detection summary of a realtime row: selected confidence, best ball score and selection threshold."""
    selected = row.get('selected') or {}
    diagnostics = row.get('detector_diagnostics') or {}
    scores = [o.get('confidence') for o in diagnostics.get('model_observations') or ()
              if _finite(o.get('confidence'))]
    best = max(scores) if scores else diagnostics.get('raw_max_ball_score')
    return {'confidence': selected.get('confidence'), 'best_score': best if _finite(best) else None,
            'threshold': row.get('selection_threshold')}


def add_pan_arguments(parser):
    """Pan options shared by realtime.py, replay_preview.py and --replay."""
    parser.add_argument('--pan-path', choices=PATHS, default='position',
                        help='Active path: position needs firmware MODE POS, velocity needs MODE VEL')
    parser.add_argument('--pan-axis', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--pan-sign', type=int, choices=(1, -1), default=None,
                        help='+1 if a target right of centre needs motor-positive motion; '
                             'default +1 for dry-run/observe, required explicitly for serial')
    parser.add_argument('--pan-capture-lead-ms', type=float, default=0.,
                        help='Exposure-to-frame-time delay added to the prediction horizon; with '
                             '--pan-lead-detect it is the fallback until a detected lead is clear')
    parser.add_argument('--pan-lead-detect', choices=LEAD_DETECT_MODES, default='off',
                        help='Detect the capture lead from the run itself (observe/serial): report only prints '
                             'and records it, on also uses it once the evidence is clear')
    parser.add_argument('--pan-max-horizon-ms', type=float, default=500.)
    parser.add_argument('--pan-smooth-ms', type=float, default=0.,
                        help='Predict-then-blend smoothing time constant; 0 disables')
    parser.add_argument('--pan-velocity-gain', type=float, default=2.,
                        help='Velocity path angle-error gain, 1/s')
    parser.add_argument('--pan-velocity-hold-ms', type=float, default=100.,
                        help='Velocity path keeps its last rate this long without a target, then sends 0')
    parser.add_argument('--pan-max-step-deg', type=float, default=20.,
                        help='Position path: largest move from the current motor angle per update')
    parser.add_argument('--pan-max-rate-deg-s', type=float, default=math.degrees(6.),
                        help='Largest commanded rate; must not exceed the motor LIMIT speed in serial mode')
    parser.add_argument('--pan-rate-mode', choices=RATE_MODES, default='full',
                        help='none: ignore the camera-relative rate for prediction and feed-forward; '
                             'kalman: predict from a Kalman filter of the base-frame target angle')
    parser.add_argument('--pan-kalman-tau-ms', type=float, default=120.,
                        help='rate_mode kalman: the extrapolated rate decays with this time constant')
    parser.add_argument('--pan-kalman-sigma-deg', type=float, default=.2,
                        help='rate_mode kalman: measurement standard deviation of the target angle')
    parser.add_argument('--pan-kalman-accel', type=float, default=10.,
                        help='rate_mode kalman: white-acceleration process noise, rad^2/s^3')
    parser.add_argument('--pan-kalman-feed-forward', choices=KALMAN_FEED_FORWARD, default='decayed',
                        help='rate_mode kalman: rate sent with each TARGET; current keeps the board moving '
                             'between commands (it extrapolates for at most 100 ms)')
    parser.add_argument('--pan-kalman-stop-sigma', type=float, default=0.,
                        help='rate_mode kalman: a measurement this many sigmas behind the prediction, against '
                             'the rate, cuts the rate at once (sudden stop or deceleration); 0 disables')
    parser.add_argument('--pan-kalman-stop-keep', type=float, default=.3,
                        help='rate_mode kalman: fraction of the rate kept by a stop cut, [0, 1)')
    parser.add_argument('--pan-kalman-min-updates', type=int, default=0,
                        help='rate_mode kalman: after a filter restart, predict and feed forward no rate until '
                             'this many updates (a few noisy frames must not make the set point coast); 0 disables')
    parser.add_argument('--pan-bearing-scale', type=float, default=1.,
                        help='Multiply the calibrated bearing by this rig-measured factor before planning '
                             '(observe mode, static ball, hand-turned pan: -1/slope of bearing vs pan)')
    parser.add_argument('--pan-capture-time', choices=CAPTURE_TIMES, default='host',
                        help='Time the capture lead is measured from: host read completion or the V4L2 '
                             'buffer timestamp (excludes decode/queue jitter; needs its own lead)')
    parser.add_argument('--pan-setpoint-mode', choices=SETPOINT_MODES, default='motor',
                        help='Position path: motor restarts each TARGET from the motor angle; ramp keeps a '
                             'continuous set point that ramps to the next-frame prediction and is re-sent; smooth '
                             'runs a set-point generator that frames steer (one velocity hump per correction)')
    parser.add_argument('--pan-smooth-response-ms', type=float, default=170.,
                        help='setpoint_mode smooth: mean delay of the set point behind the ball estimate; longer is '
                             'smoother and less noisy but follows later')
    parser.add_argument('--pan-smooth-lead', type=float, default=1.,
                        help='setpoint_mode smooth: shape in [0, 1]; 1 responds fastest for a given smoothness, 0 '
                             'starts every correction more gently (an S-curve)')
    parser.add_argument('--pan-smooth-play-deg', type=float, default=.5,
                        help='setpoint_mode smooth: the estimate must move this far against the last direction '
                             'before the set point follows (no reversals smaller than twice this)')
    parser.add_argument('--pan-smooth-relax-ms', type=float, default=1000.,
                        help='setpoint_mode smooth: inside the play band the set point creeps toward the estimate '
                             'with this time constant, so a still ball ends up centred; 0 disables')
    parser.add_argument('--pan-smooth-max-rate-deg-s', type=float, default=90.,
                        help='setpoint_mode smooth: speed limit of the reference (also bounds the acceleration)')
    parser.add_argument('--pan-smooth-rate-fade', type=int, default=10,
                        help='setpoint_mode smooth: after a filter restart the Kalman rate fades in over this many '
                             'updates (after --pan-kalman-min-updates); 0 switches it on at once')
    parser.add_argument('--pan-smooth-predict', type=float, default=.7,
                        help='setpoint_mode smooth: fraction of the exposure-to-now horizon the estimate is predicted '
                             'over; less overshoots a stopping ball less but follows later')
    parser.add_argument('--pan-smooth-refresh-ms', type=float, default=20.,
                        help='setpoint_mode smooth: the serial sender samples the generator this often')
    parser.add_argument('--pan-smooth-loss-coast-ms', type=float, default=150.,
                        help='setpoint_mode smooth with --pan-ramp-hold-on-loss: a lost ball keeps the decaying '
                             'prediction this long after the last usable frame before the set point eases to a stop')
    parser.add_argument('--pan-smooth-steady-ms', type=float, default=50.,
                        help='setpoint_mode smooth: between frames the reference keeps the estimated speed this long, '
                             'then slows with the Kalman tau (a late frame does not make the set point slow down)')
    parser.add_argument('--pan-smooth-response-schedule', default='',
                        help='setpoint_mode smooth: comma-separated response times in ms used in turn for '
                             '--pan-gain-step-s each (a sweep scored by gain_sweep.py); empty uses '
                             '--pan-smooth-response-ms')
    parser.add_argument('--pan-correction-deadband-deg', type=float, default=0.,
                        help='setpoint_mode ramp: subtract this from |target - set point| before the correction gain '
                             '(soft dead zone against detector jitter of a resting ball)')
    parser.add_argument('--pan-correction-deadband-gain', type=float, default=0.,
                        help='setpoint_mode ramp: gain for the part of the error inside the dead zone, so a steady '
                             'offset still closes slowly; 0 leaves the set point up to one dead zone off the target')
    parser.add_argument('--pan-still-window-ms', type=float, default=0.,
                        help='setpoint_mode ramp: if the filtered target angle stays within --pan-still-band-deg '
                             'for this long, aim at its mean without feed-forward (0 disables)')
    parser.add_argument('--pan-still-band-deg', type=float, default=2.)
    parser.add_argument('--pan-gain-schedule', default='',
                        help='setpoint_mode ramp: comma-separated correction gains used in turn for --pan-gain-step-s '
                             'each (a gain sweep; the last one is kept); empty uses --pan-correction-gain')
    parser.add_argument('--pan-gain-step-s', type=float, default=20., help='Seconds per gain of --pan-gain-schedule')
    parser.add_argument('--pan-ramp-hold-ms', type=float, default=250.,
                        help='setpoint_mode ramp: keep ramping this long after the last frame, then hold')
    parser.add_argument('--pan-ramp-hold-on-loss', action='store_true',
                        help='setpoint_mode ramp: a frame without a usable target stops the ramp where it is '
                             'instead of letting it run on for the hold time')
    parser.add_argument('--pan-ramp-refresh-ms', type=float, default=40.,
                        help='setpoint_mode ramp: re-send period (the board extrapolates one TARGET <=100 ms)')
    parser.add_argument('--pan-kalman-ff-deadband-deg-s', type=float, default=0.,
                        help='rate_mode kalman: subtract this from |feed-forward rate| (soft threshold); '
                             'rate noise of a still target then sends 0')
    parser.add_argument('--pan-correction-gain', type=float, default=1.,
                        help='Position path: fraction of the angle error commanded per update, (0, 1]')
    parser.add_argument('--pan-limit-deg', type=float, default=85., help='Soft pan limit from the start angle')


def config_from_args(args):
    return PanConfig(axis=args.pan_axis, sign=1 if args.pan_sign is None else args.pan_sign,
                     sign_explicit=args.pan_sign is not None, path=args.pan_path,
                     capture_lead_s=args.pan_capture_lead_ms / 1000.,
                     max_horizon_s=args.pan_max_horizon_ms / 1000., smooth_tau_s=args.pan_smooth_ms / 1000.,
                     velocity_gain=args.pan_velocity_gain, velocity_hold_s=args.pan_velocity_hold_ms / 1000.,
                     max_step_rad=math.radians(args.pan_max_step_deg),
                     max_rate_rad_s=math.radians(args.pan_max_rate_deg_s), rate_mode=args.pan_rate_mode,
                     correction_gain=args.pan_correction_gain, limit_rad=math.radians(args.pan_limit_deg),
                     kalman_tau_s=args.pan_kalman_tau_ms / 1000.,
                     kalman_sigma_rad=math.radians(args.pan_kalman_sigma_deg), kalman_accel=args.pan_kalman_accel,
                     kalman_feed_forward=args.pan_kalman_feed_forward,
                     kalman_ff_deadband_rad_s=math.radians(args.pan_kalman_ff_deadband_deg_s),
                     kalman_stop_sigma=args.pan_kalman_stop_sigma, kalman_stop_keep=args.pan_kalman_stop_keep,
                     kalman_min_updates=args.pan_kalman_min_updates,
                     correction_deadband_gain=args.pan_correction_deadband_gain,
                     ramp_hold_on_loss=args.pan_ramp_hold_on_loss, lead_detect=args.pan_lead_detect,
                     bearing_scale=args.pan_bearing_scale, setpoint_mode=args.pan_setpoint_mode,
                     ramp_hold_s=args.pan_ramp_hold_ms / 1000., ramp_refresh_s=args.pan_ramp_refresh_ms / 1000.,
                     capture_time=args.pan_capture_time, still_window_s=args.pan_still_window_ms / 1000.,
                     still_band_rad=math.radians(args.pan_still_band_deg),
                     correction_deadband_rad=math.radians(args.pan_correction_deadband_deg),
                     gain_schedule=_gain_list(getattr(args, 'pan_gain_schedule', '')),
                     gain_step_s=getattr(args, 'pan_gain_step_s', 20.),
                     smooth_response_s=getattr(args, 'pan_smooth_response_ms', 170.) / 1000.,
                     smooth_lead=getattr(args, 'pan_smooth_lead', 1.),
                     smooth_play_rad=math.radians(getattr(args, 'pan_smooth_play_deg', .5)),
                     smooth_relax_s=getattr(args, 'pan_smooth_relax_ms', 1000.) / 1000.,
                     smooth_max_rate_rad_s=math.radians(getattr(args, 'pan_smooth_max_rate_deg_s', 90.)),
                     smooth_rate_fade=getattr(args, 'pan_smooth_rate_fade', 10),
                     smooth_predict=getattr(args, 'pan_smooth_predict', .7),
                     smooth_refresh_s=getattr(args, 'pan_smooth_refresh_ms', 20.) / 1000.,
                     smooth_schedule=tuple(v / 1000. for v in _gain_list(getattr(args, 'pan_smooth_response_schedule', ''))),
                     smooth_loss_coast_s=getattr(args, 'pan_smooth_loss_coast_ms', 150.) / 1000.,
                     smooth_steady_s=getattr(args, 'pan_smooth_steady_ms', 50.) / 1000.)


def _gain_list(text):
    try:
        return tuple(float(v) for v in str(text or '').replace(' ', '').split(',') if v)
    except ValueError:
        raise ValueError('Gain schedule must be comma-separated numbers, for example 0.2,0.3,0.4')


def _deg(value, places=2, signed=True):
    if not _finite(value):
        return '-'
    return ('{:+.%df}' % places if signed else '{:.%df}' % places).format(math.degrees(value)) + 'deg'


def format_decision(decision):
    """One readable line per planned frame: ball, error, angles, lead and the active command."""
    label = {'dry_run': 'pan dry-run', 'observe': 'pan observe', 'serial': 'pan SERIAL'}[decision['mode']]
    ball = decision.get('ball') or {}
    motor = (decision.get('feedback') or {}).get('now_position_rad', (decision.get('motor') or {}).get('position_rad'))
    lead = decision.get('lead') or {}
    lead_text = 'lead {:.0f}ms {}'.format(lead['used_ms'], lead.get('source', '')) if 'used_ms' in lead else ''
    active = decision[decision['active_path']]
    command = active['command'] or 'hold'
    if not decision['usable']:
        best, threshold = ball.get('best_score'), ball.get('threshold')
        seen = ('best {:.2f} < {:.2f}'.format(best, threshold) if _finite(best) and _finite(threshold) and best < threshold
                else 'best {:.2f}'.format(best) if _finite(best) else 'no detection')
        parts = ['NO TARGET {} ({})'.format(decision['reason'], seen), 'motor ' + _deg(motor),
                 '{}{}'.format(command, ' at ' + _deg(active['angle_rad']) if 'angle_rad' in active else ''), lead_text]
    else:
        target = decision['target']
        error = target['smooth_angle_rad'] - motor if _finite(motor) else None
        events = []
        kalman = target.get('kalman') or {}
        if kalman.get('reset'):
            events.append('filter restart: ' + kalman['reset'])
        if kalman.get('stop_cut'):
            events.append('stop cut')
        if kalman and not kalman.get('rate_trusted', True):
            events.append('rate withheld')
        events.extend('clamp ' + name for name in active.get('clamped', ()))
        parts = ['ball conf {:.2f} off-centre {}'.format(ball['confidence'], _deg(ball.get('offset_rad')))
                 if _finite(ball.get('confidence')) else 'off-centre ' + _deg(ball.get('offset_rad')),
                 'ball at {} moving {:+.1f}deg/s'.format(_deg(target['smooth_angle_rad']),
                                                       math.degrees(target['smooth_rate_rad_s'])),
                 'set {} motor {} error {}'.format(_deg(active.get('angle_rad')), _deg(motor), _deg(error)),
                 lead_text, ('*' + FIRMWARE_MODE[decision['active_path']] + ' ' + command)] + events
    return '[{}] #{} {}'.format(label, decision['sequence'], ' | '.join(part for part in parts if part))


def echo_decision(decision):
    print(format_decision(decision), flush=True)


def _median(values):
    ordered = sorted(values)
    if not ordered:
        return None
    middle = len(ordered) // 2
    return ordered[middle] if len(ordered) % 2 else (ordered[middle - 1] + ordered[middle]) / 2.


def _degrees_range(values):
    return None if not values else [math.degrees(min(values)), math.degrees(max(values))]


def replay(records, config, output=None, show=3):
    """Plan every frame of a saved realtime record; return a summary dict."""
    bridge = PanBridge(config)
    decisions = []
    with Path(records).open() as handle:
        for line in handle:
            row = json.loads(line)
            if 'capture_monotonic_s' not in row:
                continue
            age_ms = row.get('host_frame_age_ms')
            # realtime.fresh_state measured host_frame_age_ms at processing completion
            now_s = row['capture_monotonic_s'] + (age_ms / 1000. if _finite(age_ms) else 0.)
            decisions.append(bridge.update(row, now_s))
    if output is not None:
        with Path(output).open('x') as handle:
            for decision in decisions:
                handle.write(json.dumps(decision, allow_nan=False) + '\n')
    tracking = [d for d in decisions if d['usable']]
    summary = bridge.summary()
    summary.update(records=str(records), frames=len(decisions), usable_frames=len(tracking),
                   config=config.as_dict(),
                   horizon_ms_median=None if not tracking else _median([d['input']['horizon_s'] for d in tracking]) * 1000.)
    summary['paths']['position'].update(
        angle_deg_range=_degrees_range([d['position']['angle_rad'] for d in tracking]),
        rate_deg_s_range=_degrees_range([d['position']['rate_rad_s'] for d in tracking]),
        examples=[d['position']['command'] for d in tracking[:show]])
    summary['paths']['velocity'].update(
        rate_deg_s_range=_degrees_range([d['velocity']['rate_rad_s'] for d in tracking]),
        examples=[d['velocity']['command'] for d in decisions if d['velocity']['command']][:show])
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--replay', type=Path, required=True, help='realtime.py JSONL record')
    parser.add_argument('--output', type=Path, help='New JSONL file for every decision')
    parser.add_argument('--show', type=int, default=3, help='Example command lines per path in the summary')
    add_pan_arguments(parser)
    args = parser.parse_args(argv)
    try:
        config = config_from_args(args)
    except ValueError as error:
        parser.error(str(error))
    if args.output is not None and args.output.exists():
        parser.error('Choose a new --output file')
    summary = replay(args.replay, config, args.output, args.show)
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == '__main__':
    main()
