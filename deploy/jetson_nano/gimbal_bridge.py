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
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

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
}


def _finite(value):
    return (not isinstance(value, bool) and isinstance(value, (int, float))
            and math.isfinite(value))


class PanConfig(object):
    """Validated pan settings: radians, rad/s and seconds."""

    def __init__(self, axis=1, sign=1, path='position', capture_lead_s=0., max_horizon_s=.5,
                 deadband_rad=math.radians(.25), max_rate_rad_s=6., max_step_rad=math.radians(20.),
                 limit_rad=math.radians(85.), smooth_tau_s=0., smooth_reset_s=.5,
                 velocity_gain=2., velocity_hold_s=.1, sign_explicit=False, rate_mode='full',
                 correction_gain=1.):
        if isinstance(axis, bool) or axis not in (1, 2, 3):
            raise ValueError('Pan axis must be 1, 2 or 3')
        if isinstance(sign, bool) or sign not in (1, -1):
            raise ValueError('Pan sign must be +1 or -1')
        if path not in PATHS:
            raise ValueError('Pan path must be position or velocity')
        if rate_mode not in ('full', 'none'):
            raise ValueError('Pan rate mode must be full or none')
        if not _finite(correction_gain) or not 0 < correction_gain <= 1:
            raise ValueError('Correction gain must be in (0, 1]')
        self.rate_mode, self.correction_gain = rate_mode, float(correction_gain)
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
                  'rate_mode': self.rate_mode, 'correction_gain': self.correction_gain}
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


def format_target(axis, value, rate=None):
    """Exactly the line stm32h7_driver.GimbalDriver.target sends."""
    suffix = '' if rate is None else ' ' + format(float(rate), '.7g')
    return 'TARGET {} {}{}'.format(axis, format(float(value), '.7g'), suffix)


def read_input(row, config, now_s):
    """(reason, values): reason None means the frame can drive the pan."""
    angular = row.get('angular_motion') or {}
    if row.get('fresh') is False:
        return 'stale_frame', {}
    if angular.get('status') != 'available':
        return angular.get('reason') or 'angular_unavailable', {}
    bearing, camera_rate = angular.get('bearing_yaw_rad_filtered'), angular.get('yaw_rate_rad_s')
    capture = row.get('capture_monotonic_s')
    if not all(_finite(v) for v in (bearing, camera_rate, capture, now_s)):
        return 'invalid_numbers', {}
    if angular.get('timestamp_ms') != row.get('timestamp_ms'):
        return 'angular_timestamp_mismatch', {}
    horizon = (now_s - capture) + config.capture_lead_s
    values = {'bearing_rad': bearing, 'camera_rate_rad_s': camera_rate, 'capture_monotonic_s': capture,
              'exposure_estimate_s': capture - config.capture_lead_s,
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
        self.velocity_last = None  # (host monotonic s, rad/s) of the last velocity line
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

    def _finish(self, decision):
        decision['command'] = decision[self.config.path]['command']
        if self.sender is not None:
            if decision['command'] is not None:
                decision['submitted'] = self.sender.submit(decision['command'])
                self.submitted += decision['submitted']
            decision['link'] = self.sender.snapshot()
        for path in PATHS:
            result, stats = decision[path], self.stats[path]
            stats['planned'] += result['action'] == 'send'
            stats['reasons'][result['reason']] += 1
            stats['clamps'].update(result.get('clamped', ()))
        if self.echo and any(decision[path]['action'] == 'send' for path in PATHS):
            self.echo(decision)
        return decision

    def update(self, row, now_s):
        reason, values = read_input(row, self.config, now_s)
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
        if reason is not None:
            self.smoother.reset()
            decision['position'] = _hold(reason)
            decision['velocity'] = self._velocity_without_target(now_s, reason)
            return self._finish(decision)
        bearing = 0. if values['deadband'] else values['bearing_rad']
        raw_angle = motor_capture + self.config.sign * bearing
        raw_rate = motor_rate + self.config.sign * values['camera_rate_rad_s']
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
        return result


def add_pan_arguments(parser):
    """Pan options shared by realtime.py, replay_preview.py and --replay."""
    parser.add_argument('--pan-path', choices=PATHS, default='position',
                        help='Active path: position needs firmware MODE POS, velocity needs MODE VEL')
    parser.add_argument('--pan-axis', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--pan-sign', type=int, choices=(1, -1), default=None,
                        help='+1 if a target right of centre needs motor-positive motion; '
                             'default +1 for dry-run/observe, required explicitly for serial')
    parser.add_argument('--pan-capture-lead-ms', type=float, default=0.,
                        help='Unmeasured exposure-to-host-read delay added to the prediction horizon')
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
    parser.add_argument('--pan-rate-mode', choices=('full', 'none'), default='full',
                        help='none: ignore the camera-relative rate for prediction and feed-forward')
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
                     correction_gain=args.pan_correction_gain, limit_rad=math.radians(args.pan_limit_deg))


def echo_decision(decision):
    active = decision['active_path']
    parts = []
    for path in PATHS:
        result = decision[path]
        text = result['command'] or 'hold ' + result['reason']
        parts.append(('*' if path == active else '') + FIRMWARE_MODE[path] + ' ' + text)
    values = decision.get('input') or {}
    detail = '' if 'bearing_rad' not in values else '  (bearing {:+.2f} deg, camera rate {:+.1f} deg/s, horizon {:.0f} ms)'.format(
        math.degrees(values['bearing_rad']), math.degrees(values['camera_rate_rad_s']), values['horizon_s'] * 1000.)
    label = {'dry_run': 'pan dry-run', 'observe': 'pan observe', 'serial': 'pan SERIAL'}[decision['mode']]
    print('[{}] seq {}  {}{}'.format(label, decision['sequence'], ' | '.join(parts), detail), flush=True)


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
