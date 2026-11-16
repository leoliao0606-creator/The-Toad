"""Closed-loop pan simulator and planner replay: test set-point modes without the camera or the motor.

    python3 pan_sim.py sim                       # every scenario, tuned (ramp) vs smooth
    python3 pan_sim.py sim --scenario stop --preset smooth --set pan_smooth_response_ms=120
    python3 pan_sim.py replay ~/Downloads/gh5_runs/records/gh5-live-<time>.jsonl --preset smooth

sim: the real planner (gimbal_bridge.PanBridge) and the real serial sender logic (gimbal_link.CommandSender,
driven by a simulated clock) close the loop through a model of the rig:

  ball      a scenario: steps with holds, a sudden stop, continuous swings, a random hand, a still ball, a
            fast move above the speed limit, or steps with the ball lost and found again
  camera    exposures at 60 fps, of which keep_fraction become rows (spacing 17-33 ms as on the Nano); the
            row is read lead_s after exposure (V4L2 time) and planned read_s + vision_s later
  bearing   (ball - camera)/bearing_scale plus white noise (more when the ball moves in the image) and a
            slowly varying tracker error; the planner's lead and bearing scale may differ from the rig's,
            so the camera's own motion leaks into the ball estimate as it does on the rig
  serial    one line in flight at a time, OK after 5-12 ms; the board extrapolates each TARGET rate <=100 ms
  motor     follows the board set point after dead_s with time constant motor_tau_s (about 40 ms in all, as
            measured); flex_s2 bends the camera against the motor's acceleration; POS polled at 50 Hz

replay: feeds a recorded run's rows to the planner at their recorded times, with the recorded motor angles
as feedback (so the base-frame ball angle is the recorded one), and samples the serial sender between
rows. Open loop: what the planner would have commanded on that run's real noise.

Both report velocity humps per move (pan_smoothness.py) of the commanded set point and of the motor, for
the ball itself as a reference (a hand that pushes twice has two humps), plus overshoot, reversals and
camera motion at holds, tracking error, and acceleration. tests/test_pan_sim.py runs the scenarios.
"""
import argparse
import bisect
import importlib.util
import json
import math
from pathlib import Path
import random

DEG = math.degrees(1.)
RAD = math.radians(1.)


def _sibling(name):
    spec = importlib.util.spec_from_file_location('pan_sim_' + name, str(Path(__file__).with_name(name + '.py')))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bridge = _sibling('gimbal_bridge')
link = _sibling('gimbal_link')
smoothness = _sibling('pan_smoothness')

# Planner settings of run_live.sh presets (the launcher's defaults plus the preset's), as CLI arguments.
COMMON = ['--pan-sign', '1', '--pan-capture-time', 'driver', '--pan-capture-lead-ms', '85', '--pan-bearing-scale', '0.80',
          '--pan-rate-mode', 'kalman', '--pan-kalman-feed-forward', 'current', '--pan-max-step-deg', '10',
          '--pan-max-rate-deg-s', '120', '--pan-kalman-stop-sigma', '3', '--pan-kalman-min-updates', '5',
          '--pan-ramp-hold-on-loss', '--pan-ramp-hold-ms', '250', '--pan-lead-detect', 'off']
PRESETS = {
    'tuned': COMMON + ['--pan-setpoint-mode', 'ramp', '--pan-correction-gain', '0.45', '--pan-correction-deadband-deg', '1.5',
                       '--pan-correction-deadband-gain', '0.05', '--pan-ramp-refresh-ms', '40'],
    'smooth': COMMON + ['--pan-setpoint-mode', 'smooth', '--pan-kalman-sigma-deg', '0.4', '--pan-kalman-accel', '5'],
}


def config_for(preset='smooth', overrides=None):
    """PanConfig of a preset; overrides {'pan_smooth_response_ms': 120, ...} as argparse destinations."""
    parser = argparse.ArgumentParser()
    bridge.add_pan_arguments(parser)
    args = parser.parse_args(PRESETS[preset])
    for key, value in (overrides or {}).items():
        if not hasattr(args, key):
            raise ValueError('Unknown planner setting ' + key)
        setattr(args, key, value)
    return bridge.config_from_args(args)


class Rig(object):
    def __init__(self, **kw):
        self.lead_s = kw.pop('lead_s', .092)               # exposure -> V4L2 time (the planner assumes 85 ms)
        self.bearing_scale = kw.pop('bearing_scale', .81)  # true scale (the planner assumes 0.80)
        self.read_s, self.vision_s, self.jitter_s = kw.pop('read_s', .034), kw.pop('vision_s', .007), kw.pop('jitter_s', .005)
        self.fps, self.keep_fraction = kw.pop('fps', 60.), kw.pop('keep_fraction', .8)
        self.noise_deg, self.blur = kw.pop('noise_deg', .03), kw.pop('blur_per_deg_s', .003)
        self.drift_deg, self.drift_corr = kw.pop('drift_deg', .05), kw.pop('drift_corr', .9)
        self.motor_tau_s, self.dead_s = kw.pop('motor_tau_s', .03), kw.pop('dead_s', .01)
        self.flex_s2 = kw.pop('flex_s2', .0005)            # camera bends 0.5 deg per 1000 deg/s^2
        self.ack_s = kw.pop('ack_s', (.005, .012))
        self.poll_s = kw.pop('poll_s', .02)
        if kw:
            raise ValueError('Unknown rig settings: ' + ', '.join(sorted(kw)))


def min_jerk(t, start, duration, a, b):
    if t <= start:
        return a
    if t >= start + duration:
        return b
    x = (t - start) / duration
    return a + (b - a) * (10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5)


class Path_(object):
    """Piecewise ball path: [(start s, duration s, from deg, to deg)] of min-jerk moves, held in between."""

    def __init__(self, moves, start_deg=0.):
        self.moves = sorted(moves)
        self.start_deg = start_deg

    def __call__(self, t):
        angle = self.start_deg
        for start, duration, a, b in self.moves:
            if t < start:
                return angle
            angle = min_jerk(t, start, duration, a, b)
        return angle


def scenario(name, seed=0):
    """(ball angle function of t in deg, duration s, lost spans [(start, end)])."""
    rng = random.Random(seed)
    if name == 'steps':
        moves, t, angle = [], 1.5, 0.
        for k in range(8):
            target = 12. if k % 2 == 0 else -12.
            moves.append((t, .6, angle, target))
            angle, t = target, t + .6 + 1.4
        return Path_(moves), t + .5, []
    if name == 'stop':  # constant speed, then a sudden stop: the prediction overshoots
        def ball(t):
            cycle = (t - 1.) % 3.
            k = int(max(0., t - 1.) // 3.)
            base = -15. if k % 2 == 0 else 15.
            direction = 1. if k % 2 == 0 else -1.
            if t < 1.:
                return -15.
            speed = 37.5  # 30 deg in 0.8 s, then held for 2.2 s
            return base + direction * min(cycle, .8) * speed
        return ball, 13., []
    if name == 'swings':
        return (lambda t: 12. * math.sin(2 * math.pi * .5 * max(0., t - 1.))), 13., []
    if name == 'hand':
        moves, t, angle = [], 1., 0.
        while t < 28.:
            target = max(-30., min(30., angle + rng.choice((-1, 1)) * rng.uniform(3., 22.)))
            duration = rng.uniform(.3, 1.2)
            moves.append((t, duration, angle, target))
            angle, t = target, t + duration + rng.uniform(.2, 1.8)
        return Path_(moves), t + 1., []
    if name == 'still':
        return (lambda t: 3.), 10., []
    if name == 'fast':
        moves, t, angle = [], 1., 0.
        for k in range(5):
            target = 30. if k % 2 == 0 else -10.
            moves.append((t, .4, angle, target))
            angle, t = target, t + .4 + 1.6
        return Path_(moves), t + .5, []
    if name == 'loss':
        moves, t, angle, lost = [], 1.5, 0., []
        for k in range(8):
            target = 12. if k % 2 == 0 else -12.
            moves.append((t, .6, angle, target))
            if k % 2:
                lost.append((t + .1, t + .45))  # lost while it moves: found again 8 deg further on
            else:
                lost.append((t + 1.2, t + 1.5))  # lost while it is held
            angle, t = target, t + .6 + 1.4
        return Path_(moves), t + .5, lost
    raise ValueError('Unknown scenario ' + name)


SCENARIOS = ('steps', 'stop', 'swings', 'hand', 'still', 'fast', 'loss')


class Feedback(object):
    """The planner's view of the motor: POS samples in a gimbal_link.PositionHistory."""
    source = 'pan_sim'

    def __init__(self):
        self.history = link.PositionHistory(max_samples=100000)

    def at(self, t):
        return self.history.at(t)

    def positions_at(self, times):
        return self.history.positions_at(times)

    def snapshot(self, now_s=None):
        latest = self.history.latest()
        return {'source': self.source, 'position_rad': latest[1] if latest else None,
                'rate_rad_s': latest[2] if latest else None, 'age_s': None, 'enabled': True, 'fault': 'NONE',
                'failure': None}


class Link(object):
    """The serial line: gimbal_link.CommandSender's scheduling on a simulated clock, one line in flight."""

    def __init__(self, clock, rng, ack_s):
        self.sender = link.CommandSender(driver=None, clock=clock)
        self.clock, self.rng, self.ack_s = clock, rng, ack_s
        self.active, self.busy_until = None, -1.
        self.lines, self.whens = [], []  # (effective time, angle rad, rate rad/s); the effective times

    def step(self):
        now = self.clock()
        if now < self.busy_until:
            return
        with self.sender.condition:
            line, refreshed, self.active, submitted = self.sender._next_line(self.active)
        if line is None:
            return
        parts = line.split()
        self.lines.append((now + .001, float(parts[2]), float(parts[3]) if len(parts) > 3 else 0.))
        self.whens.append(now + .001)
        self.busy_until = now + self.rng.uniform(*self.ack_s)

    def setpoint(self, t):
        """Board set point (rad) and rate at t: the newest effective line extrapolated <=100 ms."""
        i = bisect.bisect_right(self.whens, t) - 1
        if i < 0:
            return None, 0.
        when, angle, rate = self.lines[i]
        age = t - when
        return angle + rate * min(age, .1), rate if age < .1 else 0.


def _row(sequence, exposure, rig, config_lead_s, bearing, available, now):
    driver = exposure + rig.lead_s
    read = driver + rig.read_s
    angular = {'status': 'available' if available else 'unavailable',
               'reason': 'observed_filtered_motion' if available else 'no_target', 'timestamp_ms': sequence * 10.,
               'bearing_yaw_rad_filtered': bearing, 'yaw_rate_rad_s': 0., 'calibration_quality': 'pan_sim'}
    return {'sequence': sequence, 'timestamp_ms': sequence * 10., 'capture_monotonic_s': read,
            'capture_driver_monotonic_s': driver, 'fresh': True, 'host_frame_age_ms': (now - read) * 1000.,
            'angular_motion': angular}


def simulate(config, name='steps', seed=0, rig=None, duration=None, dt=.001):
    """Run one scenario in closed loop; returns the recorded signals (deg, deg/s) and the metrics."""
    rig = rig or Rig()
    rng = random.Random(1000 + seed)
    ball_fn, length, lost = scenario(name, seed)
    length = duration or length
    clock_now = [0.]
    clock = lambda: clock_now[0]  # noqa: E731
    feedback = Feedback()
    line = Link(clock, rng, rig.ack_s)
    planner = bridge.PanBridge(config, feedback=feedback, mode='serial', sender=line.sender)
    # camera rows: exposure every 1/fps, kept with keep_fraction, planned in time order
    rows, t, seq = [], .3, 0
    while t < length:
        if rng.random() < rig.keep_fraction:
            rows.append((t + rig.lead_s + rig.read_s + rig.vision_s + rng.uniform(0., rig.jitter_s), t, seq))
            seq += 1
        t += 1. / rig.fps
    rows.sort()
    motor = m_rate = 0.
    history = []  # (t, motor rad, camera rad) every dt, for the exposure lookups
    drift, next_poll, row_index = 0., 0., 0
    out = {'t': [], 'ball': [], 'set': [], 'set_rate': [], 'motor': [], 'motor_rate': [], 'camera': []}
    steps = int(length / dt)
    acc = 0.
    for k in range(steps + 1):
        now = k * dt
        clock_now[0] = now
        # motor: dead time, first-order lag; camera = motor bent against the acceleration
        target, _ = line.setpoint(now - rig.dead_s)
        if target is not None:
            new = motor + (target - motor) * (1. - math.exp(-dt / rig.motor_tau_s))
            new_rate = (new - motor) / dt
            acc = (new_rate - m_rate) / dt * .1 + acc * .9  # 10 ms smoothing of the acceleration
            motor, m_rate = new, new_rate
        camera = motor - rig.flex_s2 * acc
        history.append((now, motor, camera))
        if now >= next_poll:
            feedback.history.add(now, motor, m_rate)
            next_poll += rig.poll_s
        while row_index < len(rows) and rows[row_index][0] <= now:
            _, exposure, sequence = rows[row_index]
            row_index += 1
            index = min(len(history) - 1, int(round(exposure / dt)))
            cam = history[index][2]
            ball = ball_fn(exposure) * RAD
            speed = abs(ball_fn(exposure + .005) - ball_fn(exposure - .005)) / .01  # deg/s in the base frame
            drift = rig.drift_corr * drift + math.sqrt(1 - rig.drift_corr ** 2) * rng.gauss(0., rig.drift_deg)
            noise = rng.gauss(0., rig.noise_deg + rig.blur * speed) + drift
            bearing = ((ball - cam) + noise * RAD) / rig.bearing_scale
            available = not any(a <= exposure <= b for a, b in lost)
            planner.update(_row(sequence, exposure, rig, config.capture_lead_s, bearing, available, now), now)
        line.step()
        if k % 5 == 0:
            s, s_rate = line.setpoint(now)
            out['t'].append(now)
            out['ball'].append(ball_fn(now))
            out['set'].append(s * DEG if s is not None else float('nan'))
            out['set_rate'].append(s_rate * DEG if s is not None else float('nan'))
            out['motor'].append(motor * DEG)
            out['motor_rate'].append(m_rate * DEG)
            out['camera'].append(camera * DEG)
    out['lines'] = len(line.lines)
    out['metrics'] = evaluate(out, lost)
    out['scenario'], out['lost'] = name, lost
    return out


def _derivative(times, values, window_s=.04):
    half = max(1, int(round(window_s / (times[1] - times[0]) / 2.)))
    out = []
    for i in range(len(values)):
        lo, hi = max(0, i - half), min(len(values) - 1, i + half)
        if hi == lo or not all(math.isfinite(v) for v in values[lo:hi + 1]):
            out.append(float('nan'))
            continue
        ts, vs = times[lo:hi + 1], values[lo:hi + 1]
        mt, mv = sum(ts) / len(ts), sum(vs) / len(vs)
        den = sum((x - mt) ** 2 for x in ts)
        out.append(sum((x - mt) * (y - mv) for x, y in zip(ts, vs)) / den)
    return out


def _p(values, q):
    finite = sorted(abs(v) for v in values if math.isfinite(v))
    return finite[min(len(finite) - 1, int(q * (len(finite) - 1)))] if finite else None


def holds(times, ball, min_s=.8, still_deg_s=.5):
    """[(start index, end index, direction of the move before)] of the spans where the ball stays still."""
    spans, begin, last_dir = [], None, 0
    for i in range(1, len(times)):
        speed = (ball[i] - ball[i - 1]) / (times[i] - times[i - 1])
        if abs(speed) < still_deg_s:
            if begin is None:
                begin, direction = i, last_dir
        else:
            last_dir = 1 if speed > 0 else -1
            if begin is not None and times[i - 1] - times[begin] >= min_s:
                spans.append((begin, i - 1, direction))
            begin = None
    if begin is not None and times[-1] - times[begin] >= min_s:
        spans.append((begin, len(times) - 1, direction))
    return spans


def evaluate(out, lost=()):
    t = out['t']
    result = {name: smoothness.analyse(t, out[key]) for name, key in
              (('commanded', 'set_rate'), ('motor', 'motor_rate'))}
    ball_rate = _derivative(t, out['ball'], .01)
    result['ball'] = smoothness.analyse(t, ball_rate)
    errors = [b - c for b, c in zip(out['ball'], out['camera']) if math.isfinite(c)]
    result['rms_error_deg'] = math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else None
    result['on_target_pct'] = 100. * sum(abs(e) <= 2. for e in errors) / len(errors) if errors else None
    over, reversals, settle, still_rms = [], 0, [], []
    for begin, end, direction in holds(t, out['ball']):
        final = out['ball'][end]
        if not direction or any(a <= t[end] and b >= t[begin] for a, b in lost):
            continue  # the start (the camera first swings onto the ball) and holds with the ball lost
        camera = out['camera'][begin:end + 1]
        if direction:
            over.append(max(0., max((c - final) * direction for c in camera)))
        rates = out['motor_rate'][begin + 40:end + 1]  # after the first 0.2 s of the hold
        signs = [1 if r > 1. else -1 if r < -1. else 0 for r in rates]
        signs = [s for s in signs if s]
        reversals += sum(1 for a, b in zip(signs, signs[1:]) if a != b)
        settle.append(abs(out['camera'][end] - final))
        tail = camera[len(camera) // 2:]
        mean = sum(tail) / len(tail)
        still_rms.append(math.sqrt(sum((c - mean) ** 2 for c in tail) / len(tail)))
    result['holds'] = len(over)
    result['overshoot_deg_max'] = max(over) if over else None
    result['overshoot_deg_median'] = sorted(over)[len(over) // 2] if over else None
    result['hold_reversals'] = reversals
    result['settle_error_deg_max'] = max(settle) if settle else None
    result['hold_motion_rms_deg'] = max(still_rms) if still_rms else None
    accel = _derivative(t, out['set_rate'])
    result['commanded_accel_p99'] = _p(accel, .99)
    result['commanded_accel_max'] = _p(accel, 1.)
    result['motor_accel_p99'] = _p(_derivative(t, out['motor_rate']), .99)
    return result


def replay(records, config, dt=.001):
    """Open-loop replay of a recorded run: the commanded set point this planner would have sent."""
    records = Path(records)
    motor = smoothness.read_motor(str(records) + '.motor.jsonl')
    if not motor:
        raise ValueError('{} has no .motor.jsonl beside it'.format(records))
    feedback = Feedback()
    for t, p, r in motor:
        feedback.history.add(t, p, r)
    rows = []
    with records.open() as handle:
        for text in handle:
            try:
                row = json.loads(text)
            except ValueError:
                continue
            if 'capture_monotonic_s' not in row:
                continue
            age = row.get('host_frame_age_ms')
            rows.append((row['capture_monotonic_s'] + (age / 1000. if isinstance(age, (int, float)) else 0.), row))
    rows.sort(key=lambda item: item[0])
    clock_now = [rows[0][0]]
    clock = lambda: clock_now[0]  # noqa: E731
    line = Link(clock, random.Random(7), (.005, .012))
    planner = bridge.PanBridge(config, feedback=feedback, mode='serial', sender=line.sender)
    out = {'t': [], 'set': [], 'set_rate': []}
    ball = []
    t, index, k = rows[0][0], 0, 0
    end = min(rows[-1][0], motor[-1][0])
    while t < end:
        clock_now[0] = t
        while index < len(rows) and rows[index][0] <= t:
            decision = planner.update(rows[index][1], t)
            if decision['usable']:
                ball.append((decision['input']['exposure_estimate_s'], decision['target']['raw_angle_rad'] * DEG))
            index += 1
        line.step()
        if k % 5 == 0:
            s, s_rate = line.setpoint(t)
            out['t'].append(t)
            out['set'].append(s * DEG if s is not None else float('nan'))
            out['set_rate'].append(s_rate * DEG if s is not None else float('nan'))
        t += dt
        k += 1
    times = out['t']
    result = {'commanded': smoothness.analyse(times, out['set_rate']), 'lines': len(line.lines)}
    accel = _derivative(times, out['set_rate'])
    result['commanded_accel_p99'], result['commanded_accel_max'] = _p(accel, .99), _p(accel, 1.)
    # the ball's own velocity (recorded base-frame angle, centred 80 ms average) for reference
    if len(ball) > 10:
        bt = [b[0] for b in ball]
        grid = smoothness.grid_between(bt[0], bt[-1])
        angle = _interp(grid, bt, [b[1] for b in ball])
        smooth_angle = _moving_average(angle, 8)
        result['ball'] = smoothness.analyse(grid, _derivative(grid, smooth_angle))
        # tracking proxy: ball at exposure minus the set point 40 ms (the motor's delay) earlier
        errors = []
        for te, angle_deg in ball:
            s = _interp([te - .04], times, out['set'])[0]
            if math.isfinite(s):
                errors.append(angle_deg - s)
        result['rms_error_deg'] = math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else None
        result['on_target_pct'] = 100. * sum(abs(e) <= 2. for e in errors) / len(errors) if errors else None
    out['metrics'] = result
    return out


def _interp(grid, times, values):
    result = []
    for g in grid:
        i = bisect.bisect_right(times, g)
        if i == 0 or i == len(times):
            result.append(float('nan'))
            continue
        t0, t1 = times[i - 1], times[i]
        result.append(values[i - 1] + (g - t0) / (t1 - t0) * (values[i] - values[i - 1]) if t1 > t0 else values[i])
    return result


def _moving_average(values, half):
    out = []
    for i in range(len(values)):
        window = [v for v in values[max(0, i - half):i + half + 1] if math.isfinite(v)]
        out.append(sum(window) / len(window) if window else float('nan'))
    return out


def _f(value, fmt):
    return '-' if value is None else fmt.format(value)


HEADER = '{:<18} {:>6} {:>6} {:>6} {:>6} {:>7} {:>7} {:>6} {:>6} {:>6} {:>6} {:>7}'.format(
    'run', 'cmd1%', 'cmdh', 'mot1%', 'ball1%', 'over', 'holdrev', 'still', 'rms', 'on%', 'acc99', 'lines/s')


def format_row(label, metrics, seconds=None, lines=None):
    c, m, b = metrics.get('commanded') or {}, metrics.get('motor') or {}, metrics.get('ball') or {}
    return '{:<18} {:>6} {:>6} {:>6} {:>6} {:>7} {:>7} {:>6} {:>6} {:>6} {:>6} {:>7}'.format(
        label[:18], _f(c.get('unimodal_pct'), '{:.0f}'), _f(c.get('humps_per_move'), '{:.2f}'),
        _f(m.get('unimodal_pct'), '{:.0f}'), _f(b.get('unimodal_pct'), '{:.0f}'),
        _f(metrics.get('overshoot_deg_max'), '{:.2f}'), _f(metrics.get('hold_reversals'), '{:d}'),
        _f(metrics.get('hold_motion_rms_deg'), '{:.2f}'), _f(metrics.get('rms_error_deg'), '{:.2f}'),
        _f(metrics.get('on_target_pct'), '{:.0f}'), _f(metrics.get('commanded_accel_p99'), '{:.0f}'),
        _f(lines / seconds if lines and seconds else None, '{:.0f}'))


LEGEND = ('cmd1% / mot1% / ball1%: moves with one velocity hump (commanded set point, motor, the ball itself); '
          'cmdh: humps per commanded move; over: worst overshoot past a held ball (deg); holdrev: motor reversals '
          'during holds (after 0.2 s); still: worst camera motion rms in the second half of a hold (deg); rms / on%: '
          'ball minus camera, share within 2 deg; acc99: commanded acceleration p99 (deg/s^2)')


def _overrides(pairs):
    result = {}
    for pair in pairs or ():
        key, _, value = pair.partition('=')
        try:
            result[key] = int(value)
        except ValueError:
            try:
                result[key] = float(value)
            except ValueError:
                result[key] = value
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command')
    sim = sub.add_parser('sim')
    sim.add_argument('--scenario', choices=SCENARIOS + ('all',), default='all')
    sim.add_argument('--preset', choices=sorted(PRESETS) + ['both'], default='both')
    sim.add_argument('--seed', type=int, default=0)
    sim.add_argument('--set', action='append', metavar='DEST=VALUE', help='planner setting, e.g. pan_smooth_response_ms=120')
    sim.add_argument('--rig', action='append', metavar='NAME=VALUE', help='rig setting, e.g. flex_s2=0.001')
    rep = sub.add_parser('replay')
    rep.add_argument('records', type=Path, nargs='+')
    rep.add_argument('--preset', choices=sorted(PRESETS) + ['both'], default='both')
    rep.add_argument('--set', action='append', metavar='DEST=VALUE')
    args = parser.parse_args(argv)
    if args.command is None:
        parser.error('choose sim or replay')
    presets = sorted(PRESETS) if args.preset == 'both' else [args.preset]
    overrides = _overrides(args.set)
    print(HEADER)
    if args.command == 'sim':
        rig = Rig(**_overrides(args.rig))
        names = SCENARIOS if args.scenario == 'all' else (args.scenario,)
        for name in names:
            for preset in presets:
                result = simulate(config_for(preset, overrides if preset == 'smooth' else None), name, args.seed, rig)
                print(format_row('{} {}'.format(name, preset), result['metrics'], result['t'][-1], result['lines']))
    else:
        for records in args.records:
            for preset in presets:
                result = replay(records, config_for(preset, overrides if preset == 'smooth' else None))
                seconds = result['t'][-1] - result['t'][0]
                print(format_row('{} {}'.format(records.name[9:24], preset), result['metrics'], seconds,
                                 result['metrics']['lines']))
    print(LEGEND)


if __name__ == '__main__':
    main()
