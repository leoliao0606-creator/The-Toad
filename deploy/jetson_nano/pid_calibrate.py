"""Pan PID calibration with the camera mounted: step responses at the live speed and voltage limits.

    python3 pid_calibrate.py --allow-weak                     # writes calibrations/pid_axis1.json
    bash run_live.sh tuned --calibrate                        # calibrate, then run with the result
    bash run_live.sh tuned --saved-pid                        # run with the last calibration, no motion

The pan steps by +STEP, back, -STEP, back, +2*STEP and back around where it stands (default STEP 6 deg),
once per candidate gain set, about a minute in total. Keep hands and cables clear. The camera's inertia is in
every response, so the chosen gains fit this payload. The firmware's TRIAL command is not used: it caps
the speed at 0.5 rad/s, far below the 3 rad/s the pan reaches while tracking.

Search (velocity PI around the position P loop, as the firmware runs it): velocity P first, then
velocity I, then position P, each from the best so far; a candidate whose motor jitters or rings is
rejected and stops that sweep. The winner is repeated once and must pass again; otherwise the gains
in use before the calibration stay. Score: mean settling time + 0.03 s per % overshoot + 0.1 s per
ring + 1 s per deg of jitter at rest + 0.5 s per deg of steady error + 0.02 s per unit of velocity I
(integrator windup after a push, which step tests cannot reproduce).

Safety: ESTOP on every exit path; the run stops if the pan leaves +-(2*STEP + 8 deg) of its start or
the board reports a fault; the firmware keeps its own 3 V, 3 rad/s and 1 s heartbeat limits.
Gains stay in board RAM only; the live run sets the chosen ones itself.
"""
import argparse
import json
import math
from pathlib import Path
import threading
import time

BASE = {'vel_p': 1.0, 'vel_i': 1.0, 'pos_p': 20.}   # the live gains measured on 2026-11-11
VEL_P = (0.8, 1.0, 1.3, 1.6, 2.0)
VEL_I = (0.3, 1.0, 2.0)  # the camera-mounted pan is friction-dominated: integral action closes the last degree
POS_P = (12., 16., 20., 26.)
MAX_OVERSHOOT_PCT, MAX_RINGS, MAX_JITTER_DEG, MAX_STEADY_DEG = 12., 2., .15, 1.
# Pushes in the 2026-11-14 run overshot 1.3-3.8 deg after release: the velocity integrator winds up while
# the camera is held. Step tests cannot show that, so each unit of velocity I costs 0.02 s of score.
WINDUP_PENALTY_S = .02
FIELDS = ('axis', 'seq', 'ms', 'pos', 'vel_raw', 'vel', 'target', 'vq',
          'enabled', 'mag', 'i2c_errors', 'loop_us', 'tx_dropped', 'sensor_ok')


def parse_data(line):
    """One firmware STREAM telemetry line, or None."""
    if not line.startswith('DATA '):
        return None
    parts = line.split()[1:]
    if len(parts) != len(FIELDS):
        return None
    return dict((key, float(value)) for key, value in zip(FIELDS, parts))


def step_plan(step_rad):
    """Targets relative to the start angle, each held for hold_s."""
    return [step_rad, 0., -step_rad, 0., 2. * step_rad, 0.]


def _segments(samples):
    """Split telemetry where the target changes: [(start, goal, [samples...])]."""
    segments, current, goal, start = [], [], None, None
    for sample in samples:
        if goal is None or abs(sample['target'] - goal) > 1e-6:
            if current:
                segments.append((start, goal, current))
            start = current[-1]['pos'] if current else sample['pos']
            goal, current = sample['target'], []
        current.append(sample)
    if current:
        segments.append((start, goal, current))
    return segments


def step_metrics(start, goal, samples, voltage_limit=3.):
    """Overshoot, rise, settling, rings, jitter and steady error of one step (angles in rad, ms in ms)."""
    size = goal - start
    t0 = samples[0]['ms']
    times = [(s['ms'] - t0) / 1000. for s in samples]
    error = [s['pos'] - goal for s in samples]
    direction = 1. if size > 0 else -1.
    overshoot = max(0., max(direction * e for e in error))
    # Settled: stopped within the band around where the step comes to rest. Friction can stop the pan short
    # of the goal (2026-11-14: 0.3-1.3 deg at every gain); that shortfall is the steady error, scored apart.
    band = max(math.radians(.3), .05 * abs(size))
    rest = sum(s['pos'] for s, t in zip(samples, times) if t >= times[-1] - .1) / \
        max(1, sum(1 for t in times if t >= times[-1] - .1))
    settle = None
    for index in range(len(samples)):
        if all(abs(s['pos'] - rest) <= band for s in samples[index:]):
            settle = times[index]
            break
    rise = None
    if abs(size) > 0:
        low = next((t for t, s in zip(times, samples) if direction * (s['pos'] - start) >= .1 * abs(size)), None)
        high = next((t for t, s in zip(times, samples) if direction * (s['pos'] - start) >= .9 * abs(size)), None)
        rise = None if low is None or high is None else high - low
    # Rings: sign changes of the error beyond 0.1 deg after it first crosses the goal.
    rings, sign, crossed = 0, 0, False
    for e in error:
        if not crossed:
            crossed = direction * e >= 0
            continue
        if abs(e) < math.radians(.1):
            continue
        current = 1 if e > 0 else -1
        if sign and current != sign:
            rings += 1
        sign = current
    tail = [s['pos'] for s, t in zip(samples, times) if t >= times[-1] - .2]
    mean = sum(tail) / len(tail)
    # Jitter at rest: high-frequency motion only. For white noise of std s the second difference has
    # variance 6 s^2, while a smooth settling motion has almost none, so a slow tail is not counted.
    second = [tail[i - 1] - 2. * tail[i] + tail[i + 1] for i in range(1, len(tail) - 1)]
    jitter = math.sqrt(sum(d * d for d in second) / (6. * len(second))) if second else 0.
    saturated = sum(1 for s in samples if abs(s['vq']) >= .95 * voltage_limit) / float(len(samples))
    return {'step_deg': math.degrees(size), 'overshoot_deg': math.degrees(overshoot),
            'overshoot_pct': 100. * overshoot / abs(size) if size else 0., 'rise_s': rise,
            'settle_s': settle, 'rings': rings, 'jitter_deg': math.degrees(jitter),
            'steady_error_deg': math.degrees(abs(mean - goal)), 'saturated_fraction': saturated}


def evaluate(samples, hold_s, voltage_limit=3.):
    """Metrics of every step in a trial, the summary, a score (lower is better) and accepted."""
    steps = [step_metrics(start, goal, part, voltage_limit) for start, goal, part in _segments(samples)
             if abs(goal - start) > math.radians(.5) and len(part) >= 5]
    if not steps:
        return {'steps': [], 'accepted': False, 'score': None, 'reason': 'no steps in the telemetry'}
    settles = [s['settle_s'] if s['settle_s'] is not None else hold_s for s in steps]
    summary = {'steps': steps,
               'settle_s': sum(settles) / len(settles),
               'overshoot_pct': max(s['overshoot_pct'] for s in steps),
               'overshoot_deg': max(s['overshoot_deg'] for s in steps),
               'rings': sum(s['rings'] for s in steps) / float(len(steps)),
               'jitter_deg': max(s['jitter_deg'] for s in steps),
               'steady_error_deg': max(s['steady_error_deg'] for s in steps),
               'unsettled': sum(1 for s in steps if s['settle_s'] is None)}
    # Damping first (the 2026-11-14 run rang after pushes): overshoot and rings cost more than a slower settle.
    summary['score'] = (summary['settle_s'] + .03 * sum(s['overshoot_pct'] for s in steps) / len(steps)
                        + .1 * summary['rings'] + 1. * summary['jitter_deg'] + .5 * summary['steady_error_deg'])
    reasons = []
    if summary['overshoot_pct'] > MAX_OVERSHOOT_PCT:
        reasons.append('overshoot {:.0f}%'.format(summary['overshoot_pct']))
    if summary['rings'] > MAX_RINGS:
        reasons.append('rings {:.1f}'.format(summary['rings']))
    if summary['jitter_deg'] > MAX_JITTER_DEG:
        reasons.append('jitter {:.2f}deg'.format(summary['jitter_deg']))
    if summary['unsettled']:
        reasons.append('{} steps never settled'.format(summary['unsettled']))
    if summary['steady_error_deg'] > MAX_STEADY_DEG:
        reasons.append('stops {:.1f}deg short'.format(summary['steady_error_deg']))
    summary['accepted'], summary['reason'] = not reasons, ', '.join(reasons)
    return summary


def calibrate(rig, step_rad, hold_s=.5, log=print, start=None):
    """Staged search on a rig: rig.trial(gains, targets, hold_s) returns telemetry samples.

    start: the gains the run would use without calibration (default BASE); the result must beat them."""
    trials = []
    current = dict(BASE if start is None else start)

    def run(gains, stage):
        result = evaluate(rig.trial(gains, step_plan(step_rad), hold_s), hold_s, getattr(rig, 'voltage_limit', 3.))
        if result['score'] is not None:
            result['score'] += WINDUP_PENALTY_S * gains['vel_i']
        trials.append(dict(stage=stage, gains=dict(gains), **result))
        log('  {:<12} vel P {:>4.2f} I {:>4.2f}  pos P {:>4.1f} | settle {:>5.3f} s  overshoot {:>4.1f}%  rings {:>3.1f}  '
            'jitter {:>4.2f}deg | {}'.format(stage, gains['vel_p'], gains['vel_i'], gains['pos_p'],
                                             result.get('settle_s') or 0., result.get('overshoot_pct') or 0.,
                                             result.get('rings') or 0., result.get('jitter_deg') or 0.,
                                             'score {:.3f}'.format(result['score']) if result['accepted']
                                             else 'rejected: ' + result['reason']))
        return result

    def better(a, b):
        """Accepted beats rejected; then the lower score."""
        if b is None or a['score'] is None:
            return b is None and a['score'] is not None
        return (a['accepted'], -a['score']) > (b['accepted'], -b['score'])

    baseline = run(current, 'current')
    tested = {json.dumps(current, sort_keys=True): baseline}
    best_gains, best = dict(current), baseline
    for name, values in (('vel_p', VEL_P), ('vel_i', VEL_I), ('pos_p', POS_P)):
        start = dict(best_gains)
        for value in values:
            gains = dict(start, **{name: value})
            key = json.dumps(gains, sort_keys=True)
            result = tested.get(key) or run(gains, name)
            tested[key] = result
            if better(result, best):
                best_gains, best = gains, result
            if value > start[name] and result.get('jitter_deg', 0.) > MAX_JITTER_DEG:
                break  # higher gains only buzz more
    outcome = {'baseline': {'gains': dict(current), 'accepted': baseline['accepted'], 'score': baseline['score']},
               'trials': trials}
    if best_gains == current or best['score'] is None or (baseline['score'] is not None and best['score'] >= baseline['score']):
        outcome.update(chosen=dict(current), confirmed=False, outcome='nothing beat the current gains; keep them')
        return outcome
    confirm = run(best_gains, 'confirm')
    if confirm['score'] is None or confirm['score'] > 1.25 * best['score'] or (best['accepted'] and not confirm['accepted']):
        outcome.update(chosen=dict(current), confirmed=False,
                       outcome='best candidate did not repeat its result; keep the current gains')
        return outcome
    improvement = 100. * (1. - confirm['score'] / baseline['score']) if baseline['score'] else None
    outcome.update(chosen=dict(best_gains), confirmed=True, score=confirm['score'], improvement_pct=improvement,
                   within_limits=confirm['accepted'],
                   outcome='calibrated' if confirm['accepted'] else 'improved, but still outside the limits ({})'.format(
                       confirm['reason']))
    return outcome


class SimulatedRig(object):
    """Cascade P-PI pan with inertia, damping and a voltage and speed limit (for tests and dry runs).

    J * acc = kt * u - b * vel; u = PI(vel_cmd - vel) <= 3 V; vel_cmd = feed + pos_p * err <= 3 rad/s.
    """
    voltage_limit = 3.

    # Defaults: about 4% overshoot and 0.15-0.2 s settling with the current gains, like the camera-mounted
    # step tests of 2026-11-11 (at most 0.4 deg overshoot on 10 deg steps). A heavier payload rings more.
    # friction: Coulomb torque (N m); the real pan stops 0.3-1.3 deg short with velocity I 0.1-0.3 (2026-11-14).
    def __init__(self, inertia=.002, kt=.06, damping=.002, speed_limit=3., velocity_tf=.02, noise_rad=math.radians(.03),
                 friction=0.):
        self.inertia, self.kt, self.damping, self.speed_limit = inertia, kt, damping, speed_limit
        self.friction = friction
        self.velocity_tf, self.noise_rad = velocity_tf, noise_rad
        self.pos = self.vel = 0.

    def trial(self, gains, targets, hold_s):
        import random
        rng = random.Random(7)
        dt, samples, integral, vel_filtered, ms = .0005, [], 0., 0., 0.
        for target in [0.] + list(targets):
            for step in range(int(hold_s / dt)):
                measured = self.pos + rng.gauss(0., self.noise_rad)
                vel_filtered += (self.vel - vel_filtered) * dt / (self.velocity_tf + dt)
                command = max(-self.speed_limit, min(self.speed_limit, gains['pos_p'] * (target - measured)))
                error = command - vel_filtered
                integral = max(-self.voltage_limit, min(self.voltage_limit, integral + gains['vel_i'] * error * dt))
                u = max(-self.voltage_limit, min(self.voltage_limit, gains['vel_p'] * error + integral))
                drive = self.kt * u
                if abs(self.vel) < 1e-3 and abs(drive) <= self.friction:
                    self.vel, acceleration = 0., 0.  # stiction holds the pan
                else:
                    direction = self.vel if abs(self.vel) >= 1e-3 else drive
                    acceleration = (drive - self.damping * self.vel - math.copysign(self.friction, direction)) / self.inertia
                    new_vel = self.vel + acceleration * dt
                    if self.vel and new_vel * self.vel < 0:
                        new_vel = 0.  # friction stops the motion; it does not reverse it
                    self.vel = new_vel
                    acceleration = 0.
                self.pos += self.vel * dt
                ms += dt * 1000.
                if step % 40 == 0:  # 50 Hz telemetry
                    samples.append({'ms': ms, 'pos': measured, 'target': target, 'vq': u, 'vel': vel_filtered,
                                    'enabled': 1., 'sensor_ok': 1.})
        return [s for s in samples if s['ms'] >= hold_s * 1000.]  # drop the settle-in at the start


class BoardRig(object):
    """The real axis through gimbal_link / stm32h7_driver, with firmware STREAM telemetry at 50 Hz."""
    voltage_limit = 3.

    def __init__(self, driver, axis, limit_rad):
        self.driver, self.axis, self.limit_rad = driver, axis, limit_rad
        self.origin = driver.positions()[axis - 1]['position']

    def trial(self, gains, targets, hold_s):
        axis, driver = self.axis, self.driver
        driver.command('PID {} VEL {:g} {:g} 0 1000'.format(axis, gains['vel_p'], gains['vel_i']))
        driver.command('PID {} POS {:g} 0 0 0'.format(axis, gains['pos_p']))
        driver.target(axis, self.origin)
        time.sleep(.4)
        duration = int((len(targets) + 1) * hold_s * 1000 + 600)
        driver.start_capture()
        driver.command('STREAM {} 50 {}'.format(axis, duration))
        self._hold(self.origin, hold_s)
        for target in targets:
            self._hold(self.origin + target, hold_s)
        samples = driver.stop_capture()
        for sample in samples:
            sample['pos'] -= self.origin
            sample['target'] -= self.origin
        return [s for s in samples if s['axis'] == axis]

    def _hold(self, angle, hold_s):
        self.driver.target(self.axis, angle)
        deadline = time.monotonic() + hold_s
        while time.monotonic() < deadline:
            latest = self.driver.latest()
            if latest is not None:
                if abs(latest['pos'] - self.origin) > self.limit_rad:
                    raise RuntimeError('Pan left the calibration range ({:.1f} deg from start)'.format(
                        math.degrees(latest['pos'] - self.origin)))
                if not latest['enabled'] or not latest['sensor_ok']:
                    raise RuntimeError('Axis disabled or encoder failed during calibration')
            time.sleep(.02)


def telemetry_driver_class():
    from stm32h7_driver import GimbalDriver

    class TelemetryDriver(GimbalDriver):
        """GimbalDriver that also keeps STREAM telemetry while a capture is open."""

        def __init__(self, port):
            self._capture, self._capture_lock, self._latest = None, threading.Lock(), None
            GimbalDriver.__init__(self, port)

        def _receive(self, line):
            if line.startswith('DATA '):
                sample = parse_data(line)
                if sample is not None:
                    with self._capture_lock:
                        self._latest = sample
                        if self._capture is not None:
                            self._capture.append(sample)
                return
            GimbalDriver._receive(self, line)

        def start_capture(self):
            with self._capture_lock:
                self._capture, self._latest = [], None

        def stop_capture(self):
            with self._capture_lock:
                samples, self._capture = self._capture or [], None
            return samples

        def latest(self):
            with self._capture_lock:
                return self._latest
    return TelemetryDriver


def format_gains(gains):
    return 'velocity P {:g}, I {:g}; position P {:g}'.format(gains['vel_p'], gains['vel_i'], gains['pos_p'])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='auto')
    parser.add_argument('--axis', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--supply-v', type=float, default=12.)
    parser.add_argument('--pole-pairs', type=int, default=11)
    parser.add_argument('--allow-weak', action='store_true', help='Accept a weak encoder magnet (tested rigs only)')
    parser.add_argument('--speed-rad-s', type=float, default=3., help='Firmware speed limit, as in the live run')
    parser.add_argument('--step-deg', type=float, default=6., help='Step size; the largest step is twice this')
    parser.add_argument('--hold-ms', type=float, default=800., help='Time at each step target (long enough for the '
                        'integral to work against friction)')
    parser.add_argument('--vel-p', type=float, default=BASE['vel_p'], help='Gains the run would use: the baseline')
    parser.add_argument('--vel-i', type=float, default=BASE['vel_i'])
    parser.add_argument('--pos-p', type=float, default=BASE['pos_p'])
    parser.add_argument('--output', type=Path, default=Path('calibrations/pid_axis1.json'))
    parser.add_argument('--simulate', action='store_true', help='Use a simulated pan instead of the board')
    parser.add_argument('--yes', action='store_true', help='Skip the 3 s countdown before the motor moves')
    args = parser.parse_args(argv)
    if not 1. <= args.step_deg <= 10. or not 200. <= args.hold_ms <= 2000. or not 0 < args.speed_rad_s <= 8:
        parser.error('--step-deg must be 1-10, --hold-ms 200-2000 and --speed-rad-s at most 8')
    step, hold = math.radians(args.step_deg), args.hold_ms / 1000.
    start = {'vel_p': args.vel_p, 'vel_i': args.vel_i, 'pos_p': args.pos_p}
    if not (0 < start['vel_p'] <= 5 and 0 <= start['vel_i'] <= 20 and 0 < start['pos_p'] <= 100):
        parser.error('Starting gains out of range')
    link = None
    try:
        if args.simulate:
            rig, source = SimulatedRig(), 'simulation'
        else:
            import gimbal_link
            port = gimbal_link.find_port(args.port)
            print('PID calibration on axis {} ({}): the pan will step by up to {:.0f} deg for about a minute. '
                  'Keep hands and cables clear.'.format(args.axis, port, 2 * args.step_deg), flush=True)
            if not args.yes:
                for count in (3, 2, 1):
                    print('  moving in {}...'.format(count), flush=True)
                    time.sleep(1.)
            link = gimbal_link.open_link('serial', port, axis=args.axis, firmware_mode='POS', supply_v=args.supply_v,
                                         pole_pairs=args.pole_pairs, allow_weak=args.allow_weak,
                                         driver_factory=telemetry_driver_class(),
                                         gains={'velocity_pi': (start['vel_p'], start['vel_i']), 'position_p': start['pos_p']},
                                         speed_rad_s=args.speed_rad_s)
            link.driver.enable(args.axis)
            rig, source = BoardRig(link.driver, args.axis, 2 * step + math.radians(8.)), port
        print('Trials (lower score is better):', flush=True)
        result = calibrate(rig, step, hold, start=start)
    except KeyboardInterrupt:
        print('\nCalibration stopped (Ctrl+C); nothing was saved.', flush=True)
        return 1
    except Exception as error:
        print('Calibration stopped: {}; nothing was saved.'.format(error), flush=True)
        return 1
    finally:
        if link is not None:
            link.close()  # ESTOP
    result.update(source=source, axis=args.axis, step_deg=args.step_deg, hold_s=hold, speed_rad_s=args.speed_rad_s,
                  saved_unix_s=time.time(), note='Nano clock may be wrong; gains are for this payload and rig')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print('{}: {}'.format(result['outcome'], format_gains(result['chosen'])), flush=True)
    if result.get('improvement_pct') is not None:
        print('Score {:.0f}% better than the current gains'.format(result['improvement_pct']), flush=True)
    print('Saved {}'.format(args.output), flush=True)
    return 0 if result['confirmed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
