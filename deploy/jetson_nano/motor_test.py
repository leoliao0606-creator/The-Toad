"""Pan motor diagnosis: does the motor actuate, and if not, which part of the chain is missing?

    python3 motor_test.py                # board + encoder checks, then small closed-loop steps (+/-5 deg)
    python3 motor_test.py --hand         # first: turn the camera by hand for 6 s (encoder check, nothing moves)
    python3 motor_test.py --spin         # last: one full open-loop turn (360 deg!): keep the cables free
    bash scripts/nano_motor_test.sh ...  # from the laptop: runs this and copies the report and figure back

Stages (every exit path sends ESTOP):
  1 board     INFO and STATUS: firmware, configured and calibrated, control-loop time, encoder errors.
  2 encoder   DIAG: the AS5600 on its I2C bus (bus levels, ACK, magnet status, field strength) - no motion.
  3 hand      (--hand) ESTOP latched: you turn the camera, the encoder must follow.
  4 steps     closed loop at the live limits (3 V, 3 rad/s, PID 1.0/1/20), steps 0 -> +A -> 0 -> -A -> 0 with
              the board's telemetry at 50 Hz: position, target and the voltage the controller applies (Uq).
              A motor that does not move while Uq sits at its limit means the controller pushes and nothing
              happens: no power reaching the motor, or its connection. Uq that stays small means the
              controller is not pushing (configuration or firmware).
  5 spin      (--spin) the firmware's OPEN test: a rotating field of 0.7 V (then 1.5 V if needed) turns the
              rotor one revolution in 9 s with neither the encoder nor the PID involved, while the encoder
              watches. Smooth 360 deg: power, driver and all three phase wires work (so a failing closed loop
              is the calibration or the encoder's alignment). Jerky or partial: one phase wire or a bad
              contact. Nothing: no power at the driver, the driver not enabled, or two phase wires off.

The firmware cannot measure its motor supply, so a missing 12 V shows up only as "full voltage commanded, no
motion". Writes <report>.json and <report>.png (matplotlib) when --report is given.
"""
import argparse
import json
import math
from pathlib import Path
import threading
import time

import gimbal_link

DEG = math.degrees(1.)
OPEN_TURN_DEG, OPEN_ALIGN_S, OPEN_MOVE_S = 360., .5, 9.  # firmware open_test_policy.h, default speed
RUNAWAY_MARGIN_DEG = 15.  # closed loop: ESTOP if the pan gets this much further than the step from where it started


class TestFailure(RuntimeError):
    pass


def recording_driver(base):
    """A GimbalDriver that also keeps every board line (DATA telemetry, DIAG, EVENT) with its host time."""
    class Recording(base):
        def __init__(self, port):
            self.log, self.data, self.log_lock = [], [], threading.Lock()
            base.__init__(self, port)

        def _receive(self, line):
            now = time.monotonic()
            with self.log_lock:
                self.log.append((now, line))
                if line.startswith('DATA '):
                    sample = parse_data(line, now)
                    if sample:
                        self.data.append(sample)
            base._receive(self, line)

        def lines_since(self, start, prefix):
            with self.log_lock:
                return [line for t, line in self.log if t >= start and line.startswith(prefix)]

        def data_between(self, start, end=None):
            with self.log_lock:
                return [d for d in self.data if d['host_s'] >= start and (end is None or d['host_s'] <= end)]
    return Recording


def parse_data(line, host_s):
    """DATA axis seq ms position sensor_vel shaft_vel target uq active mag errors loop_us tx_dropped sensor_ok."""
    p = line.split()
    try:
        return {'host_s': host_s, 'axis': int(p[1]), 'board_ms': int(p[3]), 'position_deg': float(p[4]) * DEG,
                'velocity_deg_s': float(p[5]) * DEG, 'target_deg': float(p[7]) * DEG, 'uq_v': float(p[8]),
                'active': p[9] == '1', 'mag': int(p[10]), 'i2c_errors': int(p[11]), 'loop_us': int(p[12]),
                'sensor_ok': p[14] == '1'}
    except (IndexError, ValueError):
        return None


# --- analysis (pure functions, tested on the laptop) -----------------------------------------------------

def analyse_step(samples, start_deg, target_deg, volts_limit):
    """How a closed-loop step went: moved fraction, final error, settle time and how hard the controller pushed."""
    if not samples:
        return {'samples': 0, 'verdict': 'no telemetry'}
    wanted = target_deg - start_deg
    positions = [s['position_deg'] for s in samples]
    final = positions[-1]
    moved = final - start_deg
    fraction = moved / wanted if abs(wanted) > 1e-6 else None
    uq = [abs(s['uq_v']) for s in samples]
    saturated = sum(1 for u in uq if u >= .9 * volts_limit) / float(len(uq))
    t0 = samples[0]['host_s']
    settle = None
    for k, s in enumerate(samples):
        if all(abs(x['position_deg'] - target_deg) <= 1. for x in samples[k:k + 5]) and len(samples[k:k + 5]) == 5:
            settle = s['host_s'] - t0
            break
    direction = 1. if wanted >= 0 else -1.
    overshoot = max(0., max((p - target_deg) * direction for p in positions))
    travel = max(positions) - min(positions)
    if abs(wanted) < .5:
        verdict = 'already there'  # e.g. back to the start after a step the motor never made
    elif abs(final - target_deg) <= 1.:
        verdict = 'reached'
    elif fraction is not None and fraction < -.2:
        verdict = 'moved the wrong way'
    elif travel < .5:
        verdict = 'no motion'
    else:
        verdict = 'partial'
    return {'samples': len(samples), 'target_deg': target_deg, 'start_deg': start_deg, 'final_deg': final,
            'error_deg': final - target_deg, 'moved_fraction': fraction, 'travel_deg': travel,
            'settle_s': settle, 'overshoot_deg': overshoot, 'uq_peak_v': max(uq), 'uq_mean_v': sum(uq) / len(uq),
            'uq_saturated_share': saturated, 'verdict': verdict}


def open_commanded_deg(elapsed_s):
    """The firmware OPEN test's commanded mechanical angle (deg) at elapsed_s after it started."""
    if elapsed_s < OPEN_ALIGN_S:
        return 0.
    return min(OPEN_TURN_DEG, OPEN_TURN_DEG * (elapsed_s - OPEN_ALIGN_S) / OPEN_MOVE_S)


def analyse_spin(samples, started_s):
    """How the rotor followed the open-loop field: travel, how much of the turn, stalls and back-steps."""
    if len(samples) < 10:
        return {'samples': len(samples), 'verdict': 'no telemetry'}
    base = samples[0]['position_deg']
    measured = [s['position_deg'] - base for s in samples]
    sign = 1. if measured[-1] >= 0 else -1.  # the encoder may count the other way round
    follow = [sign * m for m in measured]
    commanded = [open_commanded_deg(s['host_s'] - started_s) for s in samples]
    travel = follow[-1]
    # stalls: 0.3 s windows inside the turn where the rotor covered under 20% of what the field did
    stalls, back_steps, k = 0, 0, 0
    times = [s['host_s'] - started_s for s in samples]
    while k < len(samples):
        t = times[k]
        if OPEN_ALIGN_S + .2 < t < OPEN_ALIGN_S + OPEN_MOVE_S - .2:
            j = k
            while j < len(samples) - 1 and times[j] - t < .3:
                j += 1
            field = commanded[j] - commanded[k]
            if field > 5. and follow[j] - follow[k] < .2 * field:
                stalls += 1
                k = j
                continue
        k += 1
    peak = follow[0]
    for f in follow:
        if f < peak - 3.:
            back_steps += 1
            peak = f
        peak = max(peak, f)
    lag = [c - f for c, f in zip(commanded, follow)]
    if travel < 10.:
        verdict = 'no motion'
    elif travel > 300. and stalls <= 2 and back_steps <= 2:
        verdict = 'smooth turn'
    else:
        verdict = 'jerky or partial'
    return {'samples': len(samples), 'travel_deg': travel, 'turn_fraction': travel / OPEN_TURN_DEG,
            'stalls': stalls, 'back_steps': back_steps, 'max_lag_deg': max(lag), 'min_lag_deg': min(lag),
            'encoder_counts_backwards': sign < 0, 'verdict': verdict}


def diagnose(report):
    """Plain-language findings from the stages that ran: (summary, [details], [what to check])."""
    details, checks = [], []
    board, encoder = report.get('board') or {}, report.get('encoder') or {}
    # sensor_ok counts only once the axis is prepared (ALLOWWEAK, CLEAR): a fresh board reports 0 until then
    prepared = board.get('status_prepared') or {}
    if board.get('fresh_reset'):
        details.append('The board was in its power-on state (not configured): it restarted since it was last prepared, '
                       'so it lost power or was reset.')
    if encoder.get('read_errors') or not encoder.get('ack', True) or prepared.get('sensor_ok') == '0':
        details.append('The encoder does not answer reliably on its I2C bus (DIAG).')
        checks.append('the encoder cable (4 wires to the AS5600 board) and the magnet on the motor shaft')
        return 'ENCODER PROBLEM', details, checks
    hand = report.get('hand')
    if hand is not None:
        details.append('Hand check: the encoder followed {:.1f} deg of hand motion.'.format(hand['travel_deg']))
        if hand['travel_deg'] < 2.:
            details.append('If you turned the camera, the encoder did not see it: the magnet may have come off the '
                           'shaft, or the camera turned on its mount without the motor turning.')
    steps = [s for s in report.get('steps') or [] if s.get('verdict') != 'already there']
    spin = report.get('spin') or []
    reached = [s for s in steps if s.get('verdict') == 'reached']
    still = [s for s in steps if s.get('verdict') == 'no motion']
    pushing = [s for s in still if s.get('uq_saturated_share', 0) > .3]
    spin_best = max(spin, key=lambda s: s.get('travel_deg', 0)) if spin else None
    if steps and len(reached) == len(steps):
        details.append('Closed loop: every step reached its target (worst error {:.2f} deg, settle up to {} s).'.format(
            max(abs(s['error_deg']) for s in steps),
            '{:.2f}'.format(max(s['settle_s'] or 0 for s in steps))))
        summary = 'MOTOR ACTUATES NORMALLY'
    elif steps and pushing:
        details.append('Closed loop: the controller applied its full voltage ({:.1f} V) for {} of {} steps and the '
                       'rotor did not move (under 0.5 deg).'.format(max(s['uq_peak_v'] for s in pushing), len(pushing),
                                                                  len(steps)))
        summary = 'NO TORQUE: THE CONTROLLER PUSHES, THE MOTOR DOES NOT MOVE'
    elif steps and still:
        details.append('Closed loop: no motion, and the controller did not push hard (Uq peak {:.2f} V).'.format(
            max(s['uq_peak_v'] for s in still)))
        summary = 'NO MOTION, CONTROLLER NOT PUSHING'
        checks.append('the board configuration (run the live preset once to re-prepare the axis)')
    elif steps and any(s.get('verdict') == 'moved the wrong way' for s in steps):
        summary = 'MOTOR MOVES THE WRONG WAY'
        details.append('Closed loop: the rotor moved away from its target: the saved electrical calibration '
                       '(direction / zero angle) no longer matches the motor.')
        checks.append('re-run the electrical calibration (setup_axis with recalibrate=True; the rotor moves)')
    elif steps:
        summary = 'WEAK OR PARTIAL MOTION'
        details.append('Closed loop: the rotor moved part of the way ({}).'.format(', '.join(
            '{:.0f}%'.format(100 * (s['moved_fraction'] or 0)) for s in steps)))
    else:
        summary = 'BOARD AND ENCODER OK (no motion tested)'
    if spin_best:
        details.append('Open loop ({:.1f} V): the rotor turned {:.0f} of 360 deg, {} stall(s), {} back-step(s): {}.'.format(
            spin_best['volts'], spin_best.get('travel_deg', 0), spin_best.get('stalls', 0),
            spin_best.get('back_steps', 0), spin_best['verdict']))
        if spin_best['verdict'] == 'smooth turn' and summary != 'MOTOR ACTUATES NORMALLY':
            details.append('Power, driver and all three phase wires work, so the closed-loop failure is the '
                           'calibration or the encoder alignment, not the wiring.')
            checks.append('re-run the electrical calibration; check the magnet is centred and glued on the shaft')
        elif spin_best['verdict'] == 'jerky or partial':
            details.append('A rotating field that the rotor follows only in parts points at one missing phase wire '
                           'or a bad contact (it can only pull along some directions).')
            checks.insert(0, 'the motor\'s 3-wire plug at the driver: each pin seated, no broken strand')
        elif spin_best['verdict'] == 'no motion':
            details.append('Even with neither the encoder nor the PID involved the rotor did not move: no current '
                           'reaches the windings.')
    if summary.startswith('NO TORQUE') or (spin_best and spin_best['verdict'] == 'no motion'):
        for item in ('the 12 V supply into the motor-driver board: adapter in the wall, barrel plug or screw terminal '
                     'seated, its LED on',
                     'the motor\'s 3-wire plug at the driver',
                     'the jumper wires between the Nucleo and the driver: the three PWM lines, EN (PG2 for axis 1) and '
                     'ground'):
            if item not in checks:
                checks.append(item)
        if not spin_best:
            checks.append('then run again with --spin: a smooth open-loop turn would clear the power and the wiring')
    return summary, details, checks


# --- stages -----------------------------------------------------------------------------------------------

def stage_board(driver, axis):
    info = driver.command('INFO', expected='INFO')
    status = driver.status(axis)
    print('Board: {}'.format(info.split()[1:3]), flush=True)
    keys = ('configured', 'calibrated', 'enabled', 'fault', 'sensor_ok', 'weak', 'mag', 'i2c_errors', 'supply',
            'vlim', 'power', 'loop_us', 'worst_us')
    print('  ' + ' '.join('{}={}'.format(k, status.get(k)) for k in keys), flush=True)
    return {'info': info, 'status': status}


def stage_encoder(driver, axis):
    started = time.monotonic()
    driver.command('DIAG {}'.format(axis), expected='OK DIAG {}'.format(axis))
    time.sleep(.05)
    lines = driver.lines_since(started, 'DIAG ')
    for line in lines:
        print('  ' + line, flush=True)
    bus = next((l for l in lines if 'bus_hz=' in l), '')
    fields = dict(f.split('=', 1) for f in bus.split() if '=' in f)
    return {'lines': lines, 'ack': fields.get('ack_0x36') == '1', 'read_errors': sum('READ_ERROR' in l for l in lines),
            'magnet_detected': all('detected=1' in l for l in lines if 'sample=' in l and 'READ_ERROR' not in l)}


def stage_hand(driver, axis, seconds):
    print('HAND CHECK: turn the camera back and forth by hand now ({:g} s). Nothing is enabled.'.format(seconds),
          flush=True)
    positions, started = [], time.monotonic()
    while time.monotonic() - started < seconds:
        sample = driver.positions()[axis - 1]
        positions.append(sample['position'] * DEG)
        print('  pan {:+8.2f} deg'.format(positions[-1]), end='\r', flush=True)
        time.sleep(.1)
    print('', flush=True)
    return {'travel_deg': max(positions) - min(positions), 'samples': len(positions)}


def stage_steps(driver, axis, args):
    gains = gimbal_link.TUNED_GAINS
    gimbal_link.prepare_without_motion(driver, axis, args.supply_v, 11, args.allow_weak)
    driver.setup_axis(axis, supply=args.supply_v, pole_pairs=11, volts=args.volts, speed=args.speed_rad_s,
                      allow_weak=args.allow_weak, mode='POS', enable=False, recalibrate=False,
                      velocity_pi=tuple(gains['velocity_pi']), position_p=gains['position_p'])
    step = args.step_deg
    plan = (step, 0., -step, 0.)
    seconds = len(plan) * args.step_s + 2.
    driver.command('STREAM {} 50 {}'.format(axis, int(seconds * 1000)))
    print('STEPS: closed loop at {:g} V / {:g} rad/s, targets {} deg, {:g} s each'.format(
        args.volts, args.speed_rad_s, ', '.join('{:+g}'.format(p) for p in plan), args.step_s), flush=True)
    driver.enable(axis)
    results, segments = [], []
    origin = driver.positions()[axis - 1]['position'] * DEG
    current = origin
    for target in plan:
        goal = origin + target
        start = time.monotonic()
        driver.target(axis, math.radians(goal))
        runaway = None
        while time.monotonic() - start < args.step_s:  # a flipped calibration would drive away from the target
            sample = driver.positions()[axis - 1]
            away = sample['position'] * DEG - origin
            if abs(away) > step + RUNAWAY_MARGIN_DEG:
                driver.estop()
                runaway = away
                break
            time.sleep(.05)
        end = time.monotonic()
        result = analyse_step(driver.data_between(start, end), current, goal, args.volts)
        if runaway is not None:
            result['verdict'] = 'moved the wrong way'
            result['runaway_deg'] = runaway
            print('  ESTOP: the pan ran {:+.1f} deg away from where it started'.format(runaway), flush=True)
        sample = driver.positions()[axis - 1]
        if runaway is None and (not sample['enabled'] or sample['fault'] != 'NONE'):
            result['verdict'] += ' (board stopped: fault {})'.format(sample['fault'])
        results.append(result)
        segments.append((start, end))
        print('  to {:+6.2f} deg: {:<22} final {:+6.2f} deg  moved {:>4}  Uq peak {:.2f} V ({:.0f}% of the time at the '
              'limit){}'.format(target, result['verdict'], result.get('final_deg', float('nan')) - origin,
                                '-' if result.get('moved_fraction') is None else '{:.0f}%'.format(100 * result['moved_fraction']),
                                result.get('uq_peak_v', 0), 100 * result.get('uq_saturated_share', 0),
                                '' if result.get('settle_s') is None else ', settled in {:.2f} s'.format(result['settle_s'])),
              flush=True)
        current = result.get('final_deg', current)
        if not sample['enabled']:
            break
    if driver.positions()[axis - 1]['enabled']:
        driver.disable(axis)
    driver.command('STREAM OFF')
    return results, segments, origin


def stage_spin(driver, axis, args, volts):
    gimbal_link.prepare_without_motion(driver, axis, args.supply_v, 11, args.allow_weak)  # also reloads the calibration
    driver.command('CLEARSTOP')
    driver.command('LIMIT {} {:g} {:g} 1'.format(axis, max(volts, args.volts), args.speed_rad_s))
    driver.command('STREAM {} 50 12000'.format(axis))
    print('SPIN: open loop at {:g} V, one turn in 9 s (no encoder, no PID)...'.format(volts), flush=True)
    started = time.monotonic()
    driver.command('OPEN {} {:g}'.format(axis, volts))
    while time.monotonic() - started < 11.5:
        if driver.lines_since(started, 'EVENT OPEN'):
            break
        time.sleep(.1)
    samples = driver.data_between(started)
    driver.command('STREAM OFF')
    driver.estop()
    result = analyse_spin(samples, started)
    result['volts'] = volts
    print('  turned {:.0f} of 360 deg, {} stall(s), {} back-step(s): {}'.format(
        result.get('travel_deg', 0), result.get('stalls', 0), result.get('back_steps', 0), result['verdict']), flush=True)
    return result, samples, started


def plot(path, driver, step_segments, step_origin, spins):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    rows = 1 + (1 if spins else 0)
    fig, axes = plt.subplots(rows, 1, figsize=(12, 4.5 * rows), squeeze=False)
    ax = axes[0][0]
    if step_segments:
        t0 = step_segments[0][0]
        data = driver.data_between(step_segments[0][0] - .2, step_segments[-1][1] + .2)
        t = [d['host_s'] - t0 for d in data]
        ax.plot(t, [d['target_deg'] - step_origin for d in data], color='C0', label='target')
        ax.plot(t, [d['position_deg'] - step_origin for d in data], color='C3', label='encoder')
        ax.set_ylabel('pan (deg)')
        ax.set_xlabel('time (s)')
        twin = ax.twinx()
        twin.plot(t, [d['uq_v'] for d in data], color='C2', lw=.8, label='Uq (V)')
        twin.set_ylabel('controller voltage Uq (V)', color='C2')
        ax.set_title('Closed-loop steps: target vs encoder, and the voltage the controller applied', loc='left')
        ax.legend(loc='upper left')
        ax.grid(True, color='0.9')
    for spin_result, samples, started in spins:
        ax = axes[1][0]
        t = [s['host_s'] - started for s in samples]
        if samples:
            base = samples[0]['position_deg']
            sign = -1. if spin_result.get('encoder_counts_backwards') else 1.
            ax.plot(t, [sign * (s['position_deg'] - base) for s in samples],
                    label='encoder, {:g} V'.format(spin_result['volts']))
    if spins:
        ax = axes[1][0]
        grid = [i * .05 for i in range(int(10.5 / .05))]
        ax.plot(grid, [open_commanded_deg(g) for g in grid], 'k--', lw=1, label='commanded field')
        ax.set_ylabel('turned (deg)')
        ax.set_xlabel('time since OPEN (s)')
        ax.set_title('Open-loop turn: the rotor should follow the dashed line', loc='left')
        ax.legend(loc='upper left')
        ax.grid(True, color='0.9')
    fig.tight_layout()
    fig.savefig(str(path), dpi=90)
    plt.close(fig)
    return path


def main(argv=None, driver_factory=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='auto')
    parser.add_argument('--axis', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--supply-v', type=float, default=12.)
    parser.add_argument('--no-allow-weak', dest='allow_weak', action='store_false',
                        help='Refuse a weak encoder magnet (this rig needs it allowed)')
    parser.add_argument('--hand', action='store_true', help='Encoder check by hand first (no motion)')
    parser.add_argument('--hand-s', type=float, default=6.)
    parser.add_argument('--step-deg', type=float, default=5.)
    parser.add_argument('--step-s', type=float, default=2.)
    parser.add_argument('--volts', type=float, default=3., help='Closed-loop phase-voltage limit (firmware ceiling 3)')
    parser.add_argument('--speed-rad-s', type=float, default=3.)
    parser.add_argument('--no-steps', dest='steps', action='store_false', help='Skip the closed-loop steps')
    parser.add_argument('--spin', action='store_true', help='One full open-loop turn (360 deg): keep the cables free')
    parser.add_argument('--report', type=Path, help='Write <report>.json and <report>.png')
    args = parser.parse_args(argv)
    if not 0 < args.step_deg <= 15 or not .5 <= args.step_s <= 5 or not 0 < args.volts <= 3 or not 0 < args.speed_rad_s <= 8:
        parser.error('step (0, 15] deg, step time [0.5, 5] s, volts (0, 3], speed (0, 8] rad/s')
    report = {'settings': {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()}, 'outcome': 'incomplete'}
    driver, step_segments, step_origin, spins = None, [], 0., []
    try:
        port = gimbal_link.find_port(args.port)
        if driver_factory is None:
            from stm32h7_driver import GimbalDriver as driver_factory
        driver = gimbal_link.connect(recording_driver(driver_factory), port)
        print('Connected on {} (ESTOP latched)'.format(port), flush=True)
        report['board'] = stage_board(driver, args.axis)
        print('ENCODER (DIAG):', flush=True)
        report['encoder'] = stage_encoder(driver, args.axis)
        report['board']['fresh_reset'] = report['board']['status'].get('configured') == '0'
        gimbal_link.prepare_without_motion(driver, args.axis, args.supply_v, 11, args.allow_weak)
        prepared = driver.status(args.axis)
        report['board']['status_prepared'] = prepared
        print('Prepared (saved calibration loaded, ESTOP latched): ' + ' '.join('{}={}'.format(k, prepared.get(k)) for k in (
            'configured', 'calibrated', 'sensor_ok', 'weak', 'i2c_errors', 'supply', 'pos')), flush=True)
        if args.hand:
            report['hand'] = stage_hand(driver, args.axis, args.hand_s)
        if args.steps:
            report['steps'], step_segments, step_origin = stage_steps(driver, args.axis, args)
        if args.spin:
            report['spin'] = []
            for volts in (.7, 1.5):
                result, samples, started = stage_spin(driver, args.axis, args, volts)
                report['spin'].append(result)
                spins.append((result, samples, started))
                if result['verdict'] == 'smooth turn':
                    break
        report['outcome'] = 'done'
    except KeyboardInterrupt:
        report['outcome'] = 'interrupted'
        print('\nInterrupted.', flush=True)
    except Exception as error:
        report.update(outcome='error', error='{}: {}'.format(type(error).__name__, error))
        print('ERROR: {}'.format(report['error']), flush=True)
    finally:
        if driver is not None:
            try:
                driver.estop()
            except Exception:
                pass
    summary, details, checks = diagnose(report)
    report['diagnosis'] = {'summary': summary, 'details': details, 'check': checks}
    print('\n=== {} ==='.format(summary), flush=True)
    for line in details:
        print('  ' + line, flush=True)
    if checks:
        print('Check, in this order:', flush=True)
        for k, item in enumerate(checks, 1):
            print('  {}. {}'.format(k, item), flush=True)
    if args.report is not None and driver is not None:
        report['telemetry'] = driver.data
        Path(str(args.report) + '.json').write_text(json.dumps(report, indent=1) + '\n')
        figure = plot(Path(str(args.report) + '.png'), driver, step_segments, step_origin, spins)
        print('Saved {}.json{}'.format(args.report, ' and ' + str(figure) if figure else ''), flush=True)
    if driver is not None:
        driver.close()
    return report


if __name__ == '__main__':
    main()
