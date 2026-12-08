"""Bench check that the Nano can drive the STM32 pan axis, before any live tracking.

Default (read-only, no motion): prepare the axis without motion (saved
electrical calibration required; CAL is never run), latch ESTOP again and print
the pan angle for --read-seconds. Turn the gimbal by hand: the angle must follow.

--yes-move: conservative LIMIT (--volts, --speed-rad-s), ENABLE, then position
steps 0 -> +A -> 0 -> -A -> 0 (A = --step-deg, at most 15). Each step must come
within --tolerance-deg for three consecutive reads inside --settle-s, then stay
within --hold-tolerance-deg for --hold-s (drift or late oscillation fails).
--velocity adds a short +v / -v / 0 pulse in VEL mode and compares the measured
rate with the command. Every exit path sends ESTOP. Default gains are the
camera-mounted values from the 2026-11-11 step tests (velocity PI 1.0/1, position
P 20; gimbal_link.TUNED_GAINS); 0.4/1 had passed on 2026-11-05 but later took up
to 1.1 s with 3.7 deg overshoot. The driver's bare-rotor defaults (0.4/8, 60)
oscillated with the camera.

Uses the same gimbal_link.py preparation and teammate stm32h7_driver.py as
realtime.py --gimbal serial. First run: keep the whole +/-A range free.

    python3 pan_smoke_test.py                 # read-only
    python3 pan_smoke_test.py --yes-move      # small position steps
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import gimbal_link


class SmokeFailure(RuntimeError):
    pass


def open_driver(port, driver_factory=None):
    if driver_factory is None:
        try:
            from stm32h7_driver import GimbalDriver as driver_factory
        except ImportError as error:
            raise SmokeFailure('Cannot import the STM32 driver ({}). Copy stm32h7_driver.py and usb_control.py '
                               'beside this script and install pyserial: python3 -m pip install --user pyserial==3.5'
                               .format(error))
    try:
        return gimbal_link.connect(driver_factory, port)
    except Exception as error:
        hint = ''
        if 'ermission' in str(error):
            hint = ' Add the user to the dialout group (sudo usermod -aG dialout $USER) and log in again.'
        raise SmokeFailure('Cannot open {}: {}.{}'.format(port, error, hint))


def read_pan(driver, axis):
    sample = driver.positions()[axis - 1]
    return sample['position'], sample['velocity'], sample['enabled'], sample['fault']


def move_and_wait(driver, axis, target_rad, tolerance_rad, settle_s, clock, sleep, period=.02):
    start_position = read_pan(driver, axis)[0]
    direction = math.copysign(1., target_rad - start_position) if target_rad != start_position else 0.
    driver.target(axis, target_rad)
    started, inside, overshoot, trace = clock(), 0, 0., []
    while True:
        position, rate, enabled, fault = read_pan(driver, axis)
        elapsed = clock() - started
        trace.append([round(elapsed, 4), round(math.degrees(position), 3), round(math.degrees(rate), 2)])
        if not enabled or fault != 'NONE':
            raise SmokeFailure('Axis left closed loop during a step: enabled={} fault={}'.format(enabled, fault))
        error = position - target_rad
        overshoot = max(overshoot, direction * error)
        inside = inside + 1 if abs(error) <= tolerance_rad else 0
        result = {'target_deg': math.degrees(target_rad), 'final_deg': math.degrees(position),
                  'max_overshoot_deg': math.degrees(overshoot), 'trace_t_s_deg_deg_s': trace}
        if inside >= 3:
            result.update(reached=True, settle_s=elapsed)
            return result
        if elapsed > settle_s:
            result.update(reached=False, settle_s=None)
            return result
        sleep(period)


def count_reversals(positions):
    reversals, last = 0, 0
    for a, b in zip(positions, positions[1:]):
        step = (b > a) - (b < a)
        if step and last and step != last:
            reversals += 1
        last = step or last
    return reversals


def describe_trace(trace):
    """Peak, valley and number of direction reversals of a step trace."""
    positions = [p for _, p, _ in trace]
    return 'peak {:+.2f} valley {:+.2f} reversals {} samples {}'.format(
        max(positions), min(positions), count_reversals(positions), len(trace))


def hold_check(driver, axis, target_rad, seconds, tolerance_rad, clock, sleep, period=.02):
    """Keep reading after a step: drift or a late oscillation fails the test."""
    started, trace = clock(), []
    while True:
        position, rate, enabled, fault = read_pan(driver, axis)
        if not enabled or fault != 'NONE':
            raise SmokeFailure('Axis left closed loop while holding: enabled={} fault={}'.format(enabled, fault))
        elapsed = clock() - started
        trace.append([round(elapsed, 4), round(math.degrees(position), 3), round(math.degrees(rate), 2)])
        if elapsed >= seconds:
            break
        sleep(period)
    errors = [p - math.degrees(target_rad) for _, p, _ in trace]
    mean = sum(errors) / len(errors)
    worst = max(abs(e) for e in errors)
    return {'seconds': seconds, 'samples': len(trace), 'max_abs_error_deg': worst, 'mean_error_deg': mean,
            'std_deg': (sum((e - mean) ** 2 for e in errors) / len(errors)) ** .5,
            'reversals': count_reversals([p for _, p, _ in trace]), 'ok': worst <= math.degrees(tolerance_rad),
            'trace_t_s_deg_deg_s': trace}


def velocity_pulse(driver, axis, rate_rad_s, seconds, clock, sleep):
    results = []
    for command in (rate_rad_s, -rate_rad_s):
        start_position, started = read_pan(driver, axis)[0], clock()
        driver.target(axis, command)
        sleep(seconds)
        position, _, enabled, fault = read_pan(driver, axis)
        elapsed = clock() - started
        if not enabled or fault != 'NONE':
            raise SmokeFailure('Axis left closed loop during the velocity pulse: fault={}'.format(fault))
        results.append({'command_deg_s': math.degrees(command), 'seconds': elapsed,
                        'measured_deg_s': math.degrees((position - start_position) / elapsed)})
    driver.target(axis, 0.)
    return results


def main(argv=None, driver_factory=None, clock=time.monotonic, sleep=time.sleep):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='auto')
    parser.add_argument('--axis', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--supply-v', type=float, default=12.)
    parser.add_argument('--pole-pairs', type=int, default=11)
    parser.add_argument('--allow-weak', action='store_true')
    parser.add_argument('--read-seconds', type=float, default=5.)
    parser.add_argument('--yes-move', action='store_true', help='Allow ENABLE and motion')
    parser.add_argument('--step-deg', type=float, default=5.)
    parser.add_argument('--tolerance-deg', type=float, default=1.)
    parser.add_argument('--settle-s', type=float, default=2.)
    parser.add_argument('--volts', type=float, default=2., help='Phase-voltage LIMIT for this test (firmware ceiling 3)')
    parser.add_argument('--speed-rad-s', type=float, default=2., help='Position-move speed LIMIT')
    tuned = gimbal_link.TUNED_GAINS
    parser.add_argument('--pos-p', type=float, default=tuned['position_p'],
                        help='Position P (camera-mounted tuned; bare-rotor driver default 60)')
    parser.add_argument('--vel-p', type=float, default=tuned['velocity_pi'][0], help='Velocity P')
    parser.add_argument('--vel-i', type=float, default=tuned['velocity_pi'][1],
                        help='Velocity I (bare-rotor default 8 oscillated with the camera)')
    parser.add_argument('--hold-s', type=float, default=1.5, help='Keep reading after each step; 0 skips')
    parser.add_argument('--hold-tolerance-deg', type=float, default=1.5)
    parser.add_argument('--velocity', action='store_true', help='Also run a short VEL pulse')
    parser.add_argument('--vel-rad-s', type=float, default=.3)
    parser.add_argument('--vel-seconds', type=float, default=.7)
    parser.add_argument('--report', type=Path, help='New JSON file for the result')
    args = parser.parse_args(argv)
    if not 0 < args.step_deg <= 15 or not 0 < args.tolerance_deg <= 5 or not 0 < args.settle_s <= 10:
        parser.error('Step must be (0, 15] deg, tolerance (0, 5] deg and settle (0, 10] s')
    if not 0 < args.volts <= 3 or not 0 < args.speed_rad_s <= 8 or not 0 < args.vel_rad_s <= 1 or not 0 < args.vel_seconds <= 2:
        parser.error('volts (0, 3], speed (0, 8] rad/s, velocity (0, 1] rad/s and pulse (0, 2] s')
    if not 0 <= args.hold_s <= 10 or not 0 < args.hold_tolerance_deg <= 5:
        parser.error('Hold must be [0, 10] s and its tolerance (0, 5] deg')
    if args.report is not None and args.report.exists():
        parser.error('Choose a new --report file')
    report = {'outcome': 'incomplete', 'mode': 'move' if args.yes_move else 'read_only', 'axis': args.axis,
              'settings': {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()}}
    driver = None
    try:
        port = gimbal_link.find_port(args.port)
        report['port'] = port
        print('Port: ' + port, flush=True)
        driver = open_driver(port, driver_factory)
        print('Connected; preparing axis {} without motion...'.format(args.axis), flush=True)
        gimbal_link.prepare_without_motion(driver, args.axis, args.supply_v, args.pole_pairs, args.allow_weak)
        position = read_pan(driver, args.axis)
        print('Prepared: pan {:+.2f} deg, enabled={}, fault={}'.format(math.degrees(position[0]), position[2], position[3]),
              flush=True)
        if not args.yes_move:
            print('Read-only: turn the gimbal by hand. ESTOP stays latched; nothing can move.', flush=True)
            samples, started = [], clock()
            while clock() - started < args.read_seconds:
                pan, rate, enabled, fault = read_pan(driver, args.axis)
                samples.append(math.degrees(pan))
                print('  pan {:+8.2f} deg   rate {:+7.1f} deg/s   enabled={} fault={}'.format(
                    math.degrees(pan), math.degrees(rate), enabled, fault), flush=True)
                if enabled:
                    raise SmokeFailure('Axis reports enabled during the read-only check')
                sleep(.2)
            report.update(outcome='read_only_ok', pan_deg_min=min(samples), pan_deg_max=max(samples), samples=len(samples))
            print('Read-only check finished: pan moved {:.2f} deg peak to peak.'.format(max(samples) - min(samples)),
                  flush=True)
            if max(samples) - min(samples) < .5:
                print('  (If you turned it, the encoder did not follow: check the AS5600 magnet and wiring.)', flush=True)
            return report
        gains = {'position_p': args.pos_p, 'velocity_pi': (args.vel_p, args.vel_i)}
        report['gains'] = {'position_p': args.pos_p, 'velocity_p': args.vel_p, 'velocity_i': args.vel_i}
        print('Configuring POS mode: LIMIT {:g} V, {:g} rad/s, position P {:g}, velocity PI {:g}/{:g}; ENABLE...'.format(
            args.volts, args.speed_rad_s, args.pos_p, args.vel_p, args.vel_i), flush=True)
        driver.setup_axis(args.axis, supply=args.supply_v, pole_pairs=args.pole_pairs, volts=args.volts,
                          speed=args.speed_rad_s, allow_weak=args.allow_weak, mode='POS', enable=False,
                          recalibrate=False, **gains)
        status = driver.status(args.axis)
        report['status_before_enable'] = status
        print('Board: ' + ' '.join('{}={}'.format(k, status.get(k)) for k in
                                   ('velpid', 'pospid', 'vlim', 'vellim', 'filter', 'loop_us', 'worst_us', 'i2c_errors',
                                    'weak', 'mag', 'power')), flush=True)
        driver.enable(args.axis)
        step = math.radians(args.step_deg)
        report['steps'] = []
        for target in (step, 0., -step, 0.):
            result = move_and_wait(driver, args.axis, target, math.radians(args.tolerance_deg), args.settle_s, clock, sleep)
            report['steps'].append(result)
            print('  step to {:+6.2f} deg: {}  final {:+6.2f} deg  overshoot {:.2f} deg{}'.format(
                result['target_deg'], 'reached' if result['reached'] else 'NOT REACHED', result['final_deg'],
                result['max_overshoot_deg'], '  in {:.2f} s'.format(result['settle_s']) if result['reached'] else ''),
                flush=True)
            print('    ' + describe_trace(result['trace_t_s_deg_deg_s']), flush=True)
            if not result['reached']:
                raise SmokeFailure('Step to {:+.2f} deg not reached within {:g} s'.format(result['target_deg'], args.settle_s))
            if args.hold_s > 0:
                hold = hold_check(driver, args.axis, target, args.hold_s, math.radians(args.hold_tolerance_deg),
                                  clock, sleep)
                result['hold'] = hold
                print('    hold {:.1f} s: max error {:.2f} deg, mean {:+.2f}, std {:.2f}, reversals {} -> {}'.format(
                    hold['seconds'], hold['max_abs_error_deg'], hold['mean_error_deg'], hold['std_deg'],
                    hold['reversals'], 'ok' if hold['ok'] else 'FAILED'), flush=True)
                if not hold['ok']:
                    raise SmokeFailure('Hold at {:+.2f} deg drifted or oscillated: max error {:.2f} deg'.format(
                        result['target_deg'], hold['max_abs_error_deg']))
        if args.velocity:
            print('VEL pulse: +/-{:g} rad/s for {:g} s each...'.format(args.vel_rad_s, args.vel_seconds), flush=True)
            driver.disable(args.axis)
            driver.command('MODE {} VEL'.format(args.axis))
            driver.enable(args.axis)
            report['velocity'] = velocity_pulse(driver, args.axis, args.vel_rad_s, args.vel_seconds, clock, sleep)
            for result in report['velocity']:
                print('  command {:+6.1f} deg/s  measured {:+6.1f} deg/s'.format(result['command_deg_s'],
                                                                              result['measured_deg_s']), flush=True)
        report['outcome'] = 'pass'
        print('PASS: the Nano commanded the pan axis and the encoder confirmed the motion.', flush=True)
        return report
    except (SmokeFailure, gimbal_link.LinkError) as error:
        report.update(outcome='fail', error=str(error))
        print('FAIL: ' + str(error), flush=True)
        return report
    except Exception as error:  # DriverError from the board, serial failures
        report.update(outcome='fail', error='{}: {}'.format(type(error).__name__, error))
        print('FAIL: board replied or link failed: {}'.format(error), flush=True)
        return report
    finally:
        if driver is not None:
            driver.close()  # sends ESTOP
            print('ESTOP sent; link closed.', flush=True)
        if args.report is not None:
            args.report.write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    sys.exit(0 if main()['outcome'] in ('pass', 'read_only_ok') else 1)
