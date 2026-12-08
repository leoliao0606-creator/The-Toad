#!/usr/bin/env python3
"""Bounded commissioning tests; --run explicitly authorizes calibration/motion.

Default: encoder-noise capture only, with the motor disabled. Each energized
trial is owned/timed/limited by firmware v10, never by Python timing alone.
Results and CSV are saved locally. All exits send ESTOP. Gains are RAM-only.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import queue
import statistics
import sys
import threading
import time

from motor_profiles import SUPPLY_V
from usb_control import MotorLink


class BenchError(RuntimeError):
    pass


FIELDS = ('axis', 'seq', 'ms', 'pos', 'vel_raw', 'vel', 'target', 'vq',
          'enabled', 'mag', 'i2c_errors', 'loop_us', 'tx_dropped', 'sensor_ok')
INTEGER_FIELDS = {'axis', 'seq', 'ms', 'enabled', 'mag', 'i2c_errors',
                  'loop_us', 'tx_dropped', 'sensor_ok'}


def parse_sample(line):
    if not line.startswith('DATA '):
        return None
    parts = line.split()[1:]
    if len(parts) != len(FIELDS):
        raise BenchError('Malformed telemetry: ' + line)
    data = {key: int(value) if key in INTEGER_FIELDS else float(value)
            for key, value in zip(FIELDS, parts)}
    if not all(math.isfinite(x) for x in data.values()):
        raise BenchError('Non-finite telemetry')
    return data


def validate_capture(samples, axis, minimum=30):
    if len(samples) < minimum:
        raise BenchError('Insufficient telemetry samples')
    first = samples[0]
    for previous, sample in zip(samples, samples[1:]):
        if sample['seq'] != previous['seq'] + 1 or not 1 <= sample['ms'] - previous['ms'] <= 70:
            raise BenchError('Telemetry gap: cannot assess this trial reliably')
    for sample in samples:
        if sample['axis'] != axis or not sample['sensor_ok']:
            raise BenchError('Wrong axis or failed sensor in telemetry')
        if sample['i2c_errors'] != first['i2c_errors'] or sample['tx_dropped'] != first['tx_dropped']:
            raise BenchError('I2C error or dropped output during capture')
        if not sample['mag'] & 0x20 or sample['mag'] & 0x08:
            raise BenchError('Magnet absent or field too strong')


def noise_metrics(samples, axis):
    validate_capture(samples, axis, minimum=80)
    if any(s['enabled'] for s in samples):
        raise BenchError('Noise measurement requires motor disabled')
    angles = [s['pos'] for s in samples]
    result = {'samples': len(samples), 'position_pp_rad': max(angles) - min(angles),
              'position_std_rad': statistics.pstdev(angles),
              'raw_velocity_rms': math.sqrt(statistics.mean(s['vel_raw'] ** 2 for s in samples)),
              'filtered_velocity_rms': math.sqrt(statistics.mean(s['vel'] ** 2 for s in samples)),
              'weak_field': any(s['mag'] & 0x10 for s in samples)}
    # Eight AS5600 counts peak-to-peak, two counts standard deviation. These
    # are commissioning gates, not claims about sensor accuracy or linearity.
    result['acceptable'] = result['position_pp_rad'] <= 0.0123 and result['position_std_rad'] <= 0.0031
    return result


def watchdog_metrics(samples, axis):
    validate_capture(samples, axis)
    active = [s for s in samples if s['enabled']]
    if not active:
        raise BenchError('No active samples in watchdog test')
    after_start = [s for s in samples if s['ms'] > active[0]['ms']]
    first_stopped = next((s for s in after_start if not s['enabled']), None)
    if first_stopped is None:
        raise BenchError('Watchdog never disabled motor')
    tail = [s for s in samples if s['ms'] >= first_stopped['ms']]
    elapsed = first_stopped['ms'] - active[0]['ms']
    if not 900 <= elapsed <= 1100 or any(s['enabled'] for s in tail):
        raise BenchError('Heartbeat stop timing or latch failed')
    return {'shutdown_ms_from_first_active_sample': elapsed,
            'disabled_observation_ms': tail[-1]['ms'] - tail[0]['ms'],
            'all_later_samples_disabled': True}


def trial_metrics(samples, axis, mode, voltage_limit=1.0, travel_limit=None, trial_start=0.0):
    validate_capture(samples, axis)
    active = [s for s in samples if s['enabled']]
    if len(active) < 45:
        raise BenchError('Too little active trial data')
    if max(abs(s['vq']) for s in active) > voltage_limit + 0.001:
        raise BenchError('Trial exceeded the {:.2f} V cap'.format(voltage_limit))
    start = trial_start if travel_limit is not None else 0.0
    limit = travel_limit + 0.001 if travel_limit is not None else 0.401
    if max(abs(s['pos'] - start) for s in active) > limit:
        raise BenchError('Trial exceeded travel limit')
    # Ignore 150 ms after each command transition when assessing hunting.
    stable = []
    changed = active[0]['ms']
    target = active[0]['target']
    segments = []
    current = []
    for sample in active:
        if abs(sample['target'] - target) > 1e-5:
            if current:
                segments.append(current)
            current = []
            target, changed = sample['target'], sample['ms']
        if sample['ms'] - changed >= (500 if travel_limit is not None and mode == 'POS' else 150):
            stable.append(sample)
            current.append(sample)
    if current:
        segments.append(current)
    if not stable:
        raise BenchError('No settled telemetry segments')
    tracking = [s for s in stable if abs(s['target']) > 0.01] if mode == 'VEL' else stable
    if not tracking:
        raise BenchError('No nonzero test target')
    errors = [(s['target'] - (s['vel'] if mode == 'VEL' else s['pos'])) for s in tracking]
    rms = math.sqrt(statistics.mean(e * e for e in errors))
    ripple = max((statistics.pstdev(s['vel'] for s in seg) for seg in segments if len(seg) >= 4), default=0)
    reverse_fraction = (statistics.mean(s['vel'] * s['target'] < -0.01 for s in tracking)
                        if mode == 'VEL' else 0.0)
    excursion = max(s['pos'] for s in active) - min(s['pos'] for s in active)
    saturated = statistics.mean(abs(s['vq']) > 0.95 * voltage_limit for s in active)
    terminal_error = max((abs(statistics.mean(s['target'] - s['pos'] for s in seg[-10:]))
                          for seg in segments if len(seg) >= 10), default=float('inf')) if mode == 'POS' else None
    amplitude = max(abs(s['target']) for s in active) if mode == 'VEL' else max(s['target'] for s in active) - min(s['target'] for s in active)
    settled_rms = rms
    if mode == 'POS' and travel_limit is not None and amplitude > 0.1:
        # A large move can still be decelerating after the initial blanking interval.
        # Measure holding ripple and error over the final half-second of each plateau.
        tails = [[sample for sample in seg if sample['ms'] >= seg[-1]['ms'] - 500]
                 for seg in segments if seg[-1]['ms'] - seg[0]['ms'] >= 500]
        if not tails:
            raise BenchError('No complete settling window in large position trial')
        ripple = max(statistics.pstdev(sample['vel'] for sample in tail) for tail in tails)
        settled_rms = max(math.sqrt(statistics.mean(
            (sample['target'] - sample['pos']) ** 2 for sample in tail)) for tail in tails)
    ripple_limit = max(0.22, 0.35 * amplitude) if mode == 'VEL' else 0.22
    unstable = ripple > ripple_limit or reverse_fraction > 0.20
    if mode == 'VEL':
        usable = (not unstable and rms < 0.68 * amplitude and excursion > 0.025 and saturated < 0.15)
    else:
        usable = not unstable and settled_rms < 0.025 and terminal_error <= 0.010 and saturated < 0.15
    return {'tracking_rms': rms, 'settled_rms': settled_rms, 'velocity_ripple': ripple, 'reverse_fraction': reverse_fraction,
            'excursion_rad': excursion, 'saturated_fraction': saturated,
            'unstable': unstable, 'usable': usable,
            'terminal_position_error': terminal_error,
            'score': (rms + 0.25 * ripple) / max(amplitude, 0.001) + 0.1 * saturated}


class Bench:
    def __init__(self, port, axis, directory):
        self.axis, self.directory = axis, directory
        self.events = queue.Queue()
        self.samples = []
        self.lock = threading.Lock()
        self.stage = 'connect'
        self.csv_file = (directory / 'telemetry.csv').open('w', newline='')
        self.raw_file = (directory / 'protocol.txt').open('w')
        self.writer = csv.DictWriter(self.csv_file, fieldnames=('stage',) + FIELDS)
        self.writer.writeheader()
        try:
            self.link = MotorLink(port, on_line=self.on_line)
            self.wait('OK ESTOP', 3, allow_faults=True)
            self.info = self.command('INFO', expected='INFO THREE_AXIS_FOC ')
            self.capabilities = dict(item.split('=', 1) for item in self.info.split() if '=' in item)
            if self.capabilities.get('version') not in ('10', '11', '12'):
                raise BenchError('Unsupported firmware version')
        except BaseException:
            if hasattr(self, 'link'):
                self.link.close()
            self.csv_file.close()
            self.raw_file.close()
            raise

    def on_line(self, line):
        self.raw_file.write(line + '\n')
        self.raw_file.flush()
        try:
            sample = parse_sample(line)
            if sample is not None:
                with self.lock:
                    self.samples.append(sample)
                self.writer.writerow(dict(stage=self.stage, **sample))
            else:
                print(line, flush=True)
            self.events.put(line)
        except Exception as exc:
            self.events.put('LINK_ERROR ' + str(exc))

    def wait(self, prefix, timeout=3, allow_faults=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.link.failure is not None:
                raise BenchError('USB connection failed')
            try:
                line = self.events.get(timeout=0.05)
            except queue.Empty:
                continue
            if line.startswith(prefix):
                return line
            if line.startswith(('ERR ', 'LINK_ERROR ', 'READY ')):
                raise BenchError(line)
            if not allow_faults and (line.startswith('EVENT FAULT ') or ' ABORTED' in line):
                raise BenchError(line)
        raise BenchError('Timed out waiting for ' + prefix)

    def command(self, command, expected=None):
        self.raw_file.write('SEND ' + command + '\n')
        self.link.send(command)
        return self.wait(expected or 'OK ' + command.split()[0],
                         allow_faults=command == 'ESTOP')

    def begin_capture(self, stage, duration):
        self.stage = stage
        with self.lock:
            offset = len(self.samples)
        self.command('STREAM {} 50 {}'.format(self.axis, duration))
        return offset

    def end_capture(self, offset, timeout):
        self.wait('EVENT STREAM {} DONE'.format(self.axis), timeout)
        self.csv_file.flush()
        with self.lock:
            return list(self.samples[offset:])

    def noise(self, stage='noise'):
        offset = self.begin_capture(stage, 3000)
        return noise_metrics(self.end_capture(offset, 4), self.axis)

    def trial(self, mode, amplitude, stage, duration=1800, voltage_limit=1.0, travel_limit=None):
        offset = self.begin_capture(stage, duration + 500)
        command = 'TEST' if voltage_limit > 3 else 'TRIAL'
        profile = {'VEL': 'REV', 'POS': 'STEP'}[mode] if command == 'TEST' else mode
        started = self.command('{} {} {} {} {}'.format(command, self.axis, profile, amplitude, duration),
                     expected='OK {} {} STARTED'.format(command, self.axis))
        self.wait('EVENT {} {} DONE'.format(command, self.axis), duration / 1000 + 2)
        samples = self.end_capture(offset, 2)
        status = self.command('STATUS ' + str(self.axis), expected='STATUS ' + str(self.axis) + ' ')
        if 'enabled=0 ' not in status or 'fault=NONE ' not in status:
            raise BenchError('Trial did not finish disabled without fault')
        start = float(started.split(' start=', 1)[1].split()[0]) if travel_limit is not None else 0.0
        return trial_metrics(samples, self.axis, mode, voltage_limit, travel_limit, start)

    def close(self):
        self.link.close()
        self.csv_file.close()
        self.raw_file.close()


def tune(bench, args, report):
    axis = args.axis
    bench.command('CLEARSTOP')
    if args.allow_weak:
        bench.command('ALLOWWEAK {} ON'.format(axis))
    bench.command('CLEAR ' + str(axis))
    bench.command('SENSOR_DT {} 0.002'.format(axis))
    report['sensor_velocity_interval_s'] = 0.002
    report['noise'] = bench.noise()
    if not report['noise']['acceptable']:
        raise BenchError('Encoder is moving/noisy with motor disabled; no motion tests run')
    if not args.run:
        report['outcome'] = 'noise_only'
        return
    if args.reuse_calibration:
        status = bench.command('STATUS ' + str(axis), expected='STATUS ' + str(axis) + ' ')
        fields = dict(item.split('=', 1) for item in status.split() if '=' in item)
        if (fields.get('configured') != '1' or fields.get('calibrated') != '1' or
                abs(float(fields.get('supply', 'nan')) - args.supply) > 0.01 or
                int(fields.get('poles', '0')) != args.poles):
            if bench.capabilities.get('saved_calibration') != '1':
                raise BenchError('Existing calibration/configuration does not match this run')
            bench.command('LIMIT {} 1.0 0.5 1.0'.format(axis))
            bench.command('CONFIG {} {} {}'.format(axis, args.supply, args.poles))
            bench.command('LOAD_CAL ' + str(axis))
    else:
        bench.command('CONFIG {} {} {}'.format(axis, args.supply, args.poles))
    voltage_limit = args.voltage
    firmware_cap = float(bench.capabilities.get('trial_voltage_cap', '1.0'))
    if bench.capabilities.get('version') == '12' and bench.capabilities.get('stress') == '1':
        firmware_cap = float(bench.capabilities.get('continuous_voltage', firmware_cap))
    if not 0.0 < voltage_limit <= min(6.0, firmware_cap):
        raise BenchError('Requested tuning voltage exceeds the allowed trial range')
    if voltage_limit > 3:
        bench.command('POWER {} FULL'.format(axis))
        bench.command('GUARD {} {} {}'.format(axis, args.travel_guard, args.speed_guard))
        bench.command('SENSOR_DT {} 0.005'.format(axis))
        report['sensor_velocity_interval_s'] = 0.005
    report['trial_voltage_V'] = voltage_limit
    travel_limit = args.travel_guard if voltage_limit > 3 else None
    speed_limit = args.reference_speed if voltage_limit > 3 else 0.5
    report['motion_profile'] = dict(step_degrees=args.step_degrees, velocity_rad_s=args.velocity,
                                    reference_rad_s=speed_limit, travel_guard_rad=travel_limit,
                                    speed_guard_rad_s=args.speed_guard if travel_limit is not None else None)
    bench.command('LIMIT {} {} {} 1.0'.format(axis, voltage_limit, speed_limit))
    bench.command('PID {} VEL 0.2 0 0 50'.format(axis))
    bench.command('PID {} POS 2 0 0 0'.format(axis))
    bench.command('FILTER {} 0.02'.format(axis))
    if not args.reuse_calibration:
        bench.command('CAL ' + str(axis), expected='OK CAL {} STARTED'.format(axis))
        bench.wait('EVENT CAL {} DONE'.format(axis), 6)
    bench.command('ZERO ' + str(axis))
    # Quantization-aware velocity estimate: configurable and independently logged.
    report['post_cal_noise'] = bench.noise('post_cal_noise')
    if not report['post_cal_noise']['acceptable']:
        raise BenchError('Encoder noise/motion after alignment; no gain search run')
    candidates = []
    report['trials'] = candidates
    best = None
    seed_p, seed_i = args.velocity_seed
    velocity_candidates = [(seed_p, seed_i)]
    for factor in (0.75, 1.25):
        velocity_candidates.extend([(seed_p * factor, seed_i), (seed_p, seed_i * factor)])
    if args.position_only:
        best = {'P': seed_p, 'I': seed_i, 'source': 'operator seed'}
        velocity_candidates.clear()
    for p, integral in velocity_candidates:
        bench.command('PID {} VEL {:.6g} {:.6g} 0 50'.format(axis, p, integral))
        result = bench.trial('VEL', args.velocity, 'velocity_PI_{:.6g}_{:.6g}'.format(p, integral),
                             duration=3800 if voltage_limit > 3 else 1800,
                             voltage_limit=voltage_limit, travel_limit=travel_limit)
        entry = dict(mode='VEL', P=p, I=integral, D=0.0, **result)
        candidates.append(entry)
        if result['unstable']:
            print('Velocity candidate rejected for oscillation; continuing', flush=True)
            continue
        if result['usable'] and (best is None or entry['score'] < best['score']):
            best = entry
    if best is None:
        raise BenchError('No nearby velocity PI candidate tracked within the test limits')
    bench.command('PID {} VEL {} {} 0 50'.format(axis, best['P'], best['I']))
    report['velocity_candidate'] = best
    step = math.radians(args.step_degrees)
    passing_positions = []
    for factor in (1.0, 0.75, 1.25):
        p = args.position_seed * factor
        bench.command('PID {} POS {} 0 0 0'.format(axis, p))
        result = bench.trial('POS', step, 'position_P_{}'.format(p), duration=5000, voltage_limit=voltage_limit, travel_limit=travel_limit)
        entry = dict(mode='POS', P=p, I=0.0, D=0.0, **result)
        candidates.append(entry)
        if result['unstable']:
            print('Position candidate rejected for oscillation; continuing', flush=True)
            continue
        if result['usable']:
            passing_positions.append(entry)
    if not passing_positions:
        raise BenchError('No usable position controller under the test limits')
    report['position_confirmations'] = []
    for best_pos in sorted(passing_positions, key=lambda entry: entry['score']):
        gain = best_pos['P']
        bench.command('PID {} POS {} 0 0 0'.format(axis, gain))
        confirmation = bench.trial('POS', -step, 'position_confirmation_{}'.format(gain),
                                   duration=5000, voltage_limit=voltage_limit,
                                   travel_limit=travel_limit)
        report['position_confirmations'].append(dict(P=gain, **confirmation))
        if confirmation['usable'] and not confirmation['unstable']:
            report['position_candidate'] = best_pos
            report['confirmation'] = confirmation
            break
        print('Position P={} failed reverse confirmation; trying next passing gain'.format(gain),
              flush=True)
    else:
        raise BenchError('No position candidate passed reverse confirmation')
    bench.command('MODE {} POS'.format(axis))
    report['outcome'] = 'candidate_validated_at_small_test_amplitude'
    report['apply_commands'] = ['PID {} VEL {} {} 0 50'.format(axis, best['P'], best['I']),
                                'PID {} POS {} 0 0 0'.format(axis, best_pos['P'])]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--axis', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--voltage', type=float, default=3.0, help='Trial voltage cap in V (default 3)')
    parser.add_argument('--velocity-seed', type=float, nargs=2, default=(0.4, 0.2),
                        metavar=('P', 'I'), help='Starting velocity PI gains')
    parser.add_argument('--step-degrees', type=float, default=math.degrees(0.06))
    parser.add_argument('--velocity', type=float, default=0.25, help='Reversal target in rad/s')
    parser.add_argument('--reference-speed', type=float, help='Reference speed cap in rad/s')
    parser.add_argument('--travel-guard', type=float, default=0.35, help='Maximum travel from trial start in rad')
    parser.add_argument('--speed-guard', type=float, default=3.0, help='Measured overspeed trip in rad/s')
    parser.add_argument('--position-only', action='store_true',
                        help='Keep the supplied velocity PI gains and tune position P')
    parser.add_argument('--position-seed', type=float, default=60.0,
                        help='Starting position P gain')
    parser.add_argument('--supply', type=float, default=SUPPLY_V)
    parser.add_argument('--poles', type=int, default=11)
    parser.add_argument('--allow-weak', action='store_true', help='Explicitly accept weak-field status')
    parser.add_argument('--run', action='store_true', help='Run calibration and bounded motor tests')
    parser.add_argument('--reuse-calibration', action='store_true', help='Use matching RAM or saved flash calibration; skip alignment sweep')
    parser.add_argument('--output', type=Path, help='New output directory; existing directories are refused')
    args = parser.parse_args()
    if args.reference_speed is None:
        args.reference_speed = 8.0 if args.position_only and args.voltage > 3 else 0.5
    if not (0 < args.step_degrees <= 360 and 0 < args.velocity <= args.reference_speed
            <= 80 and 0 < args.speed_guard <= 100 and 0 < args.travel_guard <= 500):
        parser.error('Invalid step, reference speed, or motion guard')
    if args.voltage <= 3 and (args.step_degrees > math.degrees(0.06) or args.velocity > 0.25
                              or args.reference_speed > 0.5):
        parser.error('Larger motion requires the guarded TEST path (--voltage above 3)')
    if args.voltage > 3 and (math.radians(args.step_degrees) >= args.travel_guard
                            or (not args.position_only and 1.33 * args.velocity >= args.travel_guard)):
        parser.error('Travel guard must exceed the step and expected reversal travel')
    if not math.isfinite(args.supply) or not 8 <= args.supply <= 30 or not 1 <= args.poles <= 64:
        parser.error('Supply must be 8..30 V and pole pairs 1..64')
    if not all(math.isfinite(gain) and gain > 0
               for gain in (*args.velocity_seed, args.position_seed)):
        parser.error('Seed gains must be finite and positive')
    directory = args.output or Path('logs') / time.strftime('tune-%Y%m%d-%H%M%S')
    directory.mkdir(parents=True, exist_ok=False)
    report = {'axis': args.axis, 'port': args.port, 'motor_tests_requested': args.run,
              'weak_field_override_requested': args.allow_weak,
              'reused_calibration': args.reuse_calibration, 'evaluation_revision': 3,
              'supply_V': args.supply, 'pole_pairs': args.poles,
              'firmware_version': 10, 'outcome': 'incomplete'}
    bench = None
    try:
        bench = Bench(args.port, args.axis, directory)
        report['firmware_version'] = int(bench.capabilities['version'])
        tune(bench, args, report)
    except (Exception, KeyboardInterrupt) as exc:
        report['outcome'] = 'aborted'
        report['reason'] = str(exc) or 'Interrupted'
        print('STOPPED:', report['reason'], flush=True)
    finally:
        if bench is not None:
            try:
                # Never leave a rejected candidate installed, even while disabled.
                if args.run and report['outcome'] != 'candidate_validated_at_small_test_amplitude':
                    bench.command('ESTOP')
                    bench.command('PID {} VEL 0.2 0 0 50'.format(args.axis))
                    bench.command('PID {} POS 2 0 0 0'.format(args.axis))
                    bench.command('MODE {} POS'.format(args.axis))
            except Exception:
                pass
            bench.close()
        (directory / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
        print('Results:', directory.resolve(), flush=True)
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report['outcome'] in ('noise_only', 'candidate_validated_at_small_test_amplitude') else 1


if __name__ == '__main__':
    sys.exit(main())
