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


def trial_metrics(samples, axis, mode):
    validate_capture(samples, axis)
    active = [s for s in samples if s['enabled']]
    if len(active) < 45:
        raise BenchError('Too little active trial data')
    if max(abs(s['vq']) for s in active) > 1.001:
        raise BenchError('Trial exceeded the 1 V cap')
    if max(abs(s['pos']) for s in active) > 0.401:
        raise BenchError('Trial exceeded travel from zero')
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
        if sample['ms'] - changed >= 150:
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
    saturated = statistics.mean(abs(s['vq']) > 0.95 for s in active)
    terminal_error = max((abs(statistics.mean(s['target'] - s['pos'] for s in seg[-10:]))
                          for seg in segments if len(seg) >= 10), default=float('inf')) if mode == 'POS' else None
    # A high-ripple result stops the entire search, rather than testing stronger gains.
    unstable = ripple > 0.22 or reverse_fraction > 0.20
    amplitude = max(abs(s['target']) for s in active) if mode == 'VEL' else max(s['target'] for s in active) - min(s['target'] for s in active)
    if mode == 'VEL':
        usable = (not unstable and rms < 0.68 * amplitude and excursion > 0.025 and saturated < 0.15)
    else:
        usable = not unstable and rms < 0.025 and terminal_error <= 0.010 and saturated < 0.15
    return {'tracking_rms': rms, 'velocity_ripple': ripple, 'reverse_fraction': reverse_fraction,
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
            if self.capabilities.get('version') not in ('10', '11'):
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

    def trial(self, mode, amplitude, stage, duration=1800):
        offset = self.begin_capture(stage, duration + 500)
        self.command('TRIAL {} {} {} {}'.format(self.axis, mode, amplitude, duration),
                     expected='OK TRIAL {} STARTED'.format(self.axis))
        self.wait('EVENT TRIAL {} DONE'.format(self.axis), duration / 1000 + 2)
        samples = self.end_capture(offset, 2)
        status = self.command('STATUS ' + str(self.axis), expected='STATUS ' + str(self.axis) + ' ')
        if 'enabled=0 ' not in status or 'fault=NONE ' not in status:
            raise BenchError('Trial did not finish disabled without fault')
        return trial_metrics(samples, self.axis, mode)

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
            raise BenchError('Existing calibration/configuration does not match this run')
    else:
        bench.command('CONFIG {} {} {}'.format(axis, args.supply, args.poles))
    bench.command('LIMIT {} 1.0 0.5 1.0'.format(axis))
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
    for p in (0.2, 0.4, 0.6, 0.8):
        bench.command('PID {} VEL {} 0 0 50'.format(axis, p))
        result = bench.trial('VEL', 0.25, 'velocity_P_{}'.format(p))
        entry = dict(mode='VEL', P=p, I=0.0, D=0.0, **result)
        candidates.append(entry)
        if result['unstable']:
            raise BenchError('Velocity oscillation detected; search stopped')
        if result['usable'] and (best is None or entry['score'] < best['score']):
            best = entry
        if result['usable'] and result['tracking_rms'] < 0.06:
            break
    if best is None:
        raise BenchError('No usable proportional velocity controller under the test limits')
    # Match the P-trial input: normalizing scores is insufficient when stiction
    # makes the plant nonlinear. Do not retry the previously unstable I=0.5.
    best_p = best['P']
    for integral in (0.02, 0.10, 0.20, 0.40):
        bench.command('PID {} VEL {} {} 0 50'.format(axis, best_p, integral))
        result = bench.trial('VEL', 0.25, 'velocity_I_{}'.format(integral))
        entry = dict(mode='VEL', P=best_p, I=integral, D=0.0, **result)
        candidates.append(entry)
        if result['unstable']:
            raise BenchError('Velocity integral oscillation detected; search stopped')
        if result['usable'] and entry['score'] < best['score']:
            best = entry
    bench.command('PID {} VEL {} {} 0 50'.format(axis, best['P'], best['I']))
    report['velocity_candidate'] = best
    best_pos = None
    for p in (1.0, 2.0, 4.0, 8.0, 12.0):
        bench.command('PID {} POS {} 0 0 0'.format(axis, p))
        result = bench.trial('POS', 0.06, 'position_P_{}'.format(p), duration=5000)
        entry = dict(mode='POS', P=p, I=0.0, D=0.0, **result)
        candidates.append(entry)
        if result['unstable']:
            raise BenchError('Position oscillation detected; search stopped')
        if result['usable'] and (best_pos is None or entry['score'] < best_pos['score']):
            best_pos = entry
    if best_pos is None:
        raise BenchError('No usable position controller under the test limits')
    bench.command('PID {} POS {} 0 0 0'.format(axis, best_pos['P']))
    report['position_candidate'] = best_pos
    report['confirmation'] = bench.trial('POS', -0.06, 'position_confirmation', duration=5000)
    if not report['confirmation']['usable'] or report['confirmation']['unstable']:
        raise BenchError('Independent negative-position confirmation failed')
    bench.command('MODE {} POS'.format(axis))
    report['outcome'] = 'candidate_validated_at_small_test_amplitude'
    report['apply_commands'] = ['PID {} VEL {} {} 0 50'.format(axis, best['P'], best['I']),
                                'PID {} POS {} 0 0 0'.format(axis, best_pos['P'])]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--axis', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--supply', type=float, default=12.0)
    parser.add_argument('--poles', type=int, default=11)
    parser.add_argument('--allow-weak', action='store_true', help='Explicitly accept weak-field status')
    parser.add_argument('--run', action='store_true', help='Run calibration and bounded motor tests')
    parser.add_argument('--reuse-calibration', action='store_true', help='Require matching RAM calibration; skip alignment sweep')
    parser.add_argument('--output', type=Path, help='New output directory; existing directories are refused')
    args = parser.parse_args()
    if not math.isfinite(args.supply) or not 8 <= args.supply <= 30 or not 1 <= args.poles <= 64:
        parser.error('Supply must be 8..30 V and pole pairs 1..64')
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
