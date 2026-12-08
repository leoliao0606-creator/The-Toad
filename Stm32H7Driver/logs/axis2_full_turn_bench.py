"""Axis 2 full-turn bench test. Run from the Stm32H7Driver directory."""
import argparse
import csv
from contextlib import suppress
from datetime import datetime
from math import cos, degrees, isfinite, pi, radians, sin, sqrt, tau
from pathlib import Path
from queue import Empty, Queue
from statistics import mean
import sys
from time import monotonic, sleep

CYCLES = 20
CYCLE_SECONDS = 5.0
UPDATE_SECONDS = 0.02
MAX_TRAVEL_ERROR = radians(15)
MAX_TRACKING_ERROR = radians(25)
MAX_MEASURED_SPEED = 6.0
DEFAULT_VOLTAGE = 3
MAX_CONTINUOUS_VOLTAGE = 6
STREAM_CYCLES = 6
MAX_REFERENCE_SPEED = 5
PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))

from autotune import FIELDS, parse_sample
from motor_profiles import PROFILES
from usb_control import MotorLink


def reference(elapsed):
    phase = tau * ((elapsed % CYCLE_SECONDS) / CYCLE_SECONDS)
    return pi * (1 - cos(phase)), pi * tau / CYCLE_SECONDS * sin(phase)


class Bench:
    def __init__(self, link, replies, log, voltage, telemetry_file):
        self.link = link
        self.replies = replies
        self.log = log
        self.voltage = voltage
        self.telemetry_file = telemetry_file
        self.telemetry = csv.DictWriter(telemetry_file, fieldnames=FIELDS)
        self.telemetry.writeheader()
        self.voltage_peak = 0.0
        self.active_samples = 0
        self.samples_at_limit = 0

    def wait(self, prefix, timeout=0.5, *, ping=False, stopping=False, starting=False):
        deadline = monotonic() + timeout
        next_ping = monotonic()
        while monotonic() < deadline:
            now = monotonic()
            if ping and now >= next_ping:
                self.link.send('PING')
                next_ping = now + 0.25
            try:
                line = self.replies.get(timeout=max(0, min(0.05, deadline - monotonic())))
            except Empty:
                continue
            if line.startswith('DATA '):
                sample = parse_sample(line)
                if sample['axis'] == 2:
                    self.telemetry.writerow(sample)
                    if sample['enabled']:
                        voltage = abs(sample['vq'])
                        self.active_samples += 1
                        self.voltage_peak = max(self.voltage_peak, voltage)
                        self.samples_at_limit += voltage >= 0.98 * self.voltage
            elif not line.startswith(('OK TARGET ', 'POS ')):
                print(line, file=self.log, flush=True)
            if line.startswith(prefix):
                return line
            if stopping and line.startswith('EVENT FAULT ') and line.endswith(' ESTOP'):
                continue
            if starting and line.startswith('READY '):
                continue
            if line.startswith(('ERR ', 'EVENT FAULT ', 'LINK_ERROR ', 'READY ')) or line.endswith(' ABORTED'):
                raise RuntimeError(line)
        raise TimeoutError(f'Timed out waiting for {prefix}')

    def command(self, command, prefix=None):
        if not command.startswith(('TARGET ', 'POS')):
            print('> ' + command, file=self.log, flush=True)
        self.link.send(command)
        return self.wait(prefix or 'OK ' + command.split()[0])

    def confirm_startup_stop(self):
        # MotorLink sends the first ESTOP on open. A booting controller may miss it.
        for attempt in range(6):
            if attempt:
                print('> ESTOP (startup retry)', file=self.log, flush=True)
                self.link.send('ESTOP')
            try:
                self.wait('OK ESTOP', stopping=True, starting=True)
                return
            except TimeoutError:
                if attempt == 5:
                    raise TimeoutError('No STM32 reply to ESTOP on COM4. Check the ST-LINK connection and Nucleo power.') from None

    def prepare(self):
        self.confirm_startup_stop()
        info = self.command('INFO', 'INFO ')
        if 'version=13 ' not in info or 'board=NUCLEO_H753ZI ' not in info:
            raise RuntimeError('Expected the Nucleo firmware 13.')
        self.command('DIAG 2', 'OK DIAG 2')
        profile = PROFILES['gm5208']
        p, i = profile['velocity_pi']
        for setting in (
            'CLEARSTOP', 'ALLOWWEAK 2 OFF', 'CLEAR 2', f"CONFIG 2 12 {profile['pole_pairs']}",
            'POWER 2 FULL', f'LIMIT 2 {self.voltage} {MAX_REFERENCE_SPEED} 1',
            f'PID 2 VEL {p} {i} 0 1000', f"PID 2 POS {profile['position_p']} 0 0 0",
            'FILTER 2 0.02', 'SENSOR_DT 2 0.005', 'FFGAIN 2 1', 'MODE 2 POS', 'LOAD_CAL 2',
            'GUARD 2 0.26 2', 'TEST 2 SINE 0.087266 2000 0.5',
        ):
            self.command(setting)
        self.wait('EVENT TEST 2 DONE', timeout=3, ping=True)
        self.command('ZERO 2')

    def stop(self):
        self.link.send('ESTOP')
        self.wait('OK ESTOP', timeout=2, stopping=True)
        self.command('STREAM OFF')

    def report_voltage(self):
        if self.active_samples:
            percentage = 100 * self.samples_at_limit / self.active_samples
            report = (f'Axis 2 peak commanded Vq: {self.voltage_peak:.2f} V. '
                      f'{percentage:.1f}% of samples within 2% of the voltage cap.')
            print(report, flush=True)
            print(report, file=self.log, flush=True)

    def drive(self, csv_file):
        writer = csv.writer(csv_file)
        writer.writerow(('seconds', 'cycle', 'target_deg', 'position_deg', 'error_deg', 'velocity_deg_s'))
        self.command('STREAM 2 25 35000')
        self.command('ENABLE 2')
        start = monotonic()
        next_update = start
        last_update = start
        cycle_samples = []
        for cycle in range(1, CYCLES + 1):
            while True:
                sleep(max(0, next_update - monotonic()))
                now = monotonic()
                elapsed = min(now - start, CYCLES * CYCLE_SECONDS)
                if now - last_update > 0.20:
                    raise RuntimeError('Control updates paused for more than 200 ms.')
                last_update = now
                target, rate = reference(elapsed)
                self.command(f'TARGET 2 {target:.6f} {rate:.6f}', 'OK TARGET 2')
                feedback = self.command('POS', 'POS ').split()
                if feedback[7] != '010' or feedback[9] != 'NONE':
                    raise RuntimeError('Unexpected drive state: ' + ' '.join(feedback))
                position, velocity = float(feedback[2]), float(feedback[5])
                error = position - target
                writer.writerow((round(elapsed, 4), cycle, degrees(target), degrees(position),
                                 degrees(error), degrees(velocity)))
                if not all(isfinite(x) for x in (position, velocity)):
                    raise RuntimeError('Nonfinite position or speed.')
                if not -MAX_TRAVEL_ERROR <= position <= tau + MAX_TRAVEL_ERROR:
                    raise RuntimeError(f'Travel guard at {degrees(position):.1f} degrees.')
                if abs(velocity) > MAX_MEASURED_SPEED or abs(error) > MAX_TRACKING_ERROR:
                    raise RuntimeError(f'Speed or tracking guard: {degrees(velocity):.1f} deg/s, error {degrees(error):.1f} deg.')
                cycle_samples.append((degrees(position), degrees(error)))
                next_update = now + UPDATE_SECONDS
                if elapsed >= cycle * CYCLE_SECONDS:
                    break
            positions, errors = zip(*cycle_samples)
            rms_error = sqrt(mean(error * error for error in errors))
            print(f'Cycle {cycle}/{CYCLES}: {max(positions) - min(positions):.2f} deg measured travel, '
                  f'{rms_error:.2f} deg RMS error.', flush=True)
            csv_file.flush()
            self.telemetry_file.flush()
            cycle_samples.clear()
            if cycle % STREAM_CYCLES == 0 and cycle < CYCLES:
                self.command('STREAM 2 25 35000')
        self.command('DISABLE 2')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true', help='Arm Axis 2 and run the full-turn test')
    parser.add_argument('--voltage', type=int, choices=(DEFAULT_VOLTAGE, MAX_CONTINUOUS_VOLTAGE),
                        default=DEFAULT_VOLTAGE, help='Maximum commanded q-axis voltage (default 3 V)')
    args = parser.parse_args()
    print(f'Axis 2: {CYCLES} x (0 to 360 to 0 degrees), {CYCLE_SECONDS:g} s per cycle, {args.voltage} V cap.')
    if not args.run:
        return
    output = PROJECT / 'logs' / datetime.now().strftime('axis2-full-turn-%Y%m%d-%H%M%S')
    output.mkdir(exist_ok=False)
    print('Results: ' + str(output), flush=True)
    replies = Queue()
    with (output / 'protocol.txt').open('w', encoding='utf-8') as log, \
            (output / 'samples.csv').open('w', newline='', encoding='utf-8') as csv_file, \
            (output / 'drive.csv').open('w', newline='', encoding='utf-8') as telemetry_file, \
            MotorLink('COM4', on_line=replies.put, heartbeat=False) as link:
        bench = Bench(link, replies, log, args.voltage, telemetry_file)
        try:
            bench.prepare()
            bench.drive(csv_file)
            bench.stop()
            bench.command('DIAG 2', 'OK DIAG 2')
        except (Exception, KeyboardInterrupt) as exc:
            print(f'Aborted: {type(exc).__name__}: {exc}', file=log, flush=True)
            with suppress(Exception):
                bench.stop()
                bench.command('DIAG 2', 'OK DIAG 2')
            raise
        finally:
            bench.report_voltage()
    print('Completed 20 full-turn round trips. ESTOP acknowledged.')


if __name__ == '__main__':
    main()
