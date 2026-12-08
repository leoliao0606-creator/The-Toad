"""Run guarded Axis 1 bench steps."""
import argparse
import math
from pathlib import Path
from queue import Empty, Queue
from statistics import mean
import sys
from time import monotonic, strftime

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--run', action='store_true', help='Arm and run the guarded Axis 1 test')
parser.add_argument('--axis1-probe', action='store_true',
                    help='Run a 15-second, 1 V meter probe (default: two seconds at 3 V)')
args = parser.parse_args()
if not args.run:
    parser.error('Use --run only when Axis 1 is clear to move.')

voltage = 1 if args.axis1_probe else 3
# Firmware limits each STEP to 8000 ms.
step_durations_ms = (7500, 7500) if args.axis1_probe else (2000,)
test_duration_ms = sum(step_durations_ms)

project = Path.cwd()
if not (project / 'usb_control.py').is_file():
    parser.error('Run from the Stm32H7Driver folder.')
sys.path.insert(0, str(project))

from autotune import parse_sample
from usb_control import MotorLink

log_path = project / 'logs' / strftime('guarded-bench-%Y%m%d-%H%M%S.txt')
print(f'Bench log: {log_path}', flush=True)
with log_path.open('x', encoding='utf-8') as log:
    def record(line):
        print(line, file=log, flush=True)
        if not line.startswith('DATA '):
            print(line, flush=True)

    lines = Queue()
    with MotorLink('COM4', on_line=lines.put) as link:
        def wait(prefix, timeout=3, startup=False, samples=None):
            deadline = monotonic() + timeout
            while monotonic() < deadline:
                try:
                    line = lines.get(timeout=max(0, deadline - monotonic()))
                except Empty:
                    break
                record(line)
                if line.startswith(prefix):
                    return line
                if startup and line.startswith('EVENT FAULT ') and line.endswith(' ESTOP'):
                    continue
                if line.startswith(('ERR ', 'EVENT FAULT ', 'LINK_ERROR ')) or line.endswith(' ABORTED'):
                    raise RuntimeError(line)
                if samples is not None and line.startswith('DATA '):
                    samples.append(parse_sample(line))
            raise RuntimeError(f'Missing reply: {prefix}')

        def command(line, expected=None, samples=None):
            record('> ' + line)
            link.send(line)
            return wait(expected or 'OK ' + line.split()[0], samples=samples)

        wait('OK ESTOP', startup=True)
        info = command('INFO', 'INFO ')
        if 'version=13 ' not in info or 'board=NUCLEO_H753ZI ' not in info:
            raise RuntimeError('This run requires STM32 Nucleo firmware 13.')
        command('DIAG 1', 'OK DIAG 1')
        command('CLEARSTOP')

        for setting in (
            'ALLOWWEAK 1 ON', 'CLEAR 1', 'CONFIG 1 12 11', 'POWER 1 FULL',
            f'LIMIT 1 {voltage} 1 1', 'PID 1 VEL 0.4 8 0 1000', 'PID 1 POS 60 0 0 0',
            'SENSOR_DT 1 0.005', 'LOAD_CAL 1', 'GUARD 1 0.26 2',
        ):
            command(setting)
        samples = []
        command(f'STREAM 1 25 {test_duration_ms + 600}')
        for duration_ms in step_durations_ms:
            command(f'TEST 1 STEP 0.087266 {duration_ms}', samples=samples)
            wait('EVENT TEST 1 DONE', timeout=duration_ms / 1000 + 2, samples=samples)
        wait('EVENT STREAM 1 DONE', timeout=2, samples=samples)
        command('STATUS 1', 'STATUS 1 ')
        command('DIAG 1', 'OK DIAG 1')
        active = [sample for sample in samples if sample['enabled']]
        if len(active) < test_duration_ms / 50 or any(not sample['sensor_ok'] for sample in active):
            raise RuntimeError('Axis 1: incomplete or invalid active telemetry.')
        pos = [sample['pos'] for sample in active]
        rms = math.sqrt(mean((sample['target'] - sample['pos']) ** 2 for sample in active))
        record(f'Axis 1: {len(active)} samples, travel={math.degrees(max(pos) - min(pos)):.2f} deg, '
               f'RMS error={math.degrees(rms):.2f} deg, peak commanded Vq='
               f'{max(abs(sample["vq"]) for sample in active):.2f} V.')
        command('ESTOP', 'EVENT FAULT 1 ESTOP')
        wait('OK ESTOP', startup=True)
