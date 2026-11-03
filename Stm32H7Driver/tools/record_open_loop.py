"""Observe an open-loop turn with the encoder; never use it for commutation."""
import argparse
import json
import math
from pathlib import Path
import statistics
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import Bench, BenchError, validate_capture


def measure_rotation(samples, moving_ms=9000):
    validate_capture(samples, 1, minimum=int((moving_ms + 1000) / 20) - 10)
    first_ms = samples[0]['ms']
    def window(start, end):
        return [s for s in samples if start <= s['ms'] - first_ms <= end]
    baseline, finish = window(250, 400), window(moving_ms + 650, moving_ms + 800)
    if len(baseline) < 5 or len(finish) < 5:
        raise BenchError('Missing aligned start or final hold samples')
    start = statistics.mean(s['pos'] for s in baseline)
    end = statistics.mean(s['pos'] for s in finish)
    delta = end - start
    moving = window(800, moving_ms + 200)
    ts = [(s['ms'] - first_ms) / 1000 for s in moving]
    ps = [s['pos'] for s in moving]
    mt, mp = statistics.mean(ts), statistics.mean(ps)
    slope = sum((t-mt)*(p-mp) for t,p in zip(ts,ps)) / sum((t-mt)**2 for t in ts)
    residual = math.sqrt(statistics.mean((p-mp-slope*(t-mt))**2 for t,p in zip(ts,ps)))
    return {'encoder_turns': delta / (2 * math.pi), 'encoder_delta_rad': delta,
            'encoder_delta_degrees': math.degrees(delta),
            'one_turn_within_0_1_rad': abs(abs(delta) - 2*math.pi) <= 0.1,
            'linear_fit_speed_rad_s': slope,
            'commanded_speed_rad_s': 2 * math.pi / (moving_ms / 1000),
            'linear_fit_position_residual_rms_rad': residual,
            'weak_field': any(s['mag'] & 0x10 for s in samples),
            'samples': len(samples),
            'note': 'Encoder observer only; no PID/encoder commutation. Same-sensor measurement, not independent physical accuracy. DATA enabled/vq fields describe closed-loop state and are not used here.'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--volts', type=float, default=1.0)
    parser.add_argument('--speed', type=float, help='Observer test speed: 0.7..2 rad/s')
    args = parser.parse_args()
    if not 0.3 <= args.volts <= 1.5:
        parser.error('Excitation must be 0.3..1.5 V')
    if args.speed is not None and not 0.7 <= args.speed <= 2.0:
        parser.error('Observer speed must be 0.7..2 rad/s')
    moving_ms = int(2*math.pi / args.speed * 1000 + 0.5) if args.speed is not None else 9000
    directory = Path('logs') / time.strftime('open-encoder-observer-%Y%m%d-%H%M%S')
    directory.mkdir(parents=True, exist_ok=False)
    report = {'outcome': 'aborted', 'volts': args.volts, 'encoder_used_for_control': False}
    bench = None
    try:
        bench = Bench('COM4', 1, directory)
        for command in ('CLEARSTOP', 'ALLOWWEAK 1 ON', 'CLEAR 1', 'CONFIG 1 12 11',
                        'LIMIT 1 {} 0.5 0.7'.format(max(1.0, args.volts)),
                        'SENSOR_DT 1 0.005', 'FILTER 1 0.03', 'ZERO 1'):
            bench.command(command)
        offset = bench.begin_capture('open_encoder_observer', moving_ms + 1000)
        command = 'OPEN 1 ' + str(args.volts) + (' ' + str(args.speed) if args.speed is not None else '')
        bench.command(command, expected='OK OPEN 1 STARTED')
        samples = bench.end_capture(offset, 12)
        # Handle completion ordering if the stream and OPEN deadlines coincide.
        if 'EVENT OPEN 1 DONE' not in (directory / 'protocol.txt').read_text():
            bench.wait('EVENT OPEN 1 DONE', 2)
        report['measurement'] = measure_rotation(samples, moving_ms)
        report['outcome'] = 'measured'
    except (Exception, KeyboardInterrupt) as exc:
        report['reason'] = str(exc) or 'interrupted'
    finally:
        if bench:
            bench.close()
        (directory / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
        print('RESULT_DIR:', directory.resolve(), flush=True)
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report['outcome'] == 'measured' else 1


if __name__ == '__main__':
    sys.exit(main())
