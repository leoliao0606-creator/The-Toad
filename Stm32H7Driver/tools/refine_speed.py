"""Compare bounded velocity profiles; stop on any fault/oscillation."""
import json, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import Bench, BenchError

d = Path('logs') / time.strftime('speed-refine-%Y%m%d-%H%M%S')
d.mkdir(parents=True, exist_ok=False)
report = {'outcome': 'aborted', 'candidates': []}
b = None
try:
    b = Bench('COM4', 1, d)
    b.command('CLEARSTOP')
    b.command('ALLOWWEAK 1 ON')
    b.command('CLEAR 1')
    status = b.command('STATUS 1', expected='STATUS 1 ')
    if 'configured=1 ' not in status or 'calibrated=1 ' not in status:
        raise BenchError('Axis requires configuration and calibration')
    b.command('SENSOR_DT 1 0.005')
    b.command('FILTER 1 0.03')
    best = None
    for p, integral in ((0.6, 4.0), (0.6, 6.0), (0.6, 8.0)):
        b.command('PID 1 VEL {} {} 0 50'.format(p, integral))
        candidate = {'p': p, 'i': integral, 'tests': []}
        report['candidates'].append(candidate)
        for speed in (0.2, 0.3, 0.4):
            b.command('ZERO 1')
            metric = b.trial('VEL', speed, 'p{}_i{}_speed{}'.format(p, integral, speed), 1200)
            candidate['tests'].append(dict(speed=speed, **metric))
            if metric['unstable']:
                raise BenchError('Oscillation detected; search stopped')
        candidate['score'] = sum(x['score'] for x in candidate['tests']) / len(candidate['tests'])
        if all(x['usable'] for x in candidate['tests']) and (best is None or candidate['score'] < best['score']):
            best = candidate
    if best is None:
        raise BenchError('No candidate met velocity acceptance gates')
    b.command('PID 1 VEL {} {} 0 50'.format(best['p'], best['i']))
    for angle in (0.1, -0.1):
        b.command('ZERO 1')
        result = b.trial('POS', angle, 'position_{}'.format(angle), 5000)
        report.setdefault('position', []).append(dict(step=angle, **result))
        if result['unstable'] or not result['usable']:
            raise BenchError('Selected profile failed position validation')
    b.command('MODE 1 POS')
    report['selected'] = {'p': best['p'], 'i': best['i']}
    report['outcome'] = 'passed_bounded_tests'
except (Exception, KeyboardInterrupt) as exc:
    report['reason'] = str(exc) or 'interrupted'
finally:
    if b:
        if report['outcome'] != 'passed_bounded_tests':
            try:
                b.command('ESTOP')
                b.command('PID 1 VEL 0.6 4.0 0 50')
                b.command('SENSOR_DT 1 0.005')
                b.command('FILTER 1 0.03')
                b.command('MODE 1 POS')
            except Exception as exc:
                report['restore_error'] = str(exc)
        b.close()
    (d / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    print('RESULT_DIR:', d.resolve(), flush=True)
    print(json.dumps(report, indent=2), flush=True)
sys.exit(report['outcome'] != 'passed_bounded_tests')
