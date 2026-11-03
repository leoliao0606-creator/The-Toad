import json, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import Bench, BenchError

d = Path('logs') / time.strftime('velocity-fix-%Y%m%d-%H%M%S')
d.mkdir(parents=True, exist_ok=False)
report = {'outcome': 'aborted'}
b = None
try:
    b = Bench('COM4', 1, d)
    b.command('CLEARSTOP')
    b.command('ALLOWWEAK 1 ON')
    b.command('CLEAR 1')
    status = b.command('STATUS 1', expected='STATUS 1 ')
    if 'calibrated=1 ' not in status or 'configured=1 ' not in status:
        raise BenchError('Axis requires calibration/configuration')
    b.command('ZERO 1')
    b.command('SENSOR_DT 1 0.005')
    b.command('FILTER 1 0.03')
    b.command('PID 1 VEL 0.6 2.0 0 50')
    report['velocity'] = b.trial('VEL', 0.1, 'velocity_0.1', 4000)
    if report['velocity']['unstable'] or not report['velocity']['usable']:
        raise BenchError('Candidate did not pass velocity tracking/stability')
    report['position'] = b.trial('POS', 0.1, 'position_0.1', 5000)
    if not report['position']['usable'] or report['position']['unstable']:
        raise BenchError('Candidate did not pass position test')
    b.command('MODE 1 POS')
    report['outcome'] = 'candidate_passed'
except (Exception, KeyboardInterrupt) as exc:
    report['reason'] = str(exc)
finally:
    if b:
        if report['outcome'] != 'candidate_passed':
            try:
                b.command('ESTOP')
                b.command('PID 1 VEL 0.8 0.4 0 50')
                b.command('SENSOR_DT 1 0.002')
                b.command('FILTER 1 0.02')
                b.command('MODE 1 POS')
            except Exception as exc:
                report['restore_error'] = str(exc)
        b.close()
    (d / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    print('RESULT_DIR:', d.resolve(), flush=True)
    print(json.dumps(report, indent=2), flush=True)
sys.exit(report['outcome'] != 'candidate_passed')
