"""Align and verify reference-style PID control before manual holding tests."""
import json, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import Bench, BenchError

d = Path('logs') / time.strftime('hold-preflight-%Y%m%d-%H%M%S')
d.mkdir(parents=True, exist_ok=False)
b = None
report = {'outcome': 'aborted', 'tests': []}
try:
    b = Bench('COM4', 1, d)
    for command in ('CLEARSTOP', 'ALLOWWEAK 1 ON', 'CLEAR 1', 'CONFIG 1 12 11',
                    'LIMIT 1 1.0 0.5 1.0', 'MODE 1 POS', 'SENSOR_DT 1 0.005',
                    'FILTER 1 0.01', 'PID 1 VEL 0.2 0.5 0 1000', 'PID 1 POS 20 0 0 0'):
        b.command(command)
    b.command('CAL 1', expected='OK CAL 1 STARTED')
    b.wait('EVENT CAL 1 DONE', 6)
    b.command('ZERO 1')
    for target in (0.06, -0.06):
        result = b.trial('POS', target, 'position_' + str(target), 5000)
        report['tests'].append(dict(step_rad=target, **result))
        if not result['usable'] or result['unstable']:
            raise BenchError('PID preflight did not pass; no manual hold started')
    report['outcome'] = 'ready_for_manual_hold'
except (Exception, KeyboardInterrupt) as exc:
    report['reason'] = str(exc) or 'interrupted'
finally:
    if b: b.close()
    (d / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    print('RESULT_DIR:', d.resolve(), flush=True)
    print(json.dumps(report, indent=2), flush=True)
sys.exit(report['outcome'] != 'ready_for_manual_hold')
