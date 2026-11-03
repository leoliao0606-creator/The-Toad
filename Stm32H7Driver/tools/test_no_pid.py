"""Record the firmware's bounded, PID-free electrical alignment sweep."""
import json, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import Bench, BenchError, validate_capture

d = Path('logs') / time.strftime('no-pid-%Y%m%d-%H%M%S')
d.mkdir(parents=True, exist_ok=False)
report = {'outcome': 'aborted', 'test': 'open-loop electrical sweep; not continuous rotation'}
b = None
try:
    b = Bench('COM4', 1, d)
    b.command('CLEARSTOP')
    b.command('ALLOWWEAK 1 ON')
    b.command('CLEAR 1')
    status = b.command('STATUS 1', expected='STATUS 1 ')
    if 'configured=1 ' not in status or 'supply=12.000 ' not in status or 'poles=11 ' not in status or 'align=1.000 ' not in status:
        raise BenchError('Expected axis configuration not present')
    b.command('ZERO 1')
    offset = b.begin_capture('calibration_sweep', 5000)
    b.command('CAL 1', expected='OK CAL 1 STARTED')
    b.wait('EVENT CAL 1 DONE', 6)
    samples = b.end_capture(offset, 3)
    validate_capture(samples, 1)
    # Firmware calibration acceptance independently checks forward/return sweep.
    report.update(outcome='sweep_accepted', samples=len(samples),
                  note='Position coordinate may reset at CAL completion; use raw trace with protocol.',
                  direction_verified_by_firmware=True)
except (Exception, KeyboardInterrupt) as exc:
    report['reason'] = str(exc) or 'interrupted'
finally:
    if b:
        b.close()
    (d / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    print('RESULT_DIR:', d.resolve(), flush=True)
    print(json.dumps(report, indent=2), flush=True)
sys.exit(report['outcome'] != 'sweep_accepted')
