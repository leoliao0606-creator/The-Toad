"""15-second manual-disturbance test; HOLD is timed/guarded on the board."""
import json, math, statistics, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import Bench, BenchError, validate_capture

d = Path('logs') / time.strftime('manual-hold-%Y%m%d-%H%M%S')
d.mkdir(parents=True, exist_ok=False)
b = None
report = {'outcome': 'aborted'}
try:
    b = Bench('COM4', 1, d)
    b.command('CLEARSTOP')
    b.command('CLEAR 1')
    b.command('MODE 1 POS')
    b.command('ZERO 1')
    offset = b.begin_capture('hold_first_half', 8000)
    b.command('HOLD 1 15000', expected='OK HOLD 1 STARTED')
    chunks = [b.end_capture(offset, 9)]
    offset = b.begin_capture('hold_second_half', 8000)
    chunks.append(b.end_capture(offset, 9))
    if 'EVENT HOLD 1 DONE' not in (d / 'protocol.txt').read_text():
        b.wait('EVENT HOLD 1 DONE', 2)
    for chunk in chunks:
        validate_capture(chunk, 1)
    samples = [s for chunk in chunks for s in chunk if s['enabled']]
    if len(samples) < 500:
        raise BenchError('Insufficient holding telemetry')
    errors = [s['pos'] - s['target'] for s in samples]
    report.update(outcome='timed_hold_completed', samples=len(samples),
        peak_position_error_deg=math.degrees(max(abs(e) for e in errors)),
        rms_position_error_deg=math.degrees(math.sqrt(statistics.mean(e*e for e in errors))),
        final_200ms_mean_error_deg=math.degrees(statistics.mean(errors[-10:])),
        peak_commanded_q_voltage=max(abs(s['vq']) for s in samples),
        note='No applied torque/force sensor: error metrics include the user disturbance, and force-release time is unknown.')
except (Exception, KeyboardInterrupt) as exc:
    report['reason'] = str(exc) or 'interrupted'
finally:
    if b: b.close()
    (d / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    print('RESULT_DIR:', d.resolve(), flush=True)
    print(json.dumps(report, indent=2), flush=True)
sys.exit(report['outcome'] != 'timed_hold_completed')
