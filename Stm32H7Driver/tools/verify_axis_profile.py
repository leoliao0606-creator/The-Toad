"""Hardware confirmation of the current axis-1 RAM profile; always exits ESTOP."""
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import Bench, BenchError, watchdog_metrics

directory = Path(sys.argv[1])
directory.mkdir(parents=True, exist_ok=False)
bench = None
report = {'axis': 1, 'outcome': 'incomplete'}
try:
    bench = Bench('COM4', 1, directory)
    bench.command('CLEARSTOP')
    bench.command('ALLOWWEAK 1 ON')
    bench.command('CLEAR 1')
    status = bench.command('STATUS 1', expected='STATUS 1 ')
    for required in ('configured=1 ', 'calibrated=1 ', 'enabled=0 ', 'supply=12.000 ',
                     'poles=11 ', 'velpid=0.800000,0.400000,0.000000,50.000000 ',
                     'pospid=8.000000,0.000000,0.000000,0.000000 '):
        if required not in status:
            raise BenchError('RAM profile differs from tested candidate: ' + required)
    # Range rejection must happen before any motor enable.
    bench.command('TRIAL 1 POS 0.101 5000', expected='ERR TRIAL_RANGE')
    bench.command('TRIAL 1 POS 0.06 5001', expected='ERR TRIAL_RANGE')
    report['range_rejections_passed'] = True
    report['positive_0_1_rad'] = bench.trial('POS', 0.1, 'positive_0.1_rad', 5000)
    if not report['positive_0_1_rad']['usable']:
        raise BenchError('Original positive target did not meet position acceptance')
    report['negative_0_1_rad'] = bench.trial('POS', -0.1, 'negative_0.1_rad', 5000)
    if not report['negative_0_1_rad']['usable']:
        raise BenchError('Original negative target did not meet position acceptance')
    report['hold'] = bench.trial('POS', 0.001, 'near_stationary_hold', 5000)
    if report['hold']['unstable'] or report['hold']['excursion_rad'] > 0.0123:
        raise BenchError('Stationary hold is too noisy/oscillatory')
    offset = bench.begin_capture('heartbeat_timeout', 2300)
    bench.link.heartbeat = False
    bench.command('TRIAL 1 VEL 0.1 5000', expected='OK TRIAL 1 STARTED')
    bench.wait('EVENT FAULT 1 COMMAND_TIMEOUT', 2, allow_faults=True)
    samples = bench.end_capture(offset, 2)
    bench.link.heartbeat = True
    report['heartbeat'] = watchdog_metrics(samples, 1)
    status = bench.command('STATUS 1', expected='STATUS 1 ')
    if 'enabled=0 ' not in status or 'fault=COMMAND_TIMEOUT ' not in status:
        raise BenchError('Timeout did not leave motor disabled with fault')
    bench.command('CLEAR 1')
    bench.command('MODE 1 POS')
    report['outcome'] = 'passed'
except (Exception, KeyboardInterrupt) as exc:
    report['outcome'], report['reason'] = 'aborted', str(exc)
finally:
    if bench is not None:
        bench.close()
    (directory / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2), flush=True)
sys.exit(0 if report['outcome'] == 'passed' else 1)
