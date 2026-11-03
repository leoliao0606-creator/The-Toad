"""Review the already-recorded confirmation; no device access or motor motion."""
import csv
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autotune import FIELDS, parse_sample, watchdog_metrics

directory = Path(sys.argv[1])
report = json.loads((directory / 'result.json').read_text())
rows = list(csv.DictReader((directory / 'telemetry.csv').open()))
samples = [parse_sample('DATA ' + ' '.join(row[key] for key in FIELDS))
           for row in rows if row['stage'] == 'heartbeat_timeout']
if 'EVENT FAULT 1 COMMAND_TIMEOUT' not in (directory / 'protocol.txt').read_text():
    raise RuntimeError('Missing firmware command-timeout event')
for key in ('positive_0_1_rad', 'negative_0_1_rad', 'hold'):
    if not report[key]['usable'] or report[key]['unstable']:
        raise RuntimeError('Position/hold verification did not pass: ' + key)
review = {'outcome': 'passed_after_offline_protocol_label_correction',
          'note': 'Original harness expected TIMEOUT; actual documented firmware label is COMMAND_TIMEOUT. Original files retained.',
          'heartbeat': watchdog_metrics(samples, 1),
          'positive_0_1_rad': report['positive_0_1_rad'],
          'negative_0_1_rad': report['negative_0_1_rad'], 'hold': report['hold']}
(directory / 'verification-review.json').write_text(json.dumps(review, indent=2) + '\n')
print(json.dumps(review, indent=2))
