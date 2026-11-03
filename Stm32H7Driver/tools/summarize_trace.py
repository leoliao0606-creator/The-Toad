"""Print plateau-tail values without opening hardware."""
import collections
import csv
import json
from pathlib import Path
import statistics
import sys

groups = collections.defaultdict(list)
for row in csv.DictReader(Path(sys.argv[1]).open()):
    if row['enabled'] == '1':
        groups[row['stage']].append(row)
result = {}
for name, rows in groups.items():
    segments = []
    for row in rows:
        if not segments or row['target'] != segments[-1][-1]['target']:
            segments.append([])
        segments[-1].append(row)
    result[name] = [dict(target=float(segment[0]['target']), samples=len(segment),
                         tail_pos=round(statistics.mean(float(r['pos']) for r in segment[-10:]), 5),
                         tail_vel=round(statistics.mean(float(r['vel']) for r in segment[-10:]), 5),
                         tail_vq=round(statistics.mean(float(r['vq']) for r in segment[-10:]), 5))
                    for segment in segments]
print(json.dumps(result, indent=2))
