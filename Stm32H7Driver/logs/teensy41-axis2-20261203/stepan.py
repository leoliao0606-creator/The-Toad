"""stepan.py JSON: per step overshoot, settle (within 1 deg) and peak Uq."""
import json, sys
d = json.load(open(sys.argv[1])); rows = d['rows']; marks = d.get('step_marks', [])
if d.get('abort'): print('ABORT', d['abort'])
t0 = None
for k, (tm, goal) in enumerate(marks):
    end = marks[k + 1][0] if k + 1 < len(marks) else tm + (marks[1][0] - marks[0][0])
    r = [x for x in rows if x[2] is not None and tm <= x[0] < end]
    if not r: continue
    start = r[0][2] if False else [x for x in rows if x[0] < tm][-1][3]; d_ = goal - start
    if abs(d_) < 1: continue
    over = max((x[3] - goal) * (1 if d_ > 0 else -1) for x in r)
    settle = next((x[0] - r[0][0] for i, x in enumerate(r) if all(abs(y[3] - goal) < 1 for y in r[i:])), None)
    rise = next((x[0] - r[0][0] for x in r if (x[3] - start) / d_ >= 0.9), None)
    tail = [x[3] - goal for x in r if x[0] > r[-1][0] - 0.6]
    chat = (sum(v * v for v in tail) / len(tail)) ** .5 if tail else float('nan')
    print(f'  step to {goal:+6.1f} deg ({d_:+.1f}): rise90 {rise if rise is None else round(rise,2)} s, overshoot {over:+.1f} deg, '
          f'settle {settle if settle is None else round(settle,2)} s, |Uq| max {max(abs(x[5]) for x in r):.1f} V, last 0.6 s rms {chat:.2f} deg')
