"""Bounded velocity sweep: steady q-voltage vs speed, both directions.
Each REV test spends 35 % of its time at +A then 35 % at -A, so net travel is ~0
and peak excursion is A * 0.35 * duration."""
import json, queue, sys, time
from pathlib import Path
sys.path.insert(0, sys.argv[1])
from usb_control import MotorLink

q = queue.Queue(); log = []
def on_line(l): log.append(l); q.put(l)

def wait_for(prefix, timeout, data=None):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try: line = q.get(timeout=0.05)
        except queue.Empty: continue
        if line.startswith('DATA '):
            if data is not None: data.append(line)
            continue
        if line.startswith(prefix): return line
        if line.startswith(('ERR', 'EVENT FAULT', 'LINK_ERROR')) or 'ABORTED' in line or 'LIMIT kind' in line:
            raise RuntimeError(line)
    raise TimeoutError(prefix)

def cmd(link, line, expect=None):
    link.send(line); return wait_for(expect or 'OK ' + line.split()[0], 3)

def segment(rows, target):
    seg = [r for r in rows if r[4] and abs(r[3] - target) < 1e-4]
    seg = [r for r in seg if r[0] - seg[0][0] >= 200] if seg else []
    if len(seg) < 4: return None
    n = len(seg); t = [r[0] / 1e3 for r in seg]; p = [r[1] for r in seg]
    tm, pm = sum(t) / n, sum(p) / n
    slope = sum((a - tm) * (b - pm) for a, b in zip(t, p)) / sum((a - tm) ** 2 for a in t)
    return dict(speed=slope, uq=sum(r[2] for r in seg) / n, uq_max=max(abs(r[2]) for r in seg), n=n)

results = []
with MotorLink('COM4', on_line=on_line) as link:
    time.sleep(0.4)
    while not q.empty(): q.get_nowait()
    for c in ('CLEARSTOP', 'ALLOWWEAK 1 ON', 'CLEAR 1', 'LIMIT 1 3 30 1', 'GUARD 1 20 40'):
        cmd(link, c)
    for amp, ms in ((2, 2000), (5, 1600), (8, 1400), (12, 1200), (16, 1100), (20, 1000), (25, 1000)):
        data = []
        while not q.empty(): q.get_nowait()
        cmd(link, f'STREAM 1 50 {ms + 600}')
        cmd(link, f'TEST 1 REV {amp} {ms}')
        try:
            wait_for('EVENT TEST 1 DONE', ms / 1000 + 3, data)
            wait_for('EVENT STREAM 1 DONE', 3, data)
        except RuntimeError as exc:
            print('stopped at', amp, exc); break
        rows = [(int(f[3]), float(f[4]), float(f[8]), float(f[7]), int(f[9]))
                for f in (d.split() for d in data)]
        r = dict(target=amp, pos=segment(rows, amp), neg=segment(rows, -amp))
        results.append(r); print(json.dumps(r), flush=True)
        time.sleep(0.6)
    link.send('ESTOP'); time.sleep(0.3)
Path(__file__).with_name('speed_sweep.json').write_text(json.dumps(results, indent=1))
Path(__file__).with_name('speed_sweep.log').write_text('\n'.join(log))
