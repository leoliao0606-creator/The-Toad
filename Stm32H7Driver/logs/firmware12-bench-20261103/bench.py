"""Bounded axis-1 bench: device-timed TEST profiles with 50 Hz telemetry capture.

bench.py DRIVER_DIR LABEL [--cal] [--setup "CMD;CMD"] [--tests rev,sine,step]
Writes LABEL.json next to this script and prints a summary.
"""
import argparse, json, math, queue, sys, time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument('driver_dir'); ap.add_argument('label')
ap.add_argument('--cal', action='store_true')
ap.add_argument('--cal-repeats', type=int, default=1)
ap.add_argument('--setup', default='')
ap.add_argument('--tests', default='rev,sine,step')
ap.add_argument('--volts', type=float, default=2.0)
args = ap.parse_args()
sys.path.insert(0, args.driver_dir)
from usb_control import MotorLink

q = queue.Queue()
log = []
def on_line(line):
    log.append(line); q.put(line)

def drain():
    while True:
        try: q.get_nowait()
        except queue.Empty: return

def wait_for(link, prefix, timeout=5.0, collect=None):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try: line = q.get(timeout=0.05)
        except queue.Empty: continue
        if line.startswith('DATA '):
            if collect is not None: collect.append(line)
            continue
        if line.startswith(prefix): return line
        if line.startswith(('ERR', 'EVENT FAULT', 'LINK_ERROR')) or 'ABORTED' in line or 'LIMIT kind' in line:
            raise RuntimeError(line)
    raise TimeoutError(prefix)

def cmd(link, line, expect=None, timeout=3.0):
    link.send(line)
    return wait_for(link, expect or ('OK ' + line.split()[0]), timeout)

def run_test(link, spec, duration):
    data = []
    drain()
    cmd(link, f'STREAM 1 50 {duration + 600}')
    cmd(link, f'TEST 1 {spec}')
    wait_for(link, 'EVENT TEST 1 DONE', duration / 1000 + 3, collect=data)
    wait_for(link, 'EVENT STREAM 1 DONE', 3, collect=data)
    rows = []
    for d in data:
        f = d.split()
        rows.append(dict(ms=int(f[3]), pos=float(f[4]), vraw=float(f[5]), vel=float(f[6]),
                         target=float(f[7]), uq=float(f[8]), en=int(f[9]), errs=int(f[11]),
                         loop=int(f[12])))
    time.sleep(0.4)
    return rows

def seg_speed(rows, value):
    """Mean speed from position slope over the steady part of a constant-target segment."""
    seg = [r for r in rows if r['en'] and abs(r['target'] - value) < 1e-6]
    seg = [r for r in seg if r['ms'] - seg[0]['ms'] >= 400] if seg else []
    if len(seg) < 5: return None
    n = len(seg); t = [r['ms'] / 1000 for r in seg]; p = [r['pos'] for r in seg]
    tm, pm = sum(t) / n, sum(p) / n
    slope = sum((a - tm) * (b - pm) for a, b in zip(t, p)) / sum((a - tm) ** 2 for a in t)
    ripple = max(r['vel'] for r in seg) - min(r['vel'] for r in seg)
    uq = sum(r['uq'] for r in seg) / n
    return dict(slope=slope, ripple=ripple, mean_uq=uq)

def sine_metrics(rows, amp, hz):
    en = [r for r in rows if r['en']]
    t0 = en[0]['ms']
    # Fit only the full-envelope middle 80 %
    dur = en[-1]['ms'] - t0
    mid = [r for r in en if 0.12 * dur <= r['ms'] - t0 <= 0.88 * dur]
    start = mid[0]['target'] - 0  # target includes start offset; remove it using mean of target
    tmean = sum(r['target'] for r in mid) / len(mid); pmean = sum(r['pos'] for r in mid) / len(mid)
    err = [(r['target'] - r['pos']) for r in mid]
    rms = math.sqrt(sum(e * e for e in err) / len(err))
    w = 2 * math.pi * hz
    def fit(key, mean):
        s = sum((r[key] - mean) * math.sin(w * (r['ms'] - t0) / 1000) for r in mid)
        c = sum((r[key] - mean) * math.cos(w * (r['ms'] - t0) / 1000) for r in mid)
        return complex(s, c)
    ft, fp = fit('target', tmean), fit('pos', pmean)
    ratio = abs(fp) / abs(ft)
    lag_ms = -math.degrees(math.atan2(fp.imag, fp.real) - math.atan2(ft.imag, ft.real)) / 360 / hz * 1000
    return dict(rms_deg=math.degrees(rms), peak_deg=math.degrees(max(map(abs, err))),
                amp_ratio=ratio, lag_ms=lag_ms, peak_uq=max(abs(r['uq']) for r in mid))

def step_metrics(rows, amp):
    en = [r for r in rows if r['en']]
    start = en[0]['target']; goal = start + amp
    seg = [r for r in en if abs(r['target'] - goal) < 1e-4]
    t0 = seg[0]['ms']
    over = max((r['pos'] - goal) * math.copysign(1, amp) for r in seg)
    settle = None
    for k, r in enumerate(seg):
        if all(abs(x['pos'] - goal) < math.radians(0.5) for x in seg[k:]):
            settle = r['ms'] - t0; break
    rise = next((r['ms'] - t0 for r in seg if (r['pos'] - start) / amp >= 0.9), None)
    final = sum(r['pos'] for r in seg[-10:]) / 10 - goal
    return dict(rise90_ms=rise, overshoot_deg=math.degrees(max(0, over)), settle_ms=settle,
                final_err_deg=math.degrees(final))

out = dict(label=args.label, results={}, cal=[])
with MotorLink('COM4', on_line=on_line) as link:
    time.sleep(0.4); drain()
    info = cmd(link, 'INFO', 'INFO'); out['info'] = info
    cmd(link, 'CLEARSTOP'); cmd(link, 'ALLOWWEAK 1 ON'); cmd(link, 'CLEAR 1')
    for c in [s.strip() for s in args.setup.split(';') if s.strip()]:
        cmd(link, c)
    if args.cal:
        for _ in range(args.cal_repeats):
            cmd(link, 'CAL 1')
            done = wait_for(link, 'EVENT CAL 1 DONE', 8)
            print(done); out['cal'].append(done)
            time.sleep(0.3)
    v = args.volts
    cmd(link, f'LIMIT 1 {v} 6 1'); cmd(link, 'GUARD 1 8 15')
    out['status_before'] = cmd(link, 'STATUS 1', 'STATUS 1')
    tests = args.tests.split(',')
    if 'rev' in tests:
        for a in (1.0, 3.0):
            rows = run_test(link, f'REV {a} 4000', 4000)
            out['results'][f'rev_{a}'] = dict(pos=seg_speed(rows, a), neg=seg_speed(rows, -a),
                                              max_loop=max(r['loop'] for r in rows), errs=rows[-1]['errs'])
    if 'sine' in tests:
        for hz in (1.0, 2.0, 3.0):
            amp = math.radians(10)
            rows = run_test(link, f'SINE {amp:.5f} 6000 {hz}', 6000)
            out['results'][f'sine_{hz}'] = sine_metrics(rows, amp, hz)
    if 'step' in tests:
        for amp in (math.radians(15), math.radians(-15)):
            rows = run_test(link, f'STEP {amp:.5f} 3000', 3000)
            out['results'][f'step_{math.degrees(amp):.0f}'] = step_metrics(rows, amp)
    out['status_after'] = cmd(link, 'STATUS 1', 'STATUS 1')
    link.send('ESTOP'); time.sleep(0.3)

Path(__file__).with_name(args.label + '.json').write_text(json.dumps(out, indent=1))
Path(__file__).with_name(args.label + '.log').write_text('\n'.join(log))
for k, v in out['results'].items():
    print(k, json.dumps(v))
