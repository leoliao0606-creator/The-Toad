"""Axis 3 AS5600 I2C errors while the rig holds at rest, per drive state.
Run with the rig at rest (0, 90, 45). No motion: each enabled axis holds
where it is."""
import json, sys, time
from stm32h7_driver import GimbalDriver

KEYS = ('i2c_errors', 'enc_misses', 'enc_rejects', 'bus_resets')
SECONDS = 5.0

def snap(g):
    s = g.status(3)
    return {k: int(s.get(k, 0)) for k in KEYS}, int(s.get('enc_gap_max_us', 0))

def hold(g, axes):
    pos = g.positions()
    for a in axes:
        g.enable(a)
        g.target(a, pos[a - 1]['position'])

def measure(g, label, enabled):
    before, _ = snap(g)
    t0 = time.monotonic(); peak = 0.0; start = [p['position'] for p in g.positions()]
    while time.monotonic() - t0 < SECONDS:
        time.sleep(0.1)
        now = g.positions()
        peak = max(peak, max(abs(now[i]['position'] - start[i]) for i in range(3)))
    after, gap = snap(g)
    row = dict(case=label, enabled=enabled, **{k: after[k] - before[k] for k in KEYS},
               gap_max_us=gap, drift_deg=round(peak * 57.2958, 2))
    print(row, flush=True)
    return row

rows = []
tag = sys.argv[2] if len(sys.argv) > 2 else 'run'
with GimbalDriver(sys.argv[1] if len(sys.argv) > 1 else 'COM5') as g:
    print('INFO', {k: v for k, v in g.info().items() if k in ('pwm', 'pwm_hz', 'i2c_filter')})
    g.setup_rig()
    for hz in (400000, 100000):
        print(g.command(f'I2CHZ 3 {hz}'))
        rows.append(measure(g, f'all disabled, {hz // 1000} kHz', []))
        hold(g, [3]); rows.append(measure(g, f'axis 3 only, {hz // 1000} kHz', [3]))
        hold(g, [1, 2]); rows.append(measure(g, f'all enabled, {hz // 1000} kHz', [1, 2, 3]))
        for a in (3, 2, 1):
            g.disable(a)
        time.sleep(1.0)
json.dump(rows, open(__file__.replace('i2c_noise.py', f'i2c_noise_{tag}.json'), 'w'), indent=1)
