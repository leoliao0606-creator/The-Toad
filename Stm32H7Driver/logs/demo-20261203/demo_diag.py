"""Run demo acts T0..T1 (show seconds) at --slow, streaming axis 1 Uq; print error/Uq profile."""
import sys, math, time
sys.path.insert(0, sys.argv[1])
import demo_two_axis as d
from stm32h7_driver import GimbalDriver
from motor_profiles import AXIS_PROFILES
T0, T1, slow = float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
extra = sys.argv[6:]  # optional raw commands applied after setup, e.g. "PID 1 VEL 4 10 0 1000"
uq = [0.0]; rows = []
with GimbalDriver(sys.argv[2]) as g:
    for ax in (1, 2): g.setup_motor(ax, AXIS_PROFILES[ax])
    for c in extra: g.command(c)
    orig = g._receive
    g._link.on_line = lambda l: uq.__setitem__(0, float(l.split()[8])) if l.startswith('DATA 1 ') else orig(l)
    g.command('STREAM 1 50 35000', expected='OK STREAM 1')
    g.enable(1); g.enable(2)
    home = [f['position'] for f in g.positions()[:2]]
    # glide to the act's start pose
    p0 = d.show(T0)
    for k in range(1, 101):
        s = d.ease(k / 100); g.targets(home[0] + p0[0] * s, home[1] + p0[1] * s, None); time.sleep(0.02)
    st = time.perf_counter()
    while (t := T0 + (time.perf_counter() - st) / slow) < T1:
        p = d.show(t); q = d.show(t + 0.004)
        r = [(q[i] - p[i]) / 0.004 / slow for i in (0, 1)]
        g.targets(home[0] + p[0], home[1] + p[1], None, rates=[r[0], r[1], None])
        fb = g.positions()
        e = [math.degrees(fb[i]['position'] - home[i] - p[i]) for i in (0, 1)]
        rows.append((t, math.degrees(p[0]), math.degrees(p[1]), e[0], e[1], uq[0], r[0]))
        if abs(e[0]) > 30 or abs(e[1]) > 30: print('abort', e); break
        time.sleep(0.01)
    pe = d.show(T1)
    for k in range(1, 101):
        s = d.ease(k / 100); g.targets(home[0] + pe[0] * (1 - s), home[1] + pe[1] * (1 - s), None); time.sleep(0.02)
    g.disable(2); g.disable(1)
import statistics
gaps = [b[0] - a[0] for a, b in zip(rows, rows[1:])]
print(f'samples {len(rows)}, loop dt median {statistics.median(gaps)*slow*1000:.1f} ms, max {max(gaps)*slow*1000:.0f} ms')
for k in sorted(range(len(rows)), key=lambda k: -abs(rows[k][3]))[:5]:
    x = rows[k]; print(f'worst err1 {x[3]:+.1f} at t {x[0]:.2f} (gap before {gaps[k-1]*slow*1000:.0f} ms) Uq1 {x[5]:+.1f}')
print('err1 > 3 deg in', sum(abs(x[3]) > 3 for x in rows), 'samples')
for x in rows[:0]:
    print(f't {x[0]:5.1f} a1 {x[1]:+7.1f} a2 {x[2]:+5.1f}  err1 {x[3]:+6.1f} err2 {x[4]:+5.1f}  Uq1 {x[5]:+5.1f}  rate1 {x[6]:+5.2f}')
