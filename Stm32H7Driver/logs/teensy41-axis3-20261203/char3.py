"""Characterize axis 3 while axis 1 holds home and axis 2 holds a lift angle.

char3.py DRIVER_DIR PORT OUT_JSON --lifts 0,35,60 [--max 90] [--speed 0.3] [--vp --vi --pp]
For each axis 2 lift: axis 3 gravity sweep 0 -> +max -> 0 -> -max -> 0 (Uq3
logged), then +/-10 deg steps at 0. Guards (ESTOP): any fault, axis 1 more than
8 deg off home, axis 2 error > 15 deg, axis 3 error > 20 deg, |Uq3| >= 90% of
cap for 0.3 s ends that sweep direction. Axis 2 is lowered before release.
"""
import argparse, json, math, sys, time
sys.path.insert(0, sys.argv[1])
from stm32h7_driver import GimbalDriver, DriverError
from motor_profiles import AXIS_PROFILES

ap = argparse.ArgumentParser()
ap.add_argument('driver'); ap.add_argument('port'); ap.add_argument('out')
ap.add_argument('--lifts', default='0,35,60'); ap.add_argument('--max', type=float, default=90)
ap.add_argument('--speed', type=float, default=0.3); ap.add_argument('--volts', type=float, default=6)
ap.add_argument('--vp', type=float); ap.add_argument('--vi', type=float); ap.add_argument('--pp', type=float)
a = ap.parse_args()
D = math.radians
uq = [0.0, 0.0, 0.0]; rows = []; result = {'args': vars(a), 'poses': {}}
class Abort(Exception): pass

with GimbalDriver(a.port) as g:
    for axis in (1, 2, 3):
        g.setup_motor(axis, AXIS_PROFILES[axis])
    if a.vp is not None:
        g.command(f'PID 3 VEL {a.vp} {a.vi} 0 1000'); g.command(f'PID 3 POS {a.pp} 0 0 0')
    g.command(f'LIMIT 3 {a.volts} 8 1')
    original = g._receive
    def rx(l):
        if l.startswith('DATA 3 '): uq[2] = float(l.split()[8]); return
        original(l)
    g._link.on_line = rx
    t0 = time.perf_counter(); last_stream = [-99.0]
    tgt = [0.0, 0.0, 0.0]

    def tick(r3=0.0, r2=0.0):
        t = time.perf_counter() - t0
        if t - last_stream[0] > 30:
            g.command('STREAM 3 50 35000', expected='OK STREAM 3'); last_stream[0] = t
        g.targets(tgt[0], tgt[1], tgt[2], rates=[0, r2, r3])
        f = g.positions()
        rows.append((round(t, 3), *(round(math.degrees(x['position']), 2) for x in f),
                     round(math.degrees(tgt[1]), 2), round(math.degrees(tgt[2]), 2), uq[2]))
        for n, x in enumerate(f, 1):
            if x['fault'] != 'NONE': raise Abort(f'axis {n} fault {x["fault"]}')
        if abs(f[0]['position']) > D(8): raise Abort(f'axis 1 pushed {math.degrees(f[0]["position"]):+.1f} deg')
        if abs(f[1]['position'] - tgt[1]) > D(15): raise Abort(f'axis 2 error {math.degrees(f[1]["position"] - tgt[1]):+.1f} deg')
        if abs(f[2]['position'] - tgt[2]) > D(20): raise Abort(f'axis 3 error {math.degrees(f[2]["position"] - tgt[2]):+.1f} deg')
        time.sleep(0.02)
        return f

    def glide(axis, goal, speed):
        i = axis - 1
        while abs(tgt[i] - goal) > 1e-4:
            step = math.copysign(min(speed * 0.02, abs(goal - tgt[i])), goal - tgt[i])
            tgt[i] += step
            tick(**({'r3': step / 0.02} if axis == 3 else {'r2': step / 0.02}))
        for _ in range(15): tick()

    def sweep(d):
        high = None; peak = 0.0
        while abs(tgt[2]) < D(a.max):
            tgt[2] += d * a.speed * 0.02
            f = tick(r3=d * a.speed)
            peak = max(peak, abs(uq[2]))
            if abs(uq[2]) >= 0.9 * a.volts:
                high = high or time.perf_counter()
                if time.perf_counter() - high > 0.3:
                    return f'Uq at 90% of cap at {math.degrees(f[2]["position"]):+.1f} deg', peak
            else: high = None
        return f'reached {math.degrees(tgt[2]):+.1f} deg', peak

    try:
        g.enable(1); g.enable(2); g.enable(3)
        for _ in range(25): tick()
        for lift in (float(x) for x in a.lifts.split(',')):
            print(f'-- axis 2 at {lift:.0f} deg', flush=True)
            glide(2, D(lift), 0.3)
            pose = {}
            for d in (1, -1):
                pose[f'sweep{d:+d}'], pose[f'peak_uq{d:+d}'] = sweep(d)
                print(f'  sweep {d:+d}: {pose[f"sweep{d:+d}"]}, peak |Uq3| {pose[f"peak_uq{d:+d}"]:.2f} V', flush=True)
                glide(3, 0.0, a.speed)
            marks = []
            for s in (10, -10, 0):
                marks.append((time.perf_counter() - t0, s)); tgt[2] = D(s)
                for _ in range(50): tick()
            pose['step_marks'] = marks
            result['poses'][lift] = pose
        result['abort'] = None
        glide(3, 0.0, a.speed); glide(2, 0.0, 0.3)
        for _ in range(25): tick()
        g.disable(3); g.disable(2); g.disable(1)
    except (Abort, DriverError) as e:
        result['abort'] = str(e); print('ABORT:', e, flush=True)
        try:   # lower axis 2 if we still can, then stop
            tgt[2] = g.positions()[2]['position']
            glide(2, 0.0, 0.3)
        except Exception: pass
        g._link.send('ESTOP'); time.sleep(0.2)
    finally:
        try:
            st = g.status(3); result['status3'] = {k: st.get(k) for k in ('i2c_errors', 'enc_misses', 'enc_rejects', 'enc_gap_max_us', 'bus_resets', 'worst_us', 'loop_us')}
            print('axis 3 encoder:', result['status3'])
        except Exception: pass
        g._link.send('ESTOP'); time.sleep(0.2)
result['rows'] = rows
json.dump(result, open(a.out, 'w'))
# step analysis per pose
for lift, pose in result['poses'].items():
    for k, (tm, s) in enumerate(pose['step_marks']):
        end = pose['step_marks'][k + 1][0] if k + 1 < len(pose['step_marks']) else tm + 1.0
        seg = [r for r in rows if tm <= r[0] < end]
        if not seg: continue
        prev = 0 if k == 0 else pose['step_marks'][k - 1][1]; d = 1 if s > prev else -1
        over = max(0.0, max(d * (r[3] - s) for r in seg))
        out = [r[0] for r in seg if abs(r[3] - s) > 0.5]
        settle = (out[-1] - tm + 0.02) if out else 0.0
        print(f'lift {lift:.0f}: step {prev:+d}->{s:+d}: overshoot {over:.1f} deg, settle {settle:.2f} s')
err3 = [r[3] - r[5] for r in rows]
print(f'axis 3 tracking over the run: rms {math.sqrt(sum(e*e for e in err3)/len(err3)):.2f} deg, max {max(map(abs, err3)):.1f} deg; '
      f'axis 1 drift max {max(abs(r[1]) for r in rows):.2f} deg; axis 2 err max {max(abs(r[2]-r[4]) for r in rows):.1f} deg')
