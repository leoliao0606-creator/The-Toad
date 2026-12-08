"""Characterize axis 2 while axis 1 holds the center of its range.

char2.py DRIVER_DIR PORT OUT_JSON PHASE [options]
  PHASE hold                      hold axis 2 where it is for --secs
  PHASE gravity                   creep axis 2 out to +/- --max deg at --speed, logging Uq
  PHASE steps                     +/- --step deg steps around --at deg
Options: --setup (LOAD_CAL axis 2 here, origin = where it hangs now),
  --vp --vi --pp --brake --volts (axis 2 gains / cap), --center (axis 1, deg).

Axis 1 is never re-loaded, so its origin from limits1.py stands. Host guards
ESTOP on: axis 2 error > --err deg, |vel2| > 6 rad/s, axis 1 more than 8 deg
off center, any fault. Axis 1 holds at its 10 V cap.
"""
import argparse, json, math, sys, time
sys.path.insert(0, sys.argv[1])
from stm32h7_driver import GimbalDriver, DriverError

ap = argparse.ArgumentParser()
ap.add_argument('driver'); ap.add_argument('port'); ap.add_argument('out'); ap.add_argument('phase')
ap.add_argument('--setup', action='store_true')
ap.add_argument('--vp', type=float, default=1.0); ap.add_argument('--vi', type=float, default=3.0)
ap.add_argument('--pp', type=float, default=15.0); ap.add_argument('--brake', type=float, default=20)
ap.add_argument('--volts', type=float, default=10.0); ap.add_argument('--center', type=float, default=11.8)
ap.add_argument('--secs', type=float, default=4.0); ap.add_argument('--max', type=float, default=90.0)
ap.add_argument('--speed', type=float, default=0.2); ap.add_argument('--step', type=float, default=10.0)
ap.add_argument('--at', type=float, default=0.0); ap.add_argument('--err', type=float, default=20.0)
ap.add_argument('--uqstop', type=float, default=0.9); ap.add_argument('--filter', type=float, default=0.02)
a = ap.parse_args()
C1 = math.radians(a.center)
uq = [0.0]; rows = []; result = {'args': vars(a)}

class Abort(Exception): pass

with GimbalDriver(a.port) as g:
    for c in ('CLEARSTOP', 'CLEAR 1', 'CLEAR 2'): g.command(c)
    if a.setup:
        g.setup_motor(2, 'gm5208', alignment=6, volts=a.volts, velocity_pi=(a.vp, a.vi),
                      position_p=a.pp, brake=a.brake)
    else:
        for c in (f'LIMIT 2 {a.volts} 6 6', f'PID 2 VEL {a.vp} {a.vi} 0 1000',
                  f'PID 2 POS {a.pp} 0 0 0', f'BRAKE 2 {a.brake}', f'FILTER 2 {a.filter}'):
            g.command(c)
    g.command('LIMIT 1 10 6 2')
    original = g._receive
    def rx(l):
        if l.startswith('DATA 2 '):
            uq[0] = float(l.split()[8]); return
        original(l)
    g._link.on_line = rx
    t0 = time.perf_counter(); last_stream = [-99.0]; centered = [False]

    def tick(t1, t2, r2=None):
        """Send both targets, read feedback, apply guards, log. Returns axis 2 fb."""
        t = time.perf_counter() - t0
        if t - last_stream[0] > 30:
            g.command('STREAM 2 50 35000', expected='OK STREAM 2'); last_stream[0] = t
        g.targets(t1, t2, None, rates=[0, r2, None] if r2 is not None else None)
        f1, f2, _ = g.positions()
        rows.append((round(t, 3), round(math.degrees(f1['position']), 2), round(math.degrees(t2), 2) if t2 is not None else None,
                     round(math.degrees(f2['position']), 2), round(f2['velocity'], 3), uq[0]))
        for n, f in ((1, f1), (2, f2)):
            if f['fault'] != 'NONE': raise Abort(f'axis {n} fault {f["fault"]}')
        if centered[0] and f1['enabled'] and abs(f1['position'] - C1) > math.radians(8):
            raise Abort(f'axis 1 pushed {math.degrees(f1["position"] - C1):+.1f} deg off center')
        if f2['enabled'] and t2 is not None and abs(f2['position'] - t2) > math.radians(a.err):
            raise Abort(f'axis 2 error {math.degrees(f2["position"] - t2):+.1f} deg')
        if abs(f2['velocity']) > 9: raise Abort(f'axis 2 speed {f2["velocity"]:.1f} rad/s')
        time.sleep(0.02)
        return f2

    try:
        g.enable(1)
        p1 = g.positions()[0]['position']
        while abs(p1 - C1) > 0.005:                      # creep axis 1 to center
            p1 += math.copysign(min(0.006, abs(C1 - p1)), C1 - p1)
            tick(p1, None)
        for _ in range(25): tick(C1, None)
        centered[0] = True   # cables pull it ~11 deg off when unpowered
        g.enable(2)
        p2 = g.positions()[1]['position']; result['start2_deg'] = math.degrees(p2)
        if a.phase == 'hold':
            for _ in range(int(a.secs / 0.02)): tick(C1, p2)
        elif a.phase == 'gravity':
            result['sweeps'] = {}
            for d in (1, -1):
                tgt, high = p2, None
                for _ in range(25): tick(C1, tgt)
                while abs(math.degrees(tgt - p2)) < a.max:
                    tgt += d * a.speed * 0.02
                    f2 = tick(C1, tgt, d * a.speed)
                    if abs(uq[0]) >= a.uqstop * a.volts:
                        high = high or time.perf_counter()
                        if time.perf_counter() - high > 0.3:
                            result['sweeps'][d] = f'Uq at {a.uqstop:.0%} of cap at {math.degrees(f2["position"]):+.1f} deg'; break
                    else: high = None
                else:
                    result['sweeps'][d] = f'reached {math.degrees(tgt):+.1f} deg'
                print('sweep', d, result['sweeps'][d], flush=True)
                tgt = g.positions()[1]['position']
                while abs(tgt - p2) > 0.005:              # return at the same speed
                    tgt += math.copysign(min(a.speed * 0.02, abs(p2 - tgt)), p2 - tgt)
                    tick(C1, tgt, -d * a.speed if abs(tgt - p2) > 0.005 else 0)
        elif a.phase == 'steps':
            base = math.radians(a.at); tgt = p2
            while abs(tgt - base) > 0.005:
                tgt += math.copysign(min(a.speed * 0.02, abs(base - tgt)), base - tgt); tick(C1, tgt)
            for _ in range(50): tick(C1, base)
            result['step_marks'] = []
            for s in (a.step, -a.step, 0):
                result['step_marks'].append((time.perf_counter() - t0, math.degrees(base) + s))
                for _ in range(75): tick(C1, base + math.radians(s))
        result['abort'] = None
        # lower axis 2 back to where it hung before letting go, so it doesn't
        # drop and spin the base
        tgt = g.positions()[1]['position']
        while abs(tgt - p2) > 0.005:
            tgt += math.copysign(min(a.speed * 0.02, abs(p2 - tgt)), p2 - tgt); tick(C1, tgt)
        for _ in range(25): tick(C1, p2)
    except (Abort, DriverError) as e:
        g.estop(); result['abort'] = str(e); print('ABORT:', e, flush=True)
    finally:
        try:
            st = g.status(2); result['status2'] = {k: st.get(k) for k in ('fault', 'velpid', 'pospid', 'vlim')}
        except Exception: pass
        g._link.send('ESTOP'); time.sleep(0.2)
result['rows'] = rows
json.dump(result, open(a.out, 'w'))

# summary
r = [x for x in rows if x[2] is not None]
if r:
    e = [x[3] - x[2] for x in r]; u = [x[5] for x in r]
    print(f'axis 2: {len(r)} samples, error rms {math.sqrt(sum(v*v for v in e)/len(e)):.2f} deg, max {max(map(abs, e)):.1f} deg, '
          f'|Uq| max {max(map(abs, u)):.2f} V; axis 1 drift max {max(abs(x[1] - a.center) for x in rows):.2f} deg')
