"""Retune with the camera weight on (2026-12-04): load map and gain sweeps.

retune.py DRIVER_DIR PORT OUT_JSON PHASE [options]
  PHASE load    M3 to 45, then sweep M2 slowly through --m2-sweep (deg) logging
                Uq2, back to --top and hold --hold s; if it got there, sweep M3
                through --m3-sweep logging Uq3; then back to the start pose.
  --start a,b,c  what the axes read at connect (default 0,90,45: M2 rests on
                 its counterweight at 90, M3 at 45, since 2026-12-04).
  PHASE steps   go to the working pose (0, --top, 45), then for each gain set
                in --gains "vp,vi,pp[,brake[,filter]];..." on --axis: steps of --steps
                deg around the pose, logging that axis's telemetry.

Guards (lower M2 gently, then ESTOP): any fault, base off target > 10 deg,
M2 error > 12 deg, M3 error > 15 deg, |Uq| >= 92% of the cap for 0.4 s while
lifting/sweeping ends that move. Axes glide back to the start pose before release.
"""
import argparse, json, math, sys, time
sys.path.insert(0, sys.argv[1])
from stm32h7_driver import GimbalDriver, DriverError
from motor_profiles import AXIS_HOME_DEG, AXIS_PROFILES, PROFILES

ap = argparse.ArgumentParser()
ap.add_argument('driver'); ap.add_argument('port'); ap.add_argument('out'); ap.add_argument('phase')
ap.add_argument('--top', type=float, default=90); ap.add_argument('--hold', type=float, default=4)
ap.add_argument('--lift', type=float, default=0.25, help='M2 lift speed rad/s')
ap.add_argument('--axis', type=int, default=2); ap.add_argument('--gains', default='')
ap.add_argument('--start', default=','.join(str(AXIS_HOME_DEG[x]) for x in (1, 2, 3))); ap.add_argument('--m3-sweep', default='75,15,45'); ap.add_argument('--m2-sweep', default='60,120,90')
ap.add_argument('--steps', default='10,-10,0'); ap.add_argument('--dwell', type=float, default=1.5)
a = ap.parse_args()
D, G = math.radians, math.degrees
START = [D(float(x)) for x in a.start.split(',')]
LIM = {1: 10, 2: 12, 3: 15}   # tracking-error guard, deg
if a.phase == 'steps':        # a step starts with its own size as error
    s_ = [0.0] + [float(x) for x in a.steps.split(',')]
    LIM[a.axis] += max(abs(p - q) for p, q in zip(s_, s_[1:]))
CAP = {i: PROFILES[AXIS_PROFILES[i]]['volts'] for i in (1, 2, 3)}
uq = {1: 0.0, 2: 0.0, 3: 0.0}; tele = []; rows = []; result = {'args': vars(a)}
class Abort(Exception): pass

with GimbalDriver(a.port) as g:
    for axis in (1, 2, 3):
        g.setup_motor(axis, AXIS_PROFILES[axis], home=START[axis - 1])
    original = g._receive
    def rx(line):
        if line.startswith('DATA '):
            p = line.split(); ax = int(p[1]); uq[ax] = float(p[8])
            tele.append((time.perf_counter(), ax, G(float(p[4])), G(float(p[7])), float(p[8])))
            return
        original(line)
    g._link.on_line = rx
    t0 = time.perf_counter(); stream = {'axis': 2, 'at': -99.0}
    tgt = list(START); lowering = [False]

    def watch(axis):
        stream['axis'] = axis; stream['at'] = -99.0

    def tick(rates=(0, 0, 0)):
        t = time.perf_counter() - t0
        if t - stream['at'] > 30:
            ax = stream['axis']
            g.command(f'STREAM {ax} 50 35000', expected=f'OK STREAM {ax}'); stream['at'] = t
        g.targets(*tgt, rates=list(rates))
        f = g.positions()
        rows.append((round(t, 3), *(round(G(x['position']), 2) for x in f), *(round(G(v), 2) for v in tgt),
                     uq[1], uq[2], uq[3]))
        if not lowering[0]:
            for n, x in enumerate(f, 1):
                if x['fault'] != 'NONE' or not x['enabled']:
                    raise Abort(f'axis {n} fault {x["fault"]}')
            for n, lim in LIM.items():
                err = G(f[n - 1]['position'] - tgt[n - 1])
                if abs(err) > lim:
                    raise Abort(f'axis {n} error {err:+.1f} deg')
        time.sleep(0.02)
        return f

    def glide(axis, goal, speed, uq_stop=False):
        i = axis - 1; high = None
        while abs(tgt[i] - goal) > 1e-4:
            step = math.copysign(min(speed * 0.02, abs(goal - tgt[i])), goal - tgt[i])
            tgt[i] += step
            rates = [0, 0, 0]; rates[i] = step / 0.02
            tick(rates)
            if uq_stop and abs(uq[axis]) >= 0.92 * CAP[axis]:
                high = high or time.perf_counter()
                if time.perf_counter() - high > 0.4:
                    return f'Uq{axis} at 92% of {CAP[axis]} V at {G(tgt[i]):.1f} deg'
            else:
                high = None
        for _ in range(15): tick()
        return f'reached {G(goal):.1f} deg'

    def hold(secs):
        end = time.perf_counter() + secs
        while time.perf_counter() < end: tick()

    def lower():
        lowering[0] = True
        f = g.positions()
        for i in range(3): tgt[i] = f[i]['position']
        glide(3, START[2], 0.5); glide(2, START[1], 0.3); glide(1, START[0], 0.5)
        hold(0.5)

    try:
        for ax in (1, 2, 3): g.enable(ax)
        hold(0.5)
        if a.phase == 'load':
            watch(2)
            glide(3, D(45), 0.4)
            m = len(rows)
            result['m2_sweep'] = []
            for v in [float(x) for x in a.m2_sweep.split(',')] + [a.top]:
                r = glide(2, D(v), a.lift, uq_stop=True); result['m2_sweep'].append(r)
                print('M2 ->', v, ':', r, flush=True)
                if not r.startswith('reached'): break
            result['lift'] = result['m2_sweep'][-1]
            hm = len(rows); hold(a.hold)
            top = rows[hm:]
            result['hold_top'] = dict(m2_deg=sum(r[2] for r in top) / len(top),
                                      err_max=max(abs(r[2] - r[5]) for r in top),
                                      uq2_mean=sum(r[8] for r in top) / len(top),
                                      uq2_max=max(abs(r[8]) for r in top))
            print('M2 hold at top:', result['hold_top'], flush=True)
            if result['lift'].startswith('reached'):
                watch(3); hold(0.3)
                result['m3_sweep'] = [glide(3, D(v), 0.3, uq_stop=True) for v in [float(x) for x in a.m3_sweep.split(',')]]
                print('M3 sweep:', result['m3_sweep'], flush=True)
                watch(1); hold(2.0)
                result['base_hold_uq'] = max(abs(r[7]) for r in rows[-90:])
            glide(2, D(a.top) if result['lift'].startswith('reached') else tgt[1], 0.2)
        elif a.phase == 'steps':
            glide(3, D(45), 0.4); glide(2, D(a.top), a.lift)
            watch(a.axis); hold(0.5)
            base = list(tgt); i = a.axis - 1
            result['trials'] = []
            for spec in a.gains.split(';'):
                vals = [float(x) for x in spec.split(',')]
                vp, vi, pp = vals[:3]
                g.command(f'PID {a.axis} VEL {vp} {vi} 0 1000'); g.command(f'PID {a.axis} POS {pp} 0 0 0')
                if len(vals) > 3: g.command(f'BRAKE {a.axis} {vals[3]}')
                if len(vals) > 4: g.command(f'FILTER {a.axis} {vals[4]}')
                hold(1.0)
                trial = dict(gains=vals, marks=[], start=len(tele))
                for s in [float(x) for x in a.steps.split(',')]:
                    tgt[i] = base[i] + D(s); trial['marks'].append((time.perf_counter(), G(tgt[i])))
                    hold(a.dwell)
                trial['end'] = len(tele); result['trials'].append(trial)
                print('gains', vals, 'done', flush=True)
            tgt[:] = base; hold(0.5)
            prof = PROFILES[AXIS_PROFILES[a.axis]]
            g.command(f'PID {a.axis} VEL {prof["velocity_pi"][0]} {prof["velocity_pi"][1]} 0 1000')
            g.command(f'PID {a.axis} POS {prof["position_p"]} 0 0 0')
            g.command(f'BRAKE {a.axis} {prof.get("brake", 0)}'); g.command(f'FILTER {a.axis} {prof.get("filter", 0.02)}')
        lower()
        g.disable(3); g.disable(2); g.disable(1)
        result['abort'] = None
    except (Abort, DriverError) as e:
        result['abort'] = str(e); print('ABORT:', e, flush=True)
        try:
            lower()
        except Exception as e2:
            print('lowering failed:', e2, flush=True)
        g._link.send('ESTOP'); time.sleep(0.2)
    finally:
        g._link.send('ESTOP'); time.sleep(0.2)
result['rows'] = rows; result['tele'] = tele
json.dump(result, open(a.out, 'w'))

# Step analysis from the 50 Hz telemetry of the stepped axis.
for trial in result.get('trials', []):
    tl = [x for x in tele[trial['start']:trial['end']] if x[1] == a.axis]
    out = []
    for k, (tm, goal) in enumerate(trial['marks']):
        end = trial['marks'][k + 1][0] if k + 1 < len(trial['marks']) else tm + a.dwell
        seg = [x for x in tl if tm <= x[0] < end]
        prev = [x for x in tl if x[0] < tm]
        if not seg or not prev: continue
        start = prev[-1][2]; d = goal - start
        if abs(d) < 1: continue
        over = max((x[2] - goal) * (1 if d > 0 else -1) for x in seg)
        settle = next((x[0] - tm for j, x in enumerate(seg) if all(abs(y[2] - goal) < 0.5 for y in seg[j:])), None)
        tail = [x[2] - goal for x in seg if x[0] > end - 0.5]
        rms = (sum(v * v for v in tail) / len(tail)) ** .5 if tail else float('nan')
        out.append(f'{d:+.0f}: over {over:+.2f} settle {"-" if settle is None else f"{settle:.2f}"} rms {rms:.2f} uq {max(abs(x[4]) for x in seg):.1f}')
    print('gains', trial['gains'], '|', ' | '.join(out))
