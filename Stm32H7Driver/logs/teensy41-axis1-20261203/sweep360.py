"""Axis sweep 0 -> +360 -> 0 -> -360 -> 0 deg with S-curve legs, via GimbalDriver.

sweep360.py DRIVER_DIR PORT AXIS PROFILE OUT_PREFIX
Records POS feedback per cycle and 50 Hz DATA telemetry; ESTOPs if |error| > 25 deg.
"""
import json, math, sys, time
sys.path.insert(0, sys.argv[1])
from stm32h7_driver import GimbalDriver

port, axis, profile, out = sys.argv[2], int(sys.argv[3]), sys.argv[4], sys.argv[5]
LEG_S, HOLD_S, LIMIT_DEG = 4.0, 1.0, 25.0
legs = [(0, 360), (360, 0), (0, -360), (-360, 0)]

def plan(t):
    """(target deg, rate deg/s, leg index or -1 during holds)."""
    for i, (a, b) in enumerate(legs):
        t0 = HOLD_S + i * (LEG_S + HOLD_S)
        if t < t0:
            return a, 0.0, -1
        if t < t0 + LEG_S:
            u = (t - t0) / LEG_S
            return a + (b - a) * (1 - math.cos(math.pi * u)) / 2, (b - a) * math.pi / (2 * LEG_S) * math.sin(math.pi * u), i
    return legs[-1][1], 0.0, -1

total = HOLD_S + len(legs) * (LEG_S + HOLD_S)
rows, telemetry, abort = [], [], None
with GimbalDriver(port) as g:
    g.setup_motor(axis, profile)                      # loads the saved calibration
    original = g._receive
    g._link.on_line = lambda l: telemetry.append(l) if l.startswith('DATA ') else original(l)
    g.command(f'STREAM {axis} 50 {int(total * 1000) + 1500}', expected=f'OK STREAM {axis}')
    g.enable(axis)
    start = time.perf_counter(); k = 0
    vals = [None, None, None]; rates = [None, None, None]
    while (t := time.perf_counter() - start) < total:
        deg, rate, leg = plan(t)
        vals[axis - 1], rates[axis - 1] = math.radians(deg), math.radians(rate)
        g.targets(*vals, rates=rates)
        fb = g.positions()[axis - 1]
        tm = time.perf_counter() - start
        goal = plan(tm)[0]
        pos = math.degrees(fb['position'])
        rows.append({'t': tm, 'target': goal, 'pos': pos, 'vel': math.degrees(fb['velocity']), 'leg': plan(tm)[2]})
        if fb['fault'] != 'NONE' or not fb['enabled']:
            abort = f'axis stopped: {fb}'; break
        if abs(pos - goal) > LIMIT_DEG:
            abort = f'error {pos - goal:+.1f} deg exceeded {LIMIT_DEG} deg at t={tm:.2f}s'; g.estop(); break
        k += 1
        time.sleep(max(0, start + k * 0.02 - time.perf_counter()))
    time.sleep(0.3)
    status = g.status(axis)
json.dump({'rows': rows, 'telemetry': telemetry, 'abort': abort,
           'status': {k: status[k] for k in ('fault', 'loop_us', 'worst_us', 'i2c_errors', 'velpid', 'pospid')}},
          open(out + '.json', 'w'))
print('abort:', abort)
print('status:', {k: status[k] for k in ('fault', 'loop_us', 'worst_us', 'i2c_errors')})
