"""Find axis 1's travel limits with a slow, low-voltage creep, then park at center.

limits1.py DRIVER_DIR PORT OUT_JSON [volts] [speed_rad_s] [max_deg]
Saves axis 2's calibration first (all axes must be disabled for that).
Contact = |following error| > 4 deg, or |Uq| >= 75% of the cap for 0.2 s.
On contact it backs off 10 deg. Positions are relative to the origin set by
this run's LOAD_CAL; the firmware keeps that origin until LOAD_CAL/ZERO/CAL.
"""
import json, math, sys, time
sys.path.insert(0, sys.argv[1])
from stm32h7_driver import GimbalDriver

port, out = sys.argv[2], sys.argv[3]
VOLTS = float(sys.argv[4]) if len(sys.argv) > 4 else 4.0
SPEED = float(sys.argv[5]) if len(sys.argv) > 5 else 0.3
MAX_DEG = float(sys.argv[6]) if len(sys.argv) > 6 else 360.0
ERR_DEG, UQ_FRAC, UQ_HOLD_S, BACKOFF_DEG = 4.0, 0.75, 0.2, 10.0

uq = [0.0]; trace = []
with GimbalDriver(port) as g:
    g.command('CLEARSTOP'); g.command('CLEAR 2')
    g.command('SAVE_CAL 2', expected='OK SAVE_CAL 2')
    g.setup_motor(1, 'gm5208_base')
    g.command(f'LIMIT 1 {VOLTS} 6 2', expected='OK LIMIT 1')
    original = g._receive
    def rx(l):
        if l.startswith('DATA 1 '):
            uq[0] = float(l.split()[8]); return
        original(l)
    g._link.on_line = rx
    last_stream = [0.0]
    def stream():  # firmware caps a stream at 35 s; renew every 30 s
        if time.perf_counter() - last_stream[0] > 30:
            g.command('STREAM 1 50 35000', expected='OK STREAM 1'); last_stream[0] = time.perf_counter()
    stream()
    g.enable(1)
    t_start = time.perf_counter()

    def hold(target, secs):
        end = time.perf_counter() + secs
        while time.perf_counter() < end:
            stream(); g.targets(target, None, None); time.sleep(0.02)
        return g.positions()[0]['position']

    def creep(direction, start):
        target, high_since = start, None
        while True:
            target += direction * SPEED * 0.02
            stream()
            g.targets(target, None, None, rates=[direction * SPEED, None, None])
            fb = g.positions()[0]
            pos = fb['position']; err = math.degrees(target - pos)
            t = time.perf_counter() - t_start
            trace.append((round(t, 3), round(math.degrees(target), 2), round(math.degrees(pos), 2), uq[0]))
            if fb['fault'] != 'NONE' or not fb['enabled']:
                raise RuntimeError(f'axis 1 stopped: {fb}')
            if abs(uq[0]) >= UQ_FRAC * VOLTS:
                high_since = high_since or t
            else:
                high_since = None
            if abs(err) > ERR_DEG or (high_since and t - high_since >= UQ_HOLD_S):
                why = f'error {err:+.1f} deg' if abs(err) > ERR_DEG else f'Uq {uq[0]:+.2f} V held'
                return pos, why
            if abs(math.degrees(pos)) > MAX_DEG:
                return pos, 'max travel reached, no contact'
            time.sleep(0.02)

    limits = {}
    p = hold(0.0, 0.5)
    for name, d in (('positive', 1), ('negative', -1)):
        stop, why = creep(d, p)
        limits[name] = math.degrees(stop)
        print(f'{name} limit {math.degrees(stop):+.1f} deg ({why})', flush=True)
        p = hold(stop - d * math.radians(BACKOFF_DEG), 1.0)
    center = (limits['positive'] + limits['negative']) / 2
    # move to center at the creep speed, then hold
    cur = p; c = math.radians(center)
    while abs(cur - c) > 0.01:
        cur += math.copysign(min(SPEED * 0.02, abs(c - cur)), c - cur)
        g.targets(cur, None, None); time.sleep(0.02)
    final = hold(c, 1.5)
    print(f'range {limits["positive"] - limits["negative"]:.1f} deg, center {center:+.1f} deg, parked at {math.degrees(final):+.2f} deg', flush=True)
json.dump({'limits_deg': limits, 'center_deg': center, 'volts': VOLTS, 'speed': SPEED, 'trace': trace}, open(out, 'w'))
