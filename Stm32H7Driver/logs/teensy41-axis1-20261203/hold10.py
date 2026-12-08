"""Hand-push hold: TEST HOLD with motion trips off, 50 Hz telemetry, then
per-push analysis (peak deflection, return time, rebound past target).

hold10.py DRIVER_DIR PORT AXIS VOLTS SECONDS OUT_LOG
"""
import math, queue, sys, time
sys.path.insert(0, sys.argv[1])
from stm32h7_driver import GimbalDriver
from usb_control import MotorLink
from motor_profiles import AXIS_PROFILES

port, axis, volts, secs, out = sys.argv[2], int(sys.argv[3]), sys.argv[4], int(sys.argv[5]), sys.argv[6]
with GimbalDriver(port) as g:
    g.setup_motor(axis, AXIS_PROFILES[axis])

q, log = queue.Queue(), []
def wait(prefix, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try: l = q.get(timeout=0.05)
        except queue.Empty: continue
        log.append(l)
        if l.startswith(prefix) or l.startswith('ERR') or 'ABORTED' in l or 'LIMIT kind' in l:
            return l
    return 'TIMEOUT ' + prefix

with MotorLink(port, on_line=q.put) as link:
    time.sleep(0.4)
    def cmd(c, expect=None):
        log.append('>> ' + c); link.send(c); r = wait(expect or 'OK ' + c.split()[0], 3); print(c, '->', r, flush=True); return r
    for c in ('CLEARSTOP', f'CLEAR {axis}', f'LIMIT {axis} {volts} 6 2', f'STATUS {axis}'):
        cmd(c, 'STATUS' if c.startswith('STATUS') else None)
    cmd(f'STREAM {axis} 50 {secs * 1000 + 1000}')
    r = cmd(f'TEST {axis} HOLD 0 {secs * 1000} NO_MOTION_GUARD')
    print('HOLDING NOW - push away', flush=True)
    end = wait(f'EVENT TEST {axis} DONE', secs + 4)
    print('end ->', end, flush=True)
    wait('EVENT STREAM', 2)
    link.send('ESTOP'); time.sleep(0.3)
open(out, 'w').write('\n'.join(log))

rows = [l.split() for l in log if l.startswith('DATA ')]
s = [(int(x[3]) / 1000, math.degrees(float(x[4]) - float(x[7])), float(x[8])) for x in rows if x[9] == '1']
if not s: sys.exit('no enabled samples')
t0 = s[0][0]; s = [(t - t0, e, u) for t, e, u in s]
print(f'samples {len(s)}, max deflection {max(e for _, e, _ in s):+.1f} / {min(e for _, e, _ in s):+.1f} deg, '
      f'at cap {sum(abs(u) >= 0.98 * float(volts) for *_, u in s) / len(s) * 100:.0f}% of window')
# pushes: excursions beyond 5 deg; after the error first falls back under 1 deg,
# rebound = largest opposite-sign error in the next 1.5 s
i = 0
while i < len(s):
    if abs(s[i][1]) < 5: i += 1; continue
    j = i
    while j < len(s) and abs(s[j][1]) >= 1: j += 1
    seg = s[i:j]; sign = 1 if seg[0][1] > 0 else -1
    peak = max(seg, key=lambda p: abs(p[1]))
    # release: last time the error was within 30% of the peak before coming back
    rel = max(k for k in range(i, j) if abs(s[k][1]) >= 0.3 * abs(peak[1])) if j > i else i
    after = [p for p in s[j:] if p[0] <= (s[j][0] if j < len(s) else 0) + 1.5]
    rebound = max((-sign * p[1] for p in after), default=0)
    ret = (s[j][0] - s[rel][0]) if j < len(s) else None
    print(f'  push at {seg[0][0]:5.1f} s: peak {peak[1]:+6.1f} deg, back within 1 deg '
          f'{"never" if ret is None else f"{ret:.2f} s after release"}, rebound {rebound:.1f} deg past target')
    i = j + 1
