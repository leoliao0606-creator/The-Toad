"""90-degree TEST STEP at given voltage caps; reports overshoot, rebound and settle.

bigstep.py DRIVER_DIR PORT AXIS volts[:brake] [...]  (sets up the axis profile first)
"""
import math, queue, sys, time
sys.path.insert(0, sys.argv[1])
from usb_control import MotorLink
port, axis = sys.argv[2], int(sys.argv[3])
q = queue.Queue()

def wait(prefix, timeout, data=None):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try: l = q.get(timeout=0.05)
        except queue.Empty: continue
        if l.startswith('DATA '):
            if data is not None: data.append(l)
            continue
        if l.startswith(prefix) or l.startswith('ERR') or 'LIMIT kind' in l or 'ABORTED' in l:
            return l
    return 'TIMEOUT ' + prefix

from stm32h7_driver import GimbalDriver
from motor_profiles import AXIS_PROFILES
with GimbalDriver(port) as g:
    g.setup_motor(axis, AXIS_PROFILES[axis])
with MotorLink(port, on_line=q.put) as link:
    time.sleep(0.4)
    while not q.empty(): q.get_nowait()
    def cmd(c): link.send(c); return wait('OK ' + c.split()[0], 3)
    for spec in sys.argv[4:]:
        volts, _, brake = spec.partition(':'); brake = brake or '0'
        for c in ('CLEARSTOP', f'CLEAR {axis}', f'LIMIT {axis} {volts} 15 2', f'BRAKE {axis} {brake}', f'GUARD {axis} 4 20'):
            r = cmd(c)
            if not r.startswith('OK'): print(volts, c, '->', r)
        data = []
        cmd(f'STREAM {axis} 50 4500')
        start = cmd(f'TEST {axis} STEP 1.5708 4000')
        end = wait(f'EVENT TEST {axis} DONE', 7, data)
        wait('EVENT STREAM', 2, data)
        r = [x.split() for x in data]
        s = [(int(x[3]) / 1000, math.degrees(float(x[4])), math.degrees(float(x[7])), float(x[8])) for x in r if x[9] == '1']
        if not s or 'DONE' not in end:
            print(f'{spec}: {start} | {end}'); continue
        goal = max(p[2] for p in s); base = min(p[2] for p in s)
        out = [p for p in s if abs(p[2] - goal) < 1e-3]
        back = [p for p in s if p[0] > out[-1][0]]
        t0 = out[0][0]
        rise = next((p[0] - t0 for p in out if p[1] - base >= 0.9 * (goal - base)), None)
        settle = next((p[0] - t0 for i, p in enumerate(out) if all(abs(x[1] - goal) < 1 for x in out[i:])), None)
        over = max(p[1] for p in out) - goal
        under = min(p[1] for p in out if p[0] > t0 + (rise or 0)) - goal
        ret_over = base - min(p[1] for p in back) if back else float('nan')
        sat = sum(abs(p[3]) >= 0.98 * float(volts) for p in out) / len(out)
        print(f'{volts:>4} V brake {brake:>3}: 90 deg step rise(90%) {rise:.2f} s, overshoot {over:+.1f} deg, '
              f'then {under:+.1f} deg, settle(1 deg) {settle if settle is None else round(settle, 2)} s, '
              f'return overshoot {ret_over:+.1f} deg, saturated {sat*100:.0f}% of step', flush=True)
        time.sleep(6 if float(volts) > 6 else 1.5)
    cmd(f'LIMIT {axis} 6 6 2')
    link.send('ESTOP'); time.sleep(0.3)
