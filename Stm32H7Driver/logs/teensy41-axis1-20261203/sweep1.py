"""Bounded 5-degree step sweep on one axis. sweep1.py DRIVER_DIR PORT AXIS 'vp,vi,pp' ..."""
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
        if l.startswith(prefix): return l
        if l.startswith('ERR') or 'LIMIT kind' in l or 'ABORTED' in l: return l
    return 'TIMEOUT ' + prefix
with MotorLink(port, on_line=q.put) as link:
    time.sleep(0.4)
    while not q.empty(): q.get_nowait()
    def cmd(c):
        link.send(c); return wait('OK ' + c.split()[0], 3)
    for spec in sys.argv[4:]:
        vp, vi, pp = spec.split(',')
        for c in ('CLEARSTOP', f'CLEAR {axis}', f'PID {axis} VEL {vp} {vi} 0 1000', f'PID {axis} POS {pp} 0 0 0', f'GUARD {axis} 0.6 8'):
            r = cmd(c)
            if not r.startswith('OK'): print(spec, 'setup', c, r); break
        data = []
        cmd(f'STREAM {axis} 50 3000')
        r = cmd(f'TEST {axis} STEP 0.0872665 2500')
        end_line = wait(f'EVENT TEST {axis} DONE', 4, data)
        wait(f'EVENT STREAM', 2, data)
        rows = [l.split() for l in data]
        en = [(int(x[3]), float(x[4]), float(x[7]), float(x[8])) for x in rows if x[9] == '1']
        if not en: print(spec, 'no data', end_line); continue
        goal = max(e[2] for e in en); start = min(e[2] for e in en)
        seg = [e for e in en if abs(e[2] - goal) < 1e-4]
        t0 = seg[0][0] if seg else en[0][0]
        over = math.degrees(max(e[1] for e in seg) - goal) if seg else float('nan')
        settle = next((e[0] - t0 for i, e in enumerate(seg) if all(abs(x[1] - goal) < math.radians(0.5) for x in seg[i:])), None)
        final = math.degrees(sum(e[1] for e in seg[-8:]) / len(seg[-8:]) - goal) if seg else float('nan')
        back = [e for e in en if e[0] > seg[-1][0]] if seg else []
        over_back = math.degrees(start - min(e[1] for e in back)) if back else float('nan')
        result = 'DONE' if 'DONE' in end_line else end_line
        print(f'vel P={vp:>4} I={vi:>3} pos P={pp:>3}: {result:<6} overshoot {over:5.2f} deg (return {over_back:5.2f}), settle(0.5deg) {settle} ms, final {final:+.2f} deg, peak uq {max(abs(e[3]) for e in en):.2f} V', flush=True)
        time.sleep(0.8)
    link.send('ESTOP'); time.sleep(0.3)
