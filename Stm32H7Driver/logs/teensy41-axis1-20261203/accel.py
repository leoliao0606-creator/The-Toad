"""Bounded acceleration runs: TEST REV at rising speeds, telemetry at 50 Hz.

accel.py DRIVER_DIR PORT AXIS OUT_JSON  'volts:speed_rad_s:ms' ...
"""
import json, math, queue, sys, time
sys.path.insert(0, sys.argv[1])
from usb_control import MotorLink
port, axis, out = sys.argv[2], int(sys.argv[3]), sys.argv[4]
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

def analyze(lines, target):
    r = [x.split() for x in lines]
    s = [(int(x[3]) / 1000, float(x[4]), float(x[8]), int(x[9])) for x in r]
    s = [p for p in s if p[3]]
    if len(s) < 8: return None
    t = [p[0] for p in s]; pos = [p[1] for p in s]; uq = [p[2] for p in s]
    vel = [(pos[k + 1] - pos[k - 1]) / (t[k + 1] - t[k - 1]) for k in range(1, len(s) - 1)]
    acc = [(vel[k + 1] - vel[k - 1]) / (t[k + 2] - t[k]) for k in range(1, len(vel) - 1)]
    vmax, vmin = max(vel), min(vel)
    # time from the first commanded motion to 90 % of the forward target speed
    i0 = next((k for k, v in enumerate(vel) if v > 0.1 * target), None)
    i9 = next((k for k, v in enumerate(vel) if v > 0.9 * target), None)
    return {'peak_speed_fwd': vmax, 'peak_speed_rev': vmin, 'peak_accel': max(map(abs, acc)),
            'rise_10_90_ms': None if i0 is None or i9 is None else round((t[i9 + 1] - t[i0 + 1]) * 1000),
            'peak_uq': max(map(abs, uq)), 'saturated_fraction': sum(abs(u) > 0.97 * max(map(abs, uq)) for u in uq) / len(uq),
            'travel_deg': math.degrees(max(pos) - min(pos))}

results = []
with MotorLink(port, on_line=q.put) as link:
    time.sleep(0.4)
    while not q.empty(): q.get_nowait()
    def cmd(c): link.send(c); return wait('OK ' + c.split()[0], 3)
    for spec in sys.argv[5:]:
        volts, speed, ms = spec.split(':')
        for c in ('CLEARSTOP', f'CLEAR {axis}', f'LIMIT {axis} {volts} 15 2', f'GUARD {axis} 7 20'):
            r = cmd(c)
            if not r.startswith('OK'): print(spec, c, '->', r)
        data = []
        cmd(f'STREAM {axis} 50 {int(ms) + 500}')
        start = cmd(f'TEST {axis} REV {speed} {ms}')
        end = wait(f'EVENT TEST {axis} DONE', int(ms) / 1000 + 3, data)
        wait('EVENT STREAM', 2, data)
        res = analyze(data, float(speed)) or {}
        res.update({'volts': float(volts), 'target_rad_s': float(speed), 'duration_ms': int(ms),
                    'outcome': 'DONE' if 'DONE' in end else end, 'start': start})
        results.append(res)
        print(json.dumps({k: (round(v, 2) if isinstance(v, float) else v) for k, v in res.items() if k != 'start'}), flush=True)
        if 'DONE' not in end:
            break
        time.sleep(6 if float(volts) > 6 else 1)   # firmware cooldown after bursts above 6 V
    cmd(f'LIMIT {axis} 6 6 2')
    link.send('ESTOP'); time.sleep(0.3)
json.dump(results, open(out, 'w'), indent=1)
