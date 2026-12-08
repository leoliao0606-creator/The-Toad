"""Bounded TEST on axis 3 with I2C error counting.
test3.py DRIVER_DIR PORT I2C_HZ VOLTS "TEST args after axis" [vp vi pp] [out.log]"""
import math, queue, sys, time
sys.path.insert(0, sys.argv[1])
from stm32h7_driver import GimbalDriver
from usb_control import MotorLink
port, hz, volts, test = sys.argv[2], int(sys.argv[3]), sys.argv[4], sys.argv[5]
gains = sys.argv[6:9] if len(sys.argv) >= 9 else None
out = sys.argv[9] if len(sys.argv) > 9 else None
with GimbalDriver(port) as g:
    kw = dict(i2c_hz=hz)
    if gains: kw.update(velocity_pi=(float(gains[0]), float(gains[1])), position_p=float(gains[2]))
    g.setup_motor(3, 'fit1036', **kw)
q, log = queue.Queue(), []
def wait(prefix, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try: l = q.get(timeout=0.05)
        except queue.Empty: continue
        log.append(l)
        if l.startswith(prefix) or l.startswith('ERR') or 'ABORTED' in l or 'FAULT 3' in l: return l
    return 'TIMEOUT ' + prefix
with MotorLink(port, on_line=q.put) as link:
    time.sleep(0.4)
    def cmd(c, expect=None):
        log.append('>> ' + c); link.send(c); return wait(expect or 'OK ' + c.split()[0], 3)
    cmd('CLEARSTOP'); cmd('CLEAR 3')
    print(cmd(f'LIMIT 3 {volts} 8 1'))
    s0 = cmd('STATUS 3', 'STATUS 3'); e0 = int(s0.split('i2c_errors=')[1].split()[0])
    ms = int(test.split()[2])
    print(cmd('GUARD 3 1.6 15'))
    cmd(f'STREAM 3 50 {ms + 600}')
    print(cmd(f'TEST 3 {test}'))
    print('end:', wait('EVENT TEST 3 DONE', ms / 1000 + 3))
    time.sleep(0.5)
    s1 = cmd('STATUS 3', 'STATUS 3')
    if not s1.startswith('STATUS'): s1 = cmd('STATUS 3', 'STATUS 3')
    link.send('ESTOP'); time.sleep(0.3)
f = dict(x.split('=', 1) for x in s1.split()[2:] if '=' in x)
g0 = dict(x.split('=', 1) for x in s0.split()[2:] if '=' in x)
d = lambda k: int(f.get(k, 0)) - int(g0.get(k, 0))
print(f'i2c errors {d("i2c_errors")}, misses {d("enc_misses")}, rejects {d("enc_rejects")}, bus clears {d("bus_resets")}, '
      f'longest gap {f.get("enc_gap_max_us")} us; loop_us {f["loop_us"]} worst_us {f["worst_us"]} fault {f["fault"]}')
rows = [l.split() for l in log if l.startswith('DATA 3 ')]
s = [(int(x[3]) / 1000, math.degrees(float(x[4]) - float(x[7])), float(x[8]), math.degrees(float(x[7]))) for x in rows if x[9] == '1']
if s:
    e = [r[1] for r in s]
    print(f'{len(s)} samples: error rms {math.sqrt(sum(v*v for v in e)/len(e)):.2f} deg, max {max(map(abs, e)):.1f} deg, |Uq| max {max(abs(r[2]) for r in s):.2f} V, mean Uq {sum(r[2] for r in s)/len(s):+.2f} V')
if out: open(out, 'w').write('\n'.join(log))
# step analysis: overshoot past each target change and time to stay within 0.5 deg
if s and 'STEP' in test:
    edges = [k for k in range(1, len(s)) if abs(s[k][3] - s[k - 1][3]) > 1]
    for n, k in enumerate(edges):
        end = edges[n + 1] if n + 1 < len(edges) else len(s)
        tgt, prev = s[k][3], s[k - 1][3]; d = 1 if tgt > prev else -1
        pos = [s[j][3] + s[j][1] for j in range(k, end)]
        over = max(0.0, max(d * (p - tgt) for p in pos))
        last_out = max((j for j in range(len(pos)) if abs(pos[j] - tgt) > 0.5), default=-1)
        settle = (s[k + last_out + 1][0] - s[k][0]) if last_out + 1 < len(pos) else None
        print(f'  step {prev:+.0f}->{tgt:+.0f} deg: overshoot {over:.1f} deg, settle(0.5 deg) {"never" if settle is None else f"{settle:.2f} s"}')
