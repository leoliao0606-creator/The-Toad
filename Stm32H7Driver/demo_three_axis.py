"""One-minute three-axis show for the Teensy 4.1 rig (axis 1 base, axis 2
first joint, axis 3 second joint).

    python demo_three_axis.py --port COM5            # run it
    python demo_three_axis.py --dry-run              # check the choreography, no hardware
    python demo_three_axis.py --port COM5 --slow 1.5 # rehearse at 1/1.5 speed
    python demo_three_axis.py --port COM5 --log run.csv

Before starting: the rig at rest (0, 90, 45): the base near its
cable-neutral point, the first joint on its counterweight, the second
joint balanced; the camera looks straight down. The moves are offsets from
there, kept within what the joints hold against gravity around rest (M2
+/-60, M3 +/-35 deg; 2026-12-07, with the camera on). Every axis loads its
saved calibration, so nothing sweeps. Ctrl+C glides home and stops. A fault
or a tracking error over 25 deg stops all axes at once (the joints then
swing back to rest). --log writes the CSV even when the show stops early.

Acts (about 60 s):
   0  wake up      camera peeks up, base glances around, joint nods
  10  panorama     camera tilts up 25 deg; base turns +180 / -180 deg
  22  figure-8     all three axes trace a 1:2:3 Lissajous together
  34  snap         quick point-and-hold moves to five poses
  45  pirouette    base turns 200 deg and back while joint and head wave in counter-phase
  53  statue       dead still, looking up and to the side
  57  bow          a last nod, back to rest looking down
"""
import argparse, math, sys, time

from motor_profiles import AXIS_PROFILES
from stm32h7_driver import DriverError, GimbalDriver

D = math.radians
AXES = (1, 2, 3)
# Offsets from rest. Range: what each joint holds against gravity with the
# camera on (RUNBOOK: M2 about +/-60, M3 about +/-35 deg under their caps);
# speeds and accelerations from the 2026-12-03 measurements, with margin.
LIMITS = {1: dict(range=D(200), speed=5.0, accel=40.0),   # cables allow ~+/-280 deg
          2: dict(range=D(40), speed=3.0, accel=25.0),
          3: dict(range=D(30), speed=6.0, accel=60.0)}
ERROR_STOP = D(25)
TILT = D(25)  # how far the camera tilts up from straight down in the panorama


def ease(u):
    """Minimum-jerk 0..1 blend."""
    u = min(1.0, max(0.0, u))
    return u * u * u * (10 - 15 * u + 6 * u * u)


def keyframes(t, frames):
    """Min-jerk interpolation through (time, a1, a2, ...) keyframes."""
    if t <= frames[0][0]:
        return frames[0][1:]
    for (t0, *p0), (t1, *p1) in zip(frames, frames[1:]):
        if t <= t1:
            s = ease((t - t0) / (t1 - t0))
            return tuple(a + (b - a) * s for a, b in zip(p0, p1))
    return frames[-1][1:]


def envelope(t, t0, t1, ramp=1.5):
    return ease((t - t0) / ramp) * ease((t1 - t) / ramp)


# Snap poses: (base, joint, head) in degrees, each reached in 0.55 s and held.
SNAPS = [(60, 20, -25), (0, -20, 20), (-55, 25, -20), (-10, -15, 25), (0, 0, 0)]


def show(t):
    """Offsets (axis1, axis2, axis3) from the rest pose in radians at show
    time t (seconds). At rest the camera looks straight down; a negative M3
    offset tilts it up toward azimuth 0, a positive one the other way, and
    M2 tilts it sideways."""
    if t < 10:   # wake up: peek up, glance left and right, nod
        a1 = keyframes(t, [(3.5, 0), (5.2, D(35)), (7.0, D(-35)), (8.8, 0)])[0]
        a2 = D(8) * math.sin(2 * math.pi * (t - 3.5) / 2.6) * envelope(t, 3.5, 10)
        a3 = keyframes(t, [(1.0, 0), (3.0, D(-20)), (5.2, D(-10)), (7.0, D(-20)), (9.5, 0)])[0]
        return a1, a2, a3
    if t < 22:   # panorama: camera tilted up, the base sweeps all the way round
        a1, a3 = keyframes(t, [(10, 0, 0), (11.5, 0, -TILT), (15, D(180), -TILT),
                               (19.5, D(-180), -TILT), (22, 0, 0)])
        return a1, 0.0, a3
    if t < 34:   # figure-8: base sine, joint at twice and head at three times the frequency
        w = 2 * math.pi / 4.0
        e = envelope(t, 22, 34)
        u = t - 22
        return D(60) * e * math.sin(w * u), D(15) * e * math.sin(2 * w * u), D(20) * e * math.sin(3 * w * u)
    if t < 45:   # snap: 0.55 s moves, 1.45 s holds
        frames = [(34, 0, 0, 0)]
        for k, pose in enumerate(SNAPS):
            start = 34.6 + 2.0 * k
            frames += [(start, *frames[-1][1:]), (start + 0.55, *(D(x) for x in pose))]
        frames.append((45, 0, 0, 0))
        return keyframes(t, frames)
    if t < 53:   # pirouette with a counter-phase wave
        a1 = keyframes(t, [(45, 0, 0), (45.5, 0, 0), (48.5, D(200), 0), (49.5, D(200), 0), (52.5, 0, 0)])[0]
        wave = envelope(t, 45, 53, 1.0) * math.sin(2 * math.pi * (t - 45) / 2.0)
        return a1, D(15) * wave, -D(20) * wave
    if t < 57:   # statue: looking up and to the side
        return keyframes(t, [(53, 0, 0, 0), (54, 0, D(20), D(-20))])
    # bow: a last nod, then back to rest looking down
    _, a2 = keyframes(t, [(57, 0, D(20)), (59.5, 0, 0)])
    a3 = keyframes(t, [(57, D(-20)), (58.2, D(15)), (59.5, 0)])[0]
    return 0.0, a2, a3


DURATION = 60.0


def profile(slow=1.0, dt=0.002):
    """Peak |position|, speed and acceleration per axis over the whole show."""
    peaks = {i: [0, 0, 0] for i in AXES}
    n = int(DURATION * slow / dt)
    prev = [show(0)] * 2
    for k in range(1, n):
        p = show(k * dt / slow)
        for i in AXES:
            v = (p[i - 1] - prev[1][i - 1]) / dt
            a = (p[i - 1] - 2 * prev[1][i - 1] + prev[0][i - 1]) / dt ** 2
            pk = peaks[i]
            pk[0], pk[1] = max(pk[0], abs(p[i - 1])), max(pk[1], abs(v))
            pk[2] = max(pk[2], abs(a)) if k > 2 else pk[2]
        prev = [prev[1], p]
    return peaks


def check(slow):
    ok = True
    for i, (pos, speed, accel) in profile(slow).items():
        lim = LIMITS[i]
        good = pos <= lim['range'] and speed <= lim['speed'] and accel <= lim['accel']
        ok &= good
        print(f'axis {i}: peak {math.degrees(pos):5.1f} deg (limit {math.degrees(lim["range"]):.0f}), '
              f'{speed:4.2f} rad/s (limit {lim["speed"]}), {accel:5.1f} rad/s^2 (limit {lim["accel"]})'
              f'{"" if good else "  <-- OVER"}')
    return ok


def run(port, slow, log=None):
    errors = {i: [] for i in AXES}; samples = []
    with GimbalDriver(port) as g:
        print('Loading calibration...')
        for axis in AXES:
            g.setup_motor(axis, AXIS_PROFILES[axis])
        for axis in AXES:
            g.enable(axis)
        home = [f['position'] for f in g.positions()]
        act = None
        start = last = time.perf_counter(); t = 0.0; streamed = -99.0
        try:
            while t < DURATION:
                now = time.perf_counter()
                # A steady telemetry stream keeps the USB link busy: without it
                # replies sometimes stalled up to 300 ms on Windows.
                if now - streamed > 30:
                    g.command('STREAM 1 50 35000', expected='OK STREAM 1'); streamed = now
                # Advance show time by at most 50 ms per loop, so a stall
                # pauses the motion instead of making the target jump ahead.
                t += min(now - last, 0.05) / slow; last = now
                p = show(t)
                h = 0.004
                q = show(t + h)
                rates = [(q[i] - p[i]) / h / slow for i in range(3)]
                g.targets(*(home[i] + p[i] for i in range(3)), rates=rates)
                fb = g.positions()
                samples.append((time.perf_counter() - start, t, *p, *(fb[i]['position'] - home[i] for i in range(3))))
                for i in range(3):
                    f = fb[i]
                    if f['fault'] != 'NONE' or not f['enabled']:
                        raise DriverError(f'axis {i + 1} stopped: {f["fault"]}')
                    err = f['position'] - (home[i] + p[i])
                    errors[i + 1].append((err, act or 'wake up'))
                    if abs(err) > ERROR_STOP:
                        raise DriverError(f'axis {i + 1} tracking error {math.degrees(err):+.0f} deg')
                name = next(n for s, n in reversed(ACTS) if t >= s)
                if name != act:
                    act = name; print(f'{t:5.1f} s  {name}', flush=True)
                time.sleep(0.01)
        except KeyboardInterrupt:
            print('Stopping: gliding home...')
            land(g, home)
        except DriverError as exc:
            g.estop(); print('STOPPED:', exc)
            write_log(log, samples)
            return 1
        for _ in range(25):                       # final settle, then release
            g.targets(*home); time.sleep(0.02)
        g.disable(3); g.disable(2); g.disable(1)
    write_log(log, samples)
    for i in AXES:
        e = [x for x, _ in errors[i]]
        if e:
            rms = math.sqrt(sum(x * x for x in e) / len(e))
            per = {}
            for x, name in errors[i]:
                per[name] = max(per.get(name, 0), abs(x))
            print(f'axis {i} tracking: {math.degrees(rms):.2f} deg RMS, max ' +
                  ', '.join(f'{n} {math.degrees(v):.1f}' for n, v in per.items()) + ' deg')
    return 0


def write_log(log, samples):
    """Targets and measured positions, as offsets from rest (radians)."""
    if log:
        with open(log, 'w') as f:
            f.write('wall_s,show_s,target1,target2,target3,pos1,pos2,pos3\n')
            f.writelines(','.join(f'{v:.5f}' for v in row) + '\n' for row in samples)


def land(g, home):
    start = [f['position'] for f in g.positions()]
    for k in range(1, 101):                      # 2 s glide back to home
        s = ease(k / 100)
        g.targets(*(p + (h - p) * s for p, h in zip(start, home)))
        time.sleep(0.02)


ACTS = [(0, 'wake up'), (10, 'panorama'), (22, 'figure-8'), (34, 'snap'),
        (45, 'pirouette'), (53, 'statue'), (57, 'bow')]

if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', default='COM5')
    ap.add_argument('--slow', type=float, default=1.0, help='time stretch, e.g. 1.5 to rehearse')
    ap.add_argument('--dry-run', action='store_true', help='check the choreography only')
    ap.add_argument('--log', help='write a CSV of targets and positions (radians)')
    args = ap.parse_args()
    if args.slow < 1:
        sys.exit('--slow must be at least 1 (faster than designed is not checked)')
    if not check(args.slow):
        sys.exit('Choreography exceeds the limits above; not running.')
    if not args.dry_run:
        sys.exit(run(args.port, args.slow, args.log))
