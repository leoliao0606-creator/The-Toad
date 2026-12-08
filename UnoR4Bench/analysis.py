"""Measurement maths for the R4 bench. Pure functions: no serial port, unit-tested.

A sample is a dict with keys ms, pos (rad), vel (rad/s), target, uq (V), enabled,
fault, loop_us, heat, vlimit: one DATA line from the firmware.
"""
import math

FIELDS = ('ms', 'pos', 'vel', 'target', 'uq', 'enabled', 'fault', 'loop_us', 'heat', 'vlimit')
G = 9.80665


def parse_data(line):
    parts = line.split()
    if len(parts) != len(FIELDS) + 1 or parts[0] != 'DATA':
        return None
    values = {}
    for key, text in zip(FIELDS, parts[1:]):
        values[key] = int(text) if key in ('ms', 'enabled', 'fault', 'loop_us') else float(text)
    return values if all(math.isfinite(v) for v in values.values()) else None


def linear_fit(xs, ys):
    """Least-squares slope and intercept."""
    n = len(xs)
    if n < 2:
        raise ValueError('need at least two points')
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        raise ValueError('x values are all equal')
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return slope, my - slope * mx


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else float('nan')


def step_metrics(samples, start_pos, amplitude, settle_band=math.radians(1)):
    """Metrics for a STEP test: target start+amplitude, then back to start."""
    goal = start_pos + amplitude
    seg = [s for s in samples if s['enabled'] and abs(s['target'] - goal) < 1e-4]
    if len(seg) < 5:
        return None
    t0 = seg[0]['ms']
    sign = 1 if amplitude > 0 else -1
    rise = next((s['ms'] - t0 for s in seg if (s['pos'] - start_pos) * sign >= 0.9 * abs(amplitude)), None)
    overshoot = max(0.0, max((s['pos'] - goal) * sign for s in seg))
    settle = None
    for i, s in enumerate(seg):
        if all(abs(x['pos'] - goal) < settle_band for x in seg[i:]):
            settle = s['ms'] - t0
            break
    tail = seg[-max(5, len(seg) // 5):]
    final = sum(x['pos'] for x in tail) / len(tail) - goal
    # Sustained oscillation: sign changes of the error late in the hold.
    errs = [x['pos'] - goal for x in tail]
    crossings = sum(1 for a, b in zip(errs, errs[1:]) if a * b < 0 and abs(a - b) > math.radians(0.3))
    return {
        'rise90_ms': rise,
        'overshoot_deg': math.degrees(overshoot),
        'settle_ms': settle,
        'final_error_deg': math.degrees(final),
        'late_rms_deg': math.degrees(rms(errs)),
        'oscillating': crossings >= 4,
        'peak_uq': max(abs(x['uq']) for x in seg),
    }


def step_cost(m):
    """Lower is better. Unsettled or oscillating responses are disqualified."""
    if m is None or m['settle_ms'] is None or m['oscillating']:
        return float('inf')
    return m['settle_ms'] + 40 * m['overshoot_deg'] + 200 * abs(m['final_error_deg']) + 100 * m['late_rms_deg']


def steady_speed(samples, target, fraction=(0.35, 0.65)):
    """Mean speed and drive voltage over the steady middle of a SPEED test."""
    run = [s for s in samples if s['enabled']]
    if len(run) < 10:
        return None
    a, b = int(len(run) * fraction[0]), int(len(run) * fraction[1])
    mid = run[a:b]
    if len(mid) < 4:
        return None
    t = [s['ms'] / 1000 for s in mid]
    p = [s['pos'] for s in mid]
    slope, _ = linear_fit(t, p)  # position slope is cleaner than the filtered velocity
    return {
        'target': target,
        'speed': slope,
        'uq': sum(s['uq'] for s in mid) / len(mid),
        'ripple': max(s['vel'] for s in mid) - min(s['vel'] for s in mid),
        'tracking': slope / target if target else float('nan'),
        'saturated': max(abs(s['uq']) for s in mid) >= 0.98 * mid[0]['vlimit'],
    }


def back_emf_fit(points):
    """Fit uq = ke * speed + friction_v from steady-speed points (both directions)."""
    xs = [abs(p['speed']) for p in points]
    ys = [abs(p['uq']) for p in points]
    ke, friction = linear_fit(xs, ys)
    return {'ke': ke, 'friction_v': friction, 'kv_rpm_per_v': 60 / (2 * math.pi * ke) if ke > 0 else None}


def linearity(samples, pole_pairs):
    """Encoder linearity from an OPEN sweep: measured vs commanded mechanical angle."""
    moving = [s for s in samples if s['target'] > 0]
    if len(moving) < 20:
        return None
    cmd = [s['target'] for s in moving]
    meas = [s['pos'] - moving[0]['pos'] for s in moving]
    slope, intercept = linear_fit(cmd, meas)
    direction = 1 if slope > 0 else -1
    resid = [m - (direction * c + intercept) for c, m in zip(cmd, meas)]
    span = abs(meas[-1] - meas[0])
    return {
        'direction': direction,
        'slope': slope,
        'turns_measured': span / (2 * math.pi),
        'pole_pairs_ok': abs(abs(slope) - 1) < 0.1,
        'error_rms_deg': math.degrees(rms(resid)),
        'error_peak_deg': math.degrees(max(abs(r) for r in resid)),
        # Open-loop drive lags under friction/cogging, so this bounds encoder
        # error plus rotor lag; it is not encoder error alone.
        'note': 'includes open-loop rotor lag and cogging',
    }


def tracking(samples):
    """RMS / peak error between target and position over an enabled run."""
    run = [s for s in samples if s['enabled']]
    if not run:
        return None
    errs = [s['pos'] - s['target'] for s in run]
    return {
        'rms_deg': math.degrees(rms(errs)),
        'peak_deg': math.degrees(max(abs(e) for e in errs)),
        'peak_uq': max(abs(s['uq']) for s in run),
        'peak_speed': max(abs(s['vel']) for s in run),
        'travel_deg': math.degrees(max(s['pos'] for s in run) - min(s['pos'] for s in run)),
    }


def hold_deflection(samples, start_pos, settle_ms=800):
    """Steady deflection (deg) after settle_ms of a hold, and the peak."""
    run = [s for s in samples if s['enabled']]
    if not run:
        return None
    t0 = run[0]['ms']
    late = [s for s in run if s['ms'] - t0 >= settle_ms] or run
    dev = [s['pos'] - start_pos for s in late]
    return {
        'steady_deg': math.degrees(sum(dev) / len(dev)),
        'peak_deg': math.degrees(max(abs(s['pos'] - start_pos) for s in run)),
        'uq_mean': sum(abs(s['uq']) for s in late) / len(late),
    }


def stall_torque(uq, ke, ohms):
    """Voltage-mode stall torque estimate (N*m): 1.5 * Ke * Uq / R (no back-EMF)."""
    return 1.5 * ke * uq / ohms


def load_torque(mass_g, arm_mm, deflection_deg=0.0):
    """Gravity torque (N*m) of a mass on a horizontal lever, reduced by arm droop."""
    return mass_g / 1000 * G * arm_mm / 1000 * math.cos(math.radians(deflection_deg))
