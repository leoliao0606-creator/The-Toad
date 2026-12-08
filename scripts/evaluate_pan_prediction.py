"""Offline check of pan target prediction on a saved realtime record.

For every usable planner frame the base-frame target angle is
    z = motor_pan(t_e) + sign * bearing        at t_e = capture - capture_lead
(fields gimbal.feedback.capture_position_rad, gimbal.input.bearing_rad and
gimbal.input.exposure_estimate_s). A predictor that sees z up to frame k
predicts z at t_e,k + h; the truth is z interpolated at that time from later
frames, so measurement noise in z is part of every error. Predictors:

    hold         z_k (rate_mode none: no extrapolation)
    kalman tau   gimbal_bridge.BaseKalman, the filter rate_mode kalman uses

With a .motor.jsonl beside the record, the script also reports the lag at which
the measured motor angle best matches the target angle (the effective loop lag
from the estimated exposure to the motor).

    .venv/bin/python scripts/evaluate_pan_prediction.py results/desktop-live/gh5-live-....jsonl
"""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import statistics
import sys

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('gimbal_bridge', ROOT / 'deploy/jetson_nano/gimbal_bridge.py')
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


def load(path, sign):
    samples = []
    with open(path) as handle:
        next(handle)
        for line in handle:
            g = json.loads(line).get('gimbal') or {}
            inp, fb = g.get('input') or {}, g.get('feedback') or {}
            b, p, t = inp.get('bearing_rad'), fb.get('capture_position_rad'), inp.get('exposure_estimate_s')
            if g.get('reason') == 'tracking' and None not in (b, p, t):
                samples.append((t, p + sign * b))
    samples.sort()
    return samples


def interpolate(times, values, t):
    """Linear interpolation; None outside the range or across a gap over 60 ms."""
    lo, hi = 0, len(times)
    while lo < hi:
        mid = (lo + hi) // 2
        if times[mid] < t:
            lo = mid + 1
        else:
            hi = mid
    if lo == 0 or lo >= len(times) or times[lo] - times[lo - 1] > .06:
        return None
    t0, t1 = times[lo - 1], times[lo]
    return values[lo - 1] + (values[lo] - values[lo - 1]) * (t - t0) / (t1 - t0)


def evaluate(samples, horizons, predictors, reset_s=.5, warmup=5):
    times = [s[0] for s in samples]
    values = [s[1] for s in samples]
    errors = {name: {h: [] for h in horizons} for name in predictors}
    filters = {name: make() for name, make in predictors.items()}
    since_reset = {name: 0 for name in predictors}
    for t, z in samples:
        for name, kf in filters.items():
            if kf is None:
                predict = lambda h, z=z: z
                since_reset[name] += 1
            else:
                info = kf.update(t, z)[2]
                since_reset[name] = 0 if info['reset'] in ('start', 'gap') else since_reset[name] + 1
                predict = lambda h, kf=kf: kf.predict(h)[0]
            if since_reset[name] < warmup:
                continue
            for h in horizons:
                truth = interpolate(times, values, t + h)
                if truth is not None:
                    errors[name][h].append(predict(h) - truth)
    return errors


def motor_lag(record, samples):
    path = Path(str(record) + '.motor.jsonl')
    if not path.exists():
        return None
    motor = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    mt = [m['t'] for m in motor]
    mp = [m['position_rad'] for m in motor]
    best = None
    for step in range(0, 81):
        lag = step / 100.
        e = [interpolate(mt, mp, t + lag) for t, _ in samples]
        e = [m - z for m, (_, z) in zip(e, samples) if m is not None]
        rms = math.sqrt(sum(v * v for v in e) / len(e))
        if step == 0:
            at_zero = rms
        if best is None or rms < best[1]:
            best = (lag, rms)
    return {'rms_at_zero_lag_deg': math.degrees(at_zero), 'best_lag_ms': best[0] * 1000.,
            'rms_at_best_lag_deg': math.degrees(best[1])}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('record', type=Path)
    parser.add_argument('--sign', type=int, choices=(1, -1), default=1)
    parser.add_argument('--horizons-ms', default='100,200,300,400,500')
    parser.add_argument('--tau-ms', default='80,120,200', help='Comma-separated Kalman rate decay constants')
    parser.add_argument('--sigma-deg', type=float, default=.2)
    parser.add_argument('--accel', type=float, default=10.)
    parser.add_argument('--every', type=int, default=1, help='Use every Nth sample (e.g. 8 imitates 7.5 Hz)')
    parser.add_argument('--json', type=Path, help='New file for the full result')
    args = parser.parse_args(argv)
    samples = load(args.record, args.sign)
    if len(samples) < 20:
        parser.error('fewer than 20 usable planner frames in {}'.format(args.record))
    used = samples[::args.every]
    horizons = [float(v) / 1000. for v in args.horizons_ms.split(',')]
    predictors = {'hold': lambda: None}
    for tau in (float(v) / 1000. for v in args.tau_ms.split(',')):
        predictors['kalman tau {:.0f} ms'.format(tau * 1000.)] = (
            lambda tau: lambda: bridge.BaseKalman(tau, math.radians(args.sigma_deg), args.accel))(tau)
    errors = evaluate(used, horizons, predictors)
    # Truth comes from all samples even when --every thins the predictor's input.
    if args.every > 1:
        times = [s[0] for s in samples]
        values = [s[1] for s in samples]
        errors = {name: {h: [] for h in horizons} for name in predictors}
        filters = {name: make() for name, make in predictors.items()}
        count = 0
        for t, z in used:
            count += 1
            for name, kf in filters.items():
                if kf is not None:
                    kf.update(t, z)
                if count <= 5:
                    continue
                for h in horizons:
                    truth = interpolate(times, values, t + h)
                    if truth is not None:
                        errors[name][h].append((z if kf is None else kf.predict(h)[0]) - truth)
    gaps = [b[0] - a[0] for a, b in zip(used, used[1:])]
    result = {'record': str(args.record), 'usable_frames': len(samples), 'used_frames': len(used),
              'median_sample_gap_ms': statistics.median(gaps) * 1000.,
              'kalman': {'sigma_deg': args.sigma_deg, 'accel': args.accel}, 'horizons_ms': [h * 1000. for h in horizons],
              'rms_deg': {}, 'median_abs_deg': {}, 'motor_lag': motor_lag(args.record, samples)}
    print('{}: {} usable frames, using {} (median gap {:.1f} ms)'.format(
        args.record.name, len(samples), len(used), result['median_sample_gap_ms']))
    header = '{:<20}'.format('RMS / median |err|') + ''.join('{:>14}'.format('{:.0f} ms'.format(h * 1000.)) for h in horizons)
    print(header)
    for name in predictors:
        rms = [math.degrees(math.sqrt(sum(e * e for e in errors[name][h]) / len(errors[name][h]))) for h in horizons]
        med = [math.degrees(statistics.median(abs(e) for e in errors[name][h])) for h in horizons]
        result['rms_deg'][name], result['median_abs_deg'][name] = rms, med
        print('{:<20}'.format(name) + ''.join('{:>14}'.format('{:.2f} / {:.2f}'.format(r, m)) for r, m in zip(rms, med)))
    if result['motor_lag']:
        lag = result['motor_lag']
        print('motor vs target: RMS {:.2f} deg at zero lag, {:.2f} deg when the motor is read {:.0f} ms later'.format(
            lag['rms_at_zero_lag_deg'], lag['rms_at_best_lag_deg'], lag['best_lag_ms']))
    if args.json:
        with args.json.open('x') as handle:
            json.dump(result, handle, indent=2)
    return result


if __name__ == '__main__':
    main()
