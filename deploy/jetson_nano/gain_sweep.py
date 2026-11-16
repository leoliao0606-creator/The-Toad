"""Score each step of a correction-gain sweep (TOAD_PAN_GAIN_SCHEDULE) on centring and oscillation.

    python3 gain_sweep.py results/gh5-live-<time>.jsonl [--settle-s 2] [--osc-weight 1]

Each planned frame records the correction gain in use (gimbal.position.correction_gain and gain_step).
Per step, after dropping the first --settle-s seconds (the change of gain):
  off-centre  |ball offset from the image centre| in degrees on frames with the ball found (median, rms)
  on target   share of frames with the ball found and within 2 deg of centre
  oscillation the motor angle minus its own 0.25 s moving average (rms, deg): fast back-and-forth of the
              pan (ringing at 2-6 Hz) that a smooth follow of the hand does not have; plus motor reversals/s
  hand speed  median |ball rate| in the base frame, to see whether the steps saw similar motion
Steps with the same gain (a sweep up and down) are pooled. Cost = rms off-centre + osc_weight x oscillation
rms; the lowest cost is the recommendation. Both terms are in degrees, so weight 1 counts a degree of
shaking like a degree of centring error.
"""
import argparse
import json
import math
from collections import OrderedDict
from pathlib import Path

import numpy as np

DEG = math.degrees(1.)
ON_TARGET_DEG = 2.
REVERSAL_MIN_DEG_S = 5.
SMOOTH_S = .25  # short enough that a hand swing (<1 Hz) barely shows, long enough for 2-6 Hz ringing


def read(records):
    frames, settings = [], {}
    with Path(records).open() as handle:
        for line in handle:
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if 'capture_monotonic_s' not in row:
                if row.get('type') != 'summary':
                    settings = (row.get('gimbal') or {}).get('config') or settings
                continue
            decision = row.get('gimbal') or {}
            position = decision.get('position') or {}
            ball = decision.get('ball') or {}
            target = decision.get('target') or {}
            frames.append({'t': row['capture_monotonic_s'], 'usable': bool(decision.get('usable')),
                           'gain': position.get('correction_gain'), 'step': position.get('gain_step'),
                           'offset': ball.get('offset_rad'), 'rate': target.get('smooth_rate_rad_s')})
    motor = []
    path = Path(str(records) + '.motor.jsonl')
    if path.exists():
        with path.open() as handle:
            for line in handle:
                try:
                    m = json.loads(line)
                    motor.append((m['t'], m['position_rad'], m.get('rate_rad_s')))
                except (ValueError, KeyError):
                    continue
    return frames, motor, settings


def steps_of(frames):
    """[(step, gain, start_s, end_s)] from the first and last frame of each step, in time order."""
    spans = OrderedDict()
    for f in frames:
        if f['step'] is None:
            continue
        span = spans.setdefault(f['step'], [f['gain'], f['t'], f['t']])
        span[2] = f['t']
    ordered = sorted(spans.items(), key=lambda item: item[1][1])
    result = []
    for i, (step, (gain, start, end)) in enumerate(ordered):
        end = ordered[i + 1][1][1] if i + 1 < len(ordered) else end
        result.append((step, gain, start, end))
    return result


def oscillation(motor, start, end):
    """(rms of the motor angle about its 0.6 s moving average in deg, reversals per second) or (None, None)."""
    inside = [(t, p, r) for t, p, r in motor if start <= t <= end]
    if len(inside) < 20:
        return None, None
    t = np.array([m[0] for m in inside])
    grid = np.arange(t[0], t[-1], .01)
    angle = np.interp(grid, t, [m[1] for m in inside]) * DEG
    n = max(3, int(round(SMOOTH_S / .01)) | 1)
    if len(grid) <= n:
        return None, None
    smooth = np.convolve(angle, np.ones(n) / n, mode='valid')
    residual = angle[n // 2:n // 2 + len(smooth)] - smooth
    rates = [r * DEG for _, _, r in inside if r is not None and abs(r * DEG) > REVERSAL_MIN_DEG_S]
    signs = np.sign(rates)
    reversals = int(np.sum(signs[1:] != signs[:-1])) if len(signs) > 1 else 0
    return float(np.sqrt(np.mean(residual ** 2))), reversals / max(t[-1] - t[0], 1e-6)


def score_window(frames, motor, start, end):
    inside = [f for f in frames if start <= f['t'] <= end]
    if not inside:
        return None
    found = [f for f in inside if f['usable'] and f['offset'] is not None]
    offsets = np.array([abs(f['offset']) * DEG for f in found])
    rates = np.array([abs(f['rate']) * DEG for f in found if f['rate'] is not None])
    osc, reversals = oscillation(motor, start, end)
    return {'seconds': end - start, 'frames': len(inside), 'found_pct': 100. * len(found) / len(inside),
            'on_target_pct': 100. * float(np.sum(offsets <= ON_TARGET_DEG)) / len(inside),
            'median_off_deg': float(np.median(offsets)) if len(offsets) else None,
            'rms_off_deg': float(np.sqrt(np.mean(offsets ** 2))) if len(offsets) else None,
            'osc_rms_deg': osc, 'reversals_per_s': reversals,
            'hand_speed_deg_s': float(np.median(rates)) if len(rates) else None}


def _pool(windows):
    total = sum(w['seconds'] for w in windows)
    pooled = {'seconds': total, 'windows': len(windows)}
    for key in ('found_pct', 'on_target_pct', 'median_off_deg', 'rms_off_deg', 'osc_rms_deg', 'reversals_per_s',
                'hand_speed_deg_s'):
        values = [(w[key], w['seconds']) for w in windows if w.get(key) is not None]
        pooled[key] = (sum(v * s for v, s in values) / sum(s for _, s in values)) if values else None
    return pooled


def analyse(records, settle_s=2., osc_weight=1.):
    frames, motor, settings = read(records)
    steps = steps_of(frames)
    if not steps:
        raise ValueError('{} has no gain-sweep steps (run with TOAD_PAN_GAIN_SCHEDULE)'.format(records))
    per_step = []
    for step, gain, start, end in steps:
        window = score_window(frames, motor, start + settle_s, end)
        if window is not None:
            per_step.append(dict(window, step=step, gain=gain))
    by_gain = OrderedDict()
    for w in sorted(per_step, key=lambda w: w['gain']):
        by_gain.setdefault(w['gain'], []).append(w)
    pooled = []
    for gain, windows in by_gain.items():
        p = _pool(windows)
        p['gain'] = gain
        p['cost'] = (None if p['rms_off_deg'] is None or p['osc_rms_deg'] is None
                     else p['rms_off_deg'] + osc_weight * p['osc_rms_deg'])
        pooled.append(p)
    ranked = [p for p in pooled if p['cost'] is not None]
    best = min(ranked, key=lambda p: p['cost']) if ranked else None
    return {'records': str(records), 'settle_s': settle_s, 'osc_weight': osc_weight, 'steps': per_step,
            'by_gain': pooled, 'best_gain': None if best is None else best['gain'],
            'schedule': settings.get('gain_schedule'), 'step_s': settings.get('gain_step_s')}


def _f(value, fmt):
    return '-' if value is None else fmt.format(value)


def format_report(result):
    lines = ['Gain sweep of {} ({} steps, first {:g} s of each step skipped)'.format(
        Path(result['records']).name, len(result['steps']), result['settle_s'])]
    header = '{:>5} {:>4} {:>7} {:>7} {:>8} {:>8} {:>8} {:>7} {:>7} {:>6}'.format(
        'step', 'gain', 'found%', 'on%', 'med off', 'rms off', 'osc rms', 'rev/s', 'hand', 'cost')
    lines.append(header)
    for w in result['steps']:
        lines.append('{:>5} {:>4g} {:>7} {:>7} {:>8} {:>8} {:>8} {:>7} {:>7}'.format(
            w['step'] + 1, w['gain'], _f(w['found_pct'], '{:.0f}'), _f(w['on_target_pct'], '{:.0f}'),
            _f(w['median_off_deg'], '{:.2f}'), _f(w['rms_off_deg'], '{:.2f}'), _f(w['osc_rms_deg'], '{:.2f}'),
            _f(w['reversals_per_s'], '{:.1f}'), _f(w['hand_speed_deg_s'], '{:.0f}')))
    lines.append('Pooled by gain:')
    lines.append(header.replace(' step', '    n'))
    for p in result['by_gain']:
        mark = '  <- best' if p['gain'] == result['best_gain'] else ''
        lines.append('{:>5} {:>4g} {:>7} {:>7} {:>8} {:>8} {:>8} {:>7} {:>7} {:>6}{}'.format(
            p['windows'], p['gain'], _f(p['found_pct'], '{:.0f}'), _f(p['on_target_pct'], '{:.0f}'),
            _f(p['median_off_deg'], '{:.2f}'), _f(p['rms_off_deg'], '{:.2f}'), _f(p['osc_rms_deg'], '{:.2f}'),
            _f(p['reversals_per_s'], '{:.1f}'), _f(p['hand_speed_deg_s'], '{:.0f}'), _f(p['cost'], '{:.2f}'), mark))
    lines.append('on% within {:g} deg of centre; off = |ball offset from image centre| deg; osc = motor angle about its '
                 '{:g} s average, rms deg; hand = median ball speed deg/s; cost = rms off + {:g} x osc'.format(
                     ON_TARGET_DEG, SMOOTH_S, result['osc_weight']))
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('records', type=Path)
    parser.add_argument('--settle-s', type=float, default=2.)
    parser.add_argument('--osc-weight', type=float, default=1.)
    parser.add_argument('--json', type=Path, help='also write the result here')
    args = parser.parse_args(argv)
    result = analyse(args.records, args.settle_s, args.osc_weight)
    print(format_report(result))
    if args.json:
        args.json.write_text(json.dumps(result, indent=2) + '\n')
    return result


if __name__ == '__main__':
    main()
