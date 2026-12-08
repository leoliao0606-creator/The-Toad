"""Score each step of a planner sweep on centring, oscillation and velocity humps.

    python3 gain_sweep.py results/gh5-live-<time>.jsonl [--settle-s 2] [--osc-weight 1] [--min-one-hump 90]

Two kinds of sweep: correction gains (TOAD_PAN_GAIN_SCHEDULE, setpoint_mode ramp) and smooth response
times (TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE, setpoint_mode smooth). Each planned frame records the value in
use (gimbal.position.correction_gain or sweep_value, and gain_step).
Per step, after dropping the first --settle-s seconds (the change of gain):
  off-centre  |ball offset from the image centre| in degrees on frames with the ball found (median, rms)
  on target   share of frames with the ball found and within 2 deg of centre
  oscillation the motor angle minus its own 0.25 s moving average (rms, deg): fast back-and-forth of the
              pan (ringing at 2-6 Hz) that a smooth follow of the hand does not have; plus motor reversals/s
  hand speed  median |ball rate| in the base frame, to see whether the steps saw similar motion
  humps       commanded moves with one velocity hump, and humps per move (pan_smoothness.py, from the
              acknowledged TARGET lines of <records>.commands.jsonl)
Steps with the same value (a sweep up and down) are pooled. Cost = rms off-centre + osc_weight x
oscillation rms; the recommendation is the lowest cost among the values whose commanded moves had one
velocity hump at least --min-one-hump percent of the time (all values if none did, or without a command
log). Both cost terms are in degrees, so weight 1 counts a degree of shaking like a degree of centring error.
"""
import argparse
import json
import math
from collections import OrderedDict
import importlib.util
from pathlib import Path

import numpy as np

_spec = importlib.util.spec_from_file_location('gain_sweep_smoothness', str(Path(__file__).with_name('pan_smoothness.py')))
smoothness = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(smoothness)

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
            value = position.get('sweep_value', position.get('correction_gain'))
            frames.append({'t': row['capture_monotonic_s'], 'usable': bool(decision.get('usable')),
                           'gain': value, 'step': position.get('gain_step'),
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


def hump_window(rates, start, end):
    """(one-hump %, humps per move) of the commanded velocity between start and end, or (None, None)."""
    if rates is None:
        return None, None
    times, values = rates
    inside = [i for i, t in enumerate(times) if start <= t <= end]
    if len(inside) < 10:
        return None, None
    found = smoothness.analyse([times[i] for i in inside], [values[i] for i in inside])
    return found['unimodal_pct'], found['humps_per_move']


def commanded_rates(records):
    commands = smoothness.read_commands(str(records) + '.commands.jsonl')
    if not commands:
        return None
    times = smoothness.grid_between(commands[0][0], commands[-1][0] + smoothness.FIRMWARE_EXTRAPOLATE_S)
    return times, smoothness.commanded_rate(commands, times)


def score_window(frames, motor, start, end, commanded=None):
    inside = [f for f in frames if start <= f['t'] <= end]
    if not inside:
        return None
    found = [f for f in inside if f['usable'] and f['offset'] is not None]
    offsets = np.array([abs(f['offset']) * DEG for f in found])
    rates = np.array([abs(f['rate']) * DEG for f in found if f['rate'] is not None])
    osc, reversals = oscillation(motor, start, end)
    one_hump, humps = hump_window(commanded, start, end)
    return {'one_hump_pct': one_hump, 'humps_per_move': humps, 'seconds': end - start, 'frames': len(inside), 'found_pct': 100. * len(found) / len(inside),
            'on_target_pct': 100. * float(np.sum(offsets <= ON_TARGET_DEG)) / len(inside),
            'median_off_deg': float(np.median(offsets)) if len(offsets) else None,
            'rms_off_deg': float(np.sqrt(np.mean(offsets ** 2))) if len(offsets) else None,
            'osc_rms_deg': osc, 'reversals_per_s': reversals,
            'hand_speed_deg_s': float(np.median(rates)) if len(rates) else None}


def _pool(windows):
    total = sum(w['seconds'] for w in windows)
    pooled = {'seconds': total, 'windows': len(windows)}
    for key in ('found_pct', 'on_target_pct', 'median_off_deg', 'rms_off_deg', 'osc_rms_deg', 'reversals_per_s',
                'hand_speed_deg_s', 'one_hump_pct', 'humps_per_move'):
        values = [(w[key], w['seconds']) for w in windows if w.get(key) is not None]
        pooled[key] = (sum(v * s for v, s in values) / sum(s for _, s in values)) if values else None
    return pooled


def analyse(records, settle_s=2., osc_weight=1., min_one_hump=90.):
    frames, motor, settings = read(records)
    steps = steps_of(frames)
    if not steps:
        raise ValueError('{} has no sweep steps (run with TOAD_PAN_GAIN_SCHEDULE or TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE)'
                         .format(records))
    commanded = commanded_rates(records)
    per_step = []
    for step, gain, start, end in steps:
        window = score_window(frames, motor, start + settle_s, end, commanded)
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
    smooth_enough = [p for p in ranked if p.get('one_hump_pct') is not None and p['one_hump_pct'] >= min_one_hump]
    best = min(smooth_enough or ranked, key=lambda p: p['cost']) if ranked else None
    response = bool(settings.get('smooth_schedule'))
    return {'records': str(records), 'settle_s': settle_s, 'osc_weight': osc_weight, 'min_one_hump': min_one_hump,
            'steps': per_step, 'by_gain': pooled, 'best_gain': None if best is None else best['gain'],
            'parameter': 'smooth response' if response else 'correction gain',
            'schedule': settings.get('smooth_schedule') if response else settings.get('gain_schedule'),
            'step_s': settings.get('gain_step_s')}


def _f(value, fmt):
    return '-' if value is None else fmt.format(value)


def _value(result, value):
    """A sweep value as shown: gains as they are, smooth response times in ms."""
    return '{:g}'.format(value * 1000. if result.get('parameter') == 'smooth response' else value)


def format_report(result):
    response = result.get('parameter') == 'smooth response'
    lines = ['{} sweep of {} ({} steps, first {:g} s of each step skipped)'.format(
        'Smooth response' if response else 'Gain', Path(result['records']).name, len(result['steps']), result['settle_s'])]
    label = 'ms' if response else 'gain'
    columns = ('step', label, 'found%', 'on%', 'med off', 'rms off', 'osc rms', 'rev/s', 'hand', '1hump%', 'humps', 'cost')
    pattern = '{:>5} {:>5} {:>7} {:>7} {:>8} {:>8} {:>8} {:>7} {:>7} {:>7} {:>6} {:>6}'
    lines.append(pattern.format(*columns))

    def cells(w):
        return (_value(result, w['gain']), _f(w['found_pct'], '{:.0f}'), _f(w['on_target_pct'], '{:.0f}'),
                _f(w['median_off_deg'], '{:.2f}'), _f(w['rms_off_deg'], '{:.2f}'), _f(w['osc_rms_deg'], '{:.2f}'),
                _f(w['reversals_per_s'], '{:.1f}'), _f(w['hand_speed_deg_s'], '{:.0f}'),
                _f(w.get('one_hump_pct'), '{:.0f}'), _f(w.get('humps_per_move'), '{:.2f}'))

    for w in result['steps']:
        lines.append(pattern.format(w['step'] + 1, *(cells(w) + ('',))))
    lines.append('Pooled by {}:'.format('response' if response else 'gain'))
    lines.append(pattern.format(*(('n',) + columns[1:])))
    for p in result['by_gain']:
        mark = '  <- best' if p['gain'] == result['best_gain'] else ''
        lines.append(pattern.format(p['windows'], *(cells(p) + (_f(p['cost'], '{:.2f}'),))) + mark)
    lines.append('on% within {:g} deg of centre; off = |ball offset from image centre| deg; osc = motor angle about its '
                 '{:g} s average, rms deg; hand = median ball speed deg/s; 1hump% = commanded moves with one velocity '
                 'hump, humps = per move; cost = rms off + {:g} x osc; best = lowest cost with 1hump% >= {:g}'.format(
                     ON_TARGET_DEG, SMOOTH_S, result['osc_weight'], result.get('min_one_hump', 90.)))
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('records', type=Path)
    parser.add_argument('--settle-s', type=float, default=2.)
    parser.add_argument('--osc-weight', type=float, default=1.)
    parser.add_argument('--min-one-hump', type=float, default=90.,
                        help='recommend only values whose commanded moves had one velocity hump this often (percent)')
    parser.add_argument('--json', type=Path, help='also write the result here')
    args = parser.parse_args(argv)
    result = analyse(args.records, args.settle_s, args.osc_weight, args.min_one_hump)
    print(format_report(result))
    if args.json:
        args.json.write_text(json.dumps(result, indent=2) + '\n')
    return result


if __name__ == '__main__':
    main()
