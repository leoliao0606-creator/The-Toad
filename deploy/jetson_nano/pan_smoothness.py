"""Velocity humps per correction: is each pan move one smooth push, or several?

    python3 pan_smoothness.py results/gh5-live-<time>.jsonl     # commanded and motor velocity of one run

A move is a stretch where |velocity| rises above START_DEG_S and lasts until it falls below STOP_DEG_S or
changes sign (a reversal starts a new move). Inside a move every local maximum of |velocity| whose
prominence (height above the higher of the two lowest points separating it from a higher maximum or the
move's ends) is at least max(PROMINENCE_DEG_S, PROMINENCE_FRACTION x the move's peak) counts as a hump. A
unimodal move has exactly one. Moves shorter than MIN_MOVE_S or travelling less than MIN_TRAVEL_DEG are
ignored (noise around zero).

Pure Python (the Nano's Python 3.6, no numpy): pan_metrics.py reports it at the end of every run,
pan_figure.py marks it, gain_sweep.py scores it per step and pan_sim.py checks the planner with it.
Sources in a run: 'commanded' is the set point the board was given (every acknowledged TARGET line of
<records>.commands.jsonl, its rate extrapolated for at most 100 ms, as the board does); 'motor' is the
STM32's own rate from <records>.motor.jsonl, smoothed over MOTOR_SMOOTH_S against encoder noise.
"""
import argparse
import bisect
import json
import math
from pathlib import Path

DEG = math.degrees(1.)
START_DEG_S = 4.
STOP_DEG_S = 2.
MIN_MOVE_S = .1
MIN_TRAVEL_DEG = .5
PROMINENCE_DEG_S = 3.
PROMINENCE_FRACTION = .15
GRID_S = .01
MOTOR_SMOOTH_S = .05
FIRMWARE_EXTRAPOLATE_S = .1


def _finite(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def moves(times, rates, start=START_DEG_S, stop=STOP_DEG_S, min_s=MIN_MOVE_S, min_travel=MIN_TRAVEL_DEG):
    """[(first index, last index)] of the moves in a velocity series (deg/s, any sampling)."""
    found, begin, sign = [], None, 0

    def close(end):
        if begin is None or end <= begin:
            return
        duration = times[end] - times[begin]
        travel = sum(abs(rates[i]) * (times[i + 1] - times[i]) for i in range(begin, end))
        if duration >= min_s and travel >= min_travel:
            found.append((begin, end))

    for i, v in enumerate(rates):
        if not _finite(v):
            close(i - 1)
            begin, sign = None, 0
            continue
        if begin is not None and (abs(v) < stop or v * sign < 0):
            close(i - 1 if v * sign < 0 else i)
            begin, sign = None, 0
        if begin is None and abs(v) > start:
            begin, sign = i, 1 if v > 0 else -1
    close(len(rates) - 1)
    return found


def humps(values, prominence):
    """Indices of the local maxima of non-negative values whose topographic prominence is >= prominence.

    The series is taken to start and end at 0 (a move starts and ends slow), so the highest maximum always
    counts. A plateau is one maximum, at its first sample. Of maxima of exactly equal height the first counts
    as the higher one, so equal humps count once each and equal ripples on a plateau once in all."""
    padded = [0.] + list(values) + [0.]
    n = len(padded)
    kept = []
    i = 1
    while i < n - 1:
        j = i
        while j + 1 < n - 1 and padded[j + 1] == padded[i]:
            j += 1
        height = padded[i]
        if height > padded[i - 1] and height > padded[j + 1]:
            # walk out on each side to the first higher point (or the padded end), keeping the lowest value;
            # to the left an equal maximum counts as higher
            low_left, k = height, i - 1
            while k > 0 and padded[k] < height:
                low_left = min(low_left, padded[k])
                k -= 1
            low_left = min(low_left, padded[k]) if padded[k] < height else low_left
            low_right, k = height, j + 1
            while k < n - 1 and padded[k] <= height:
                low_right = min(low_right, padded[k])
                k += 1
            low_right = min(low_right, padded[k]) if padded[k] <= height else low_right
            if height - max(low_left, low_right) >= prominence:
                kept.append(i - 1)
        i = j + 1
    return kept


def analyse(times, rates, prominence=PROMINENCE_DEG_S, fraction=PROMINENCE_FRACTION, **move_options):
    """Humps per move of a velocity series in deg/s: counts, the share of unimodal moves and the worst moves."""
    found = moves(times, rates, **move_options)
    detail = []
    for begin, end in found:
        speeds = [abs(v) for v in rates[begin:end + 1]]
        peak = max(speeds)
        count = len(humps(speeds, max(prominence, fraction * peak)))
        detail.append({'start_s': times[begin], 'end_s': times[end], 'peak_deg_s': peak, 'humps': count,
                       'direction': 1 if rates[begin] > 0 else -1})
    counts = [d['humps'] for d in detail]
    duration = (times[-1] - times[0]) if len(times) > 1 else 0.
    return {'moves': len(detail), 'unimodal_pct': 100. * counts.count(1) / len(counts) if counts else None,
            'humps_per_move': sum(counts) / float(len(counts)) if counts else None,
            'extra_humps': sum(c - 1 for c in counts), 'max_humps': max(counts) if counts else None,
            'reversals_per_s': _reversals(detail) / duration if duration > 0 else None,
            'worst': sorted(detail, key=lambda d: (-d['humps'], -d['peak_deg_s']))[:5]}


def _reversals(detail):
    """Moves that start in the opposite direction within 0.3 s of the previous one ending."""
    count = 0
    for a, b in zip(detail, detail[1:]):
        if a['direction'] != b['direction'] and b['start_s'] - a['end_s'] < .3:
            count += 1
    return count


def grid_between(start, end, step=GRID_S):
    count = int((end - start) / step)
    return [start + i * step for i in range(count + 1)]


def read_commands(path):
    """[(ack time s, angle rad, rate rad/s)] of the acknowledged TARGET lines in a .commands.jsonl log."""
    result = []
    path = Path(path)
    if not path.exists():
        return result
    with path.open() as handle:
        for line in handle:
            try:
                entry = json.loads(line)
                parts = entry['line'].split()
                if parts[0] != 'TARGET' or not _finite(entry.get('ack')):
                    continue
                angle = float(parts[2])
                rate = float(parts[3]) if len(parts) > 3 else 0.
            except (ValueError, KeyError, IndexError, AttributeError):
                continue
            result.append((entry['ack'], angle, rate))
    result.sort()
    return result


def commanded_rate(commands, times):
    """Set-point rate (deg/s) the board extrapolates at each time: the newest line's rate for <=100 ms, then 0."""
    starts = [c[0] for c in commands]
    out = []
    for t in times:
        i = bisect.bisect_right(starts, t) - 1
        if i < 0:
            out.append(float('nan'))
            continue
        age = t - commands[i][0]
        out.append(commands[i][2] * DEG if age < FIRMWARE_EXTRAPOLATE_S else 0.)
    return out


def read_motor(path):
    rows = []
    path = Path(path)
    if not path.exists():
        return rows
    with path.open() as handle:
        for line in handle:
            try:
                m = json.loads(line)
                rows.append((float(m['t']), float(m['position_rad']), float(m['rate_rad_s'])))
            except (ValueError, KeyError, TypeError):
                continue
    rows.sort()
    return rows


def motor_rate(motor, times, smooth_s=MOTOR_SMOOTH_S, max_gap_s=.1):
    """STM32 rate (deg/s) at each time: interpolated, then a centred moving average over smooth_s; NaN in gaps."""
    stamps = [m[0] for m in motor]
    raw = []
    for t in times:
        i = bisect.bisect_right(stamps, t)
        if i == 0 or i == len(stamps) or stamps[i] - stamps[i - 1] > max_gap_s:
            raw.append(float('nan'))
            continue
        (t0, _, r0), (t1, _, r1) = motor[i - 1], motor[i]
        raw.append((r0 + (t - t0) / (t1 - t0) * (r1 - r0)) * DEG)
    if len(times) < 2:
        return raw
    half = max(0, int(round(smooth_s / (times[1] - times[0]) / 2.)))
    out = []
    for i in range(len(raw)):
        window = raw[max(0, i - half):i + half + 1]
        out.append(sum(window) / len(window) if all(_finite(v) for v in window) else float('nan'))
    return out


def run_smoothness(records):
    """{'commanded': analysis or None, 'motor': analysis or None} of one live run."""
    commands = read_commands(str(records) + '.commands.jsonl')
    motor = read_motor(str(records) + '.motor.jsonl')
    result = {'commanded': None, 'motor': None, 't0': motor[0][0] if motor else (commands[0][0] if commands else 0.)}
    if commands:
        times = grid_between(commands[0][0], commands[-1][0] + FIRMWARE_EXTRAPOLATE_S)
        result['commanded'] = analyse(times, commanded_rate(commands, times))
    if len(motor) > 10:
        times = grid_between(motor[0][0], motor[-1][0])
        result['motor'] = analyse(times, motor_rate(motor, times))
    return result


def format_line(label, result):
    if not result or not result['moves']:
        return '{}: no moves'.format(label)
    return '{}: {} moves, {:.0f}% with one velocity hump, {:.2f} humps per move (worst {}), {:.2f} reversals/s'.format(
        label, result['moves'], result['unimodal_pct'], result['humps_per_move'], result['max_humps'],
        result['reversals_per_s'] or 0.)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('records', type=Path, nargs='+')
    args = parser.parse_args(argv)
    for records in args.records:
        result = run_smoothness(records)
        print(records.name)
        for key in ('commanded', 'motor'):
            print('  ' + format_line(key, result[key]))
            for move in (result[key] or {}).get('worst') or []:
                if move['humps'] > 1:  # times as in pan_figure.py: seconds after the first motor sample
                    print('    {:.2f}-{:.2f} s: {} humps, peak {:.0f} deg/s'.format(
                        move['start_s'] - result['t0'], move['end_s'] - result['t0'], move['humps'], move['peak_deg_s']))
    return 0


if __name__ == '__main__':
    main()
