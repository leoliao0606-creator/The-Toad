"""Figure of one live run: commanded and actual pan acceleration, with angle and velocity for context.

    python3 pan_figure.py results/gh5-live-<time>.jsonl            # writes <records>.accel.png
    python3 pan_figure.py RECORDS --window-ms 60 --from-s 40 --to-s 55

realtime.py calls save() at the end of every run that has a motor log (TOAD_PAN_FIGURE=off skips it).

Commanded: the set point the board was given. With <records>.commands.jsonl (every acknowledged
TARGET line, written since 2026-11-16) each line holds from its OK, its rate extrapolated for at most
100 ms as the board does: exact for every set-point mode, including setpoint_mode smooth, whose
generator the sender samples between frames. Older records: each submitted ramp (setpoint_mode ramp)
holds 'rate' from t0 to t1, then 'follow_rate' until 'until', then stays put (the link re-sends it
every 40 ms); a hold_on_loss line is a set point with rate 0. Actual: the STM32's position and rate
from the .motor.jsonl poll (50 Hz by default).

The title counts velocity humps per move (pan_smoothness.py) for the commanded and the motor velocity:
a smooth correction has one.

Both velocities are sampled on one uniform grid and differentiated with the same filter: the slope
of a least-squares line over a centred window (--window-ms, default 100 ms). The commanded rate
steps at every frame, so its raw derivative is a train of impulses; the window turns each step into
a pulse of height step/window, which is what a motor with a finite bandwidth could follow. The same
window on the measured rate removes the encoder and poll noise, so the two curves are comparable.
A longer window shows the trend, a shorter one the frame-to-frame jitter.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

try:
    from pan_smoothness import analyse as _smoothness, read_commands  # realtime.py runs next to it
except ImportError:  # loaded by path from elsewhere (tests, the laptop)
    import importlib.util as _util
    _spec = _util.spec_from_file_location('pan_smoothness', str(Path(__file__).with_name('pan_smoothness.py')))
    _module = _util.module_from_spec(_spec)
    _spec.loader.exec_module(_module)
    _smoothness, read_commands = _module.analyse, _module.read_commands

FIRMWARE_EXTRAPOLATE_S = .1  # the board extrapolates a TARGET rate for at most 100 ms
GRID_S = .005          # common sample period of both signals
WINDOW_S = .10         # derivative window (centred least-squares slope)
MAX_MOTOR_GAP_S = .1   # motor samples further apart than this leave a gap instead of a line
CONTEXT_DEG = math.degrees(1.)


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def read_run(records):
    """Commanded segments, ball angles, lost spans and settings of a realtime record.

    segments: [(start_s, ramp dict or None, angle_rad)] in submission order; ramp None is a fixed set point.
    """
    segments, ball, lost, settings = [], [], [], {}
    lost_start = now_s = None
    with Path(records).open() as handle:
        for line in handle:
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if row.get('type') == 'summary':
                continue
            if 'capture_monotonic_s' not in row:
                settings = row.get('command_options') or settings
                continue
            decision = row.get('gimbal')
            if not decision:
                continue
            age_ms = row.get('host_frame_age_ms')
            now_s = row['capture_monotonic_s'] + (age_ms / 1000. if _finite(age_ms) else 0.)
            position = decision.get(decision.get('active_path') or 'position') or {}
            if decision.get('submitted') and position.get('command'):
                ramp = position.get('ramp')
                if ramp is not None:
                    segments.append((ramp['t0'], ramp, ramp['angle']))
                elif _finite(position.get('angle_rad')):
                    segments.append((now_s, None, position['angle_rad']))
            if decision.get('usable'):
                angle = (decision.get('target') or {}).get('raw_angle_rad')
                if _finite(angle):
                    ball.append((row['capture_monotonic_s'], angle))
                if lost_start is not None:
                    lost.append((lost_start, now_s))
                    lost_start = None
            elif lost_start is None and decision.get('reason') not in ('stale_frame',):
                lost_start = now_s
    if lost_start is not None and ball:
        lost.append((lost_start, now_s))
    return segments, ball, lost, settings


def read_motor(path):
    """(t, position_rad, rate_rad_s) arrays of a .motor.jsonl poll log, or None."""
    rows = []
    if not Path(path).exists():
        return None
    with open(path) as handle:
        for line in handle:
            try:
                sample = json.loads(line)
                rows.append((float(sample['t']), float(sample['position_rad']), float(sample.get('rate_rad_s', 'nan'))))
            except (ValueError, KeyError, TypeError):
                continue
    if len(rows) < 2:
        return None
    data = np.array(sorted(rows))
    return data[:, 0], data[:, 1], data[:, 2]


def commanded_on(grid, segments):
    """Set point and set-point rate (rad, rad/s) at each grid time; NaN before the first command."""
    angle = np.full(grid.shape, np.nan)
    rate = np.full(grid.shape, np.nan)
    if not segments:
        return angle, rate
    starts = np.array([s[0] for s in segments])
    index = np.searchsorted(starts, grid, side='right') - 1
    for i in np.unique(index[index >= 0]):
        at = index == i
        t = grid[at]
        _, ramp, fixed = segments[i]
        if ramp is None:
            angle[at], rate[at] = fixed, 0.
            continue
        if 'line_rate' in ramp:  # an acknowledged TARGET line: the board extrapolates its rate <=100 ms
            age = t - segments[i][0]
            angle[at] = fixed + ramp['line_rate'] * np.minimum(age, FIRMWARE_EXTRAPOLATE_S)
            rate[at] = np.where(age < FIRMWARE_EXTRAPOLATE_S, ramp['line_rate'], 0.)
            continue
        t1 = ramp.get('t1', ramp['until'])
        follow = ramp.get('follow_rate', 0.)
        clipped = np.minimum(t, ramp['until'])
        a = ramp['angle'] + ramp['rate'] * (np.minimum(clipped, t1) - ramp['t0']) + follow * np.maximum(0., clipped - t1)
        limit = ramp.get('limit', math.inf)
        r = np.where(t < t1, ramp['rate'], np.where(t < ramp['until'], follow, 0.))
        r = np.where(np.abs(a) >= limit, 0., r)
        angle[at], rate[at] = np.clip(a, -limit, limit), r
    return angle, rate


def resample(grid, times, values, max_gap_s=MAX_MOTOR_GAP_S):
    """Linear interpolation onto grid; NaN outside the samples and across gaps longer than max_gap_s."""
    result = np.interp(grid, times, values, left=np.nan, right=np.nan)
    after = np.searchsorted(times, grid, side='right')
    inside = (after > 0) & (after < len(times))
    gap = np.ones(grid.shape, dtype=bool)
    gap[inside] = (times[after[inside]] - times[after[inside] - 1]) > max_gap_s
    result[gap] = np.nan
    return result


def derivative(values, dt, window_s=WINDOW_S):
    """Centred least-squares slope over window_s (an odd number of samples); NaN where the window has a NaN."""
    half = max(1, int(round(window_s / dt / 2.)))
    k = np.arange(-half, half + 1, dtype=float)
    kernel = k[::-1] / (dt * np.sum(k * k))  # np.convolve flips the kernel
    out = np.convolve(values, kernel, mode='same')
    out[:half], out[-half:] = np.nan, np.nan
    return out


def _stats(values):
    finite = values[np.isfinite(values)]
    if not finite.size:
        return None
    return {'rms': float(np.sqrt(np.mean(finite ** 2))), 'p99_abs': float(np.percentile(np.abs(finite), 99)),
            'max_abs': float(np.max(np.abs(finite)))}


def compute(records, window_s=WINDOW_S, velocity_source='firmware', grid_s=GRID_S, span=None):
    """Signals on a common grid (degrees) plus summary statistics; None when there is no motor log."""
    motor = read_motor(str(records) + '.motor.jsonl')
    if motor is None:
        return None
    segments, ball, lost, settings = read_run(records)
    commands = read_commands(str(records) + '.commands.jsonl')
    source = 'planner ramps'
    if commands:  # what the board was actually given, refreshes included
        segments = [(ack, {'line_rate': rate}, angle) for ack, angle, rate in commands]
        source = 'acknowledged TARGET lines'
    mt, mpos, mrate = motor
    start, end = mt[0], mt[-1]
    if span is not None:
        if span[0] is not None:
            start = mt[0] + max(0., span[0])
        if span[1] is not None:
            end = min(end, mt[0] + span[1])
        if end - start < 1.:
            raise ValueError('The chosen span has less than 1 s of motor samples')
    grid = np.arange(start, end, grid_s)
    cmd_angle, cmd_rate = commanded_on(grid, segments)
    cmd_angle[grid > mt[-1]] = np.nan  # ESTOP at the end of the run
    cmd_rate[np.isnan(cmd_angle)] = np.nan
    act_angle = resample(grid, mt, mpos)
    if velocity_source == 'position' or not np.isfinite(mrate).any():
        act_rate = derivative(act_angle, grid_s, window_s)
    else:
        act_rate = resample(grid, mt, mrate)
    cmd_acc = derivative(cmd_rate, grid_s, window_s)
    act_acc = derivative(act_rate, grid_s, window_s)
    deg = math.degrees(1.)
    result = {
        't': grid - mt[0], 't0': mt[0],
        'cmd_angle': cmd_angle * deg, 'cmd_rate': cmd_rate * deg, 'cmd_acc': cmd_acc * deg,
        'act_angle': act_angle * deg, 'act_rate': act_rate * deg, 'act_acc': act_acc * deg,
        'ball': [(t - mt[0], a * deg) for t, a in ball if start <= t <= end],
        'lost': [(a - mt[0], b - mt[0]) for a, b in lost if b >= start and a <= end],
        'settings': settings, 'window_s': window_s, 'velocity_source': velocity_source,
        'commands': len(segments), 'commanded_source': source,
    }
    result['summary'] = summarize(result, grid_s)
    return result


def best_lag(commanded, actual, grid_s, max_lag_s=.3):
    """(lag s, correlation) at which the actual signal best matches the commanded one shifted later."""
    best = (None, None)
    for shift in range(0, int(round(max_lag_s / grid_s)) + 1):
        c = commanded[:len(commanded) - shift] if shift else commanded
        a = actual[shift:]
        both = np.isfinite(c) & np.isfinite(a)
        if both.sum() < 50 or np.std(c[both]) == 0 or np.std(a[both]) == 0:
            continue
        r = float(np.corrcoef(c[both], a[both])[0, 1])
        if best[1] is None or r > best[1]:
            best = (shift * grid_s, r)
    return best


def summarize(data, grid_s):
    both = np.isfinite(data['cmd_acc']) & np.isfinite(data['act_acc'])
    lag_s, r = best_lag(data['cmd_acc'], data['act_acc'], grid_s)
    humps = {}
    for key, values in (('commanded', data['cmd_rate']), ('motor', _smoothed(data['act_rate'], grid_s))):
        step = max(1, int(round(.01 / grid_s)))  # pan_smoothness works on a 10 ms grid
        found = _smoothness(list(data['t'][::step]), [float(v) for v in values[::step]])
        humps[key] = {k: found[k] for k in ('moves', 'unimodal_pct', 'humps_per_move', 'max_humps', 'reversals_per_s')}
    return {'window_ms': data['window_s'] * 1000., 'velocity_source': data['velocity_source'],
            'commanded_segments': data['commands'], 'commanded_source': data.get('commanded_source'),
            'commanded_deg_s2': _stats(data['cmd_acc'][both]), 'actual_deg_s2': _stats(data['act_acc'][both]),
            'actual_lag_ms': None if lag_s is None else lag_s * 1000., 'correlation_at_lag': r,
            'velocity_humps': humps}


def _smoothed(values, grid_s, window_s=.05):
    """Centred moving average (pan_smoothness.MOTOR_SMOOTH_S) of the motor rate against encoder noise."""
    n = max(1, int(round(window_s / grid_s)) | 1)
    out = np.convolve(np.nan_to_num(values), np.ones(n) / n, mode='same')
    bad = np.convolve(np.isnan(values).astype(float), np.ones(n), mode='same') > 0
    out[bad] = np.nan
    return out


def _title(path, data):
    s = data['settings'] or {}
    keys = (('pan_correction_gain', 'gain'), ('pan_correction_deadband_deg', 'dead zone'),
            ('pan_kalman_stop_sigma', 'stop cut'), ('track_between', 'track between'), ('gpu_preprocess', 'gpu letterbox'))
    parts = ['{} {}'.format(label, s[k]) for k, label in keys if k in s and s[k] not in (None, False)]
    if s.get('pan_setpoint_mode') == 'smooth':
        parts = [part for part in parts if not part.startswith(('gain ', 'dead zone '))]
        parts.insert(0, 'smooth set point, response {:g} ms'.format(s.get('pan_smooth_response_ms') or 0))
        if s.get('pan_smooth_response_schedule'):
            parts[0] = 'smooth set point, response sweep {} ms every {:g} s'.format(
                s['pan_smooth_response_schedule'], s.get('pan_gain_step_s') or 20)
    elif s.get('pan_gain_schedule'):
        parts[:1] = ['gain sweep {} every {:g} s'.format(s['pan_gain_schedule'], s.get('pan_gain_step_s') or 20)]
    return '{}\n{}'.format(Path(path).name, ', '.join(parts)) if parts else Path(path).name


def zoom_windows(data, count, length_s):
    """Start times of up to count non-overlapping windows with the most commanded acceleration, in time order."""
    t, acc = data['t'], np.nan_to_num(data['cmd_acc'])
    if count <= 0 or len(t) < 2 or t[-1] - t[0] < 2 * length_s:
        return []
    dt = t[1] - t[0]
    n = max(1, int(round(length_s / dt)))
    energy = np.convolve(acc ** 2, np.ones(n), mode='valid')  # energy[i]: window starting at t[i]
    chosen = []
    for i in np.argsort(energy)[::-1]:
        if energy[i] <= 0 or len(chosen) == count:
            break
        if all(abs(int(i) - j) >= n for j in chosen):
            chosen.append(int(i))
    return sorted(t[i] for i in chosen)


def _decorate(ax, data, start=None, end=None):
    for a, b in data['lost']:
        if (start is None or b >= start) and (end is None or a <= end):
            ax.axvspan(a, max(b, a + .02), color='0.88', lw=0, zorder=0)
    ax.grid(True, color='0.9', lw=.6)
    ax.axhline(0, color='0.6', lw=.6, zorder=1)


def _acc_limits(ax, *series):
    finite = np.concatenate([v[np.isfinite(v)] for v in series])
    if finite.size:  # rare restart spikes would flatten the rest
        bound = 1.15 * np.percentile(np.abs(finite), 99.8)
        if bound > 0:
            ax.set_ylim(-bound, bound)


def plot(records, data, output, zooms=3, zoom_s=4.):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import gridspec

    t = data['t']
    starts = zoom_windows(data, zooms, zoom_s)
    columns = max(1, len(starts))
    rows = 5 if starts else 2
    fig = plt.figure(figsize=(15, 14.5 if starts else 7.5))
    grid = gridspec.GridSpec(rows, columns, height_ratios=[1, 1.3, 1, 1, 1.3][:rows], hspace=.45, wspace=.18)
    labels = 'ABCDEFGH'
    ax_a = fig.add_subplot(grid[0, :])
    ax_acc = fig.add_subplot(grid[1, :], sharex=ax_a)
    for ax in (ax_a, ax_acc):
        _decorate(ax, data)
    if data['ball']:
        bt, ba = zip(*data['ball'])
        ax_a.plot(bt, ba, '.', color='C2', ms=2, alpha=.5, label='ball (each frame)')
    ax_a.plot(t, data['cmd_angle'], color='C0', lw=1, label='commanded set point')
    ax_a.plot(t, data['act_angle'], color='C3', lw=1, label='motor')
    ax_a.set_ylabel('angle (deg)')
    ax_acc.plot(t, data['cmd_acc'], color='C0', lw=.6, label='commanded')
    ax_acc.plot(t, data['act_acc'], color='C3', lw=.6, alpha=.8, label='actual')
    ax_acc.set_ylabel('acceleration (deg/s$^2$)')
    ax_acc.set_xlabel('time since the first motor sample (s)')
    for label in ax_a.get_xticklabels():
        label.set_visible(False)
    ax_acc.set_xlim(t[0], t[-1])
    _acc_limits(ax_acc, data['cmd_acc'], data['act_acc'])
    s, c, a = data['summary'], data['summary']['commanded_deg_s2'] or {}, data['summary']['actual_deg_s2'] or {}
    nan = float('nan')
    note = 'whole run, slope over {:.0f} ms | rms commanded {:.0f}, actual {:.0f} deg/s$^2$ | p99 |a| {:.0f} / {:.0f}'.format(
        s['window_ms'], c.get('rms', nan), a.get('rms', nan), c.get('p99_abs', nan), a.get('p99_abs', nan))
    if s['actual_lag_ms'] is not None:
        note += ' | actual best matches commanded {:.0f} ms later (r {:.2f})'.format(s['actual_lag_ms'], s['correlation_at_lag'])
    humps = s.get('velocity_humps') or {}
    hump_text = []
    for key in ('commanded', 'motor'):
        h = humps.get(key) or {}
        if h.get('moves'):
            hump_text.append('{} {:.0f}% ({:.2f}/move)'.format(key, h['unimodal_pct'], h['humps_per_move']))
    if hump_text:
        note += '\nmoves with one velocity hump: ' + ', '.join(hump_text)
    ax_acc.set_title(note, fontsize=9, loc='left')
    ax_a.set_title(_title(records, data) + ('   (grey: ball not found)' if data['lost'] else ''), fontsize=10, loc='left')
    for ax in (ax_a, ax_acc):
        ax.legend(loc='upper right', fontsize=8, ncol=3, framealpha=.85)
    for k, start in enumerate(starts):
        end = start + zoom_s
        for ax in (ax_a, ax_acc):
            ax.axvspan(start, end, color='C1', alpha=.12, lw=0, zorder=0)
        ax_a.annotate(labels[k], (start + zoom_s / 2., 1.), xycoords=('data', 'axes fraction'), ha='center',
                      va='bottom', fontsize=10, color='C1', fontweight='bold')
        inside = (t >= start) & (t <= end)
        zt = t[inside]
        za = fig.add_subplot(grid[2, k])
        zv = fig.add_subplot(grid[3, k], sharex=za)
        zc = fig.add_subplot(grid[4, k], sharex=za)
        for ax in (za, zv, zc):
            _decorate(ax, data, start, end)
        if data['ball']:
            pts = [(bt_, ba_) for bt_, ba_ in data['ball'] if start <= bt_ <= end]
            if pts:
                za.plot(*zip(*pts), marker='.', ls='', color='C2', ms=4, alpha=.7)
        za.plot(zt, data['cmd_angle'][inside], color='C0', lw=1)
        za.plot(zt, data['act_angle'][inside], color='C3', lw=1)
        zv.step(zt, data['cmd_rate'][inside], where='post', color='C0', lw=.8)
        zv.plot(zt, data['act_rate'][inside], color='C3', lw=.8)
        zc.plot(zt, data['cmd_acc'][inside], color='C0', lw=.9)
        zc.plot(zt, data['act_acc'][inside], color='C3', lw=.9)
        _acc_limits(zc, data['cmd_acc'][inside], data['act_acc'][inside])
        za.set_title('{}: {:.1f}-{:.1f} s'.format(labels[k], start, end), fontsize=10, loc='left', color='C1')
        zc.set_xlim(start, end)
        zc.set_xlabel('time (s)')
        if k == 0:
            za.set_ylabel('angle (deg)')
            zv.set_ylabel('velocity (deg/s)')
            zc.set_ylabel('accel (deg/s$^2$)')
    if starts:
        fig.text(.06, .008, 'A-{}: the {}-s windows with the most commanded acceleration; velocity: commanded = '
                  'set-point rate (steps at each TARGET line), actual = {}'.format(
                      labels[len(starts) - 1], '{:g}'.format(zoom_s),
                      'STM32 rate' if data['velocity_source'] == 'firmware' else 'slope of the polled position'),
                 fontsize=8, color='0.35', va='bottom')
    fig.subplots_adjust(left=.06, right=.99, top=.95, bottom=.05)
    fig.savefig(str(output), dpi=100)
    plt.close(fig)
    return output


def save(records, window_s=WINDOW_S, velocity_source='firmware', output=None, span=None, zooms=3, zoom_s=4.):
    """Write <records>.accel.png (and its numbers to <records>.accel.json); returns the PNG path or None."""
    try:
        import matplotlib  # noqa: F401  (checked before the heavier work)
    except ImportError:
        print('Acceleration figure skipped: matplotlib is not installed', flush=True)
        return None
    data = compute(records, window_s, velocity_source, span=span)
    if data is None:
        return None
    output = Path(output) if output else Path(str(records) + '.accel.png')
    plot(records, data, output, zooms, zoom_s)
    if output.suffix == '.png':
        output.with_suffix('.json').write_text(json.dumps(data['summary'], indent=2) + '\n')
    return output


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('records', type=Path, nargs='+', help='realtime.py JSONL records (with .motor.jsonl beside them)')
    parser.add_argument('--window-ms', type=float, default=WINDOW_S * 1000., help='derivative window (default 100)')
    parser.add_argument('--velocity', choices=('firmware', 'position'), default='firmware',
                        help='actual velocity: the STM32 rate, or the slope of the polled position')
    parser.add_argument('--from-s', type=float, help='start, seconds after the first motor sample')
    parser.add_argument('--to-s', type=float, help='end, seconds after the first motor sample')
    parser.add_argument('--zooms', type=int, default=3, help='zoomed windows with the most commanded acceleration (0: none)')
    parser.add_argument('--zoom-s', type=float, default=4., help='length of each zoomed window')
    parser.add_argument('--output', type=Path, help='output image (one record only)')
    args = parser.parse_args(argv)
    if args.output and len(args.records) > 1:
        parser.error('--output takes one record')
    span = None if args.from_s is None and args.to_s is None else (args.from_s, args.to_s)
    for records in args.records:
        if records.name.endswith(('.motor.jsonl', '.commands.jsonl', '.metrics.json')):
            continue
        result = save(records, args.window_ms / 1000., args.velocity, args.output, span, args.zooms, args.zoom_s)
        print('{}: {}'.format(records, result or 'no motor log, skipped'))


if __name__ == '__main__':
    main()
