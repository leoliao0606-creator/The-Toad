"""Tracking quality of a live pan run: a status line while it runs, a report when it ends.

realtime.py feeds every finished row to LiveStatus (one line per --status-interval-s) and to
RunMetrics; when the run ends, also after Ctrl+C, it prints the report and saves it as
<records>.metrics.json. The same report works offline on any saved record (Python 3.6 or later):

    python3 pan_metrics.py results/gh5-live-....jsonl          # full report for one run
    python3 pan_metrics.py results/gh5-live-*.jsonl            # one comparison row per run
    python3 pan_metrics.py --save results/gh5-live-....jsonl   # also write <records>.metrics.json

The report ends with the velocity humps per move of the commanded set point and of the motor (pan_smoothness.py:
a smooth correction has one) and the latency of every stage, exposure to motor (pipeline_latency.py).

Off-centre angle: the ball's angle from the image centre at exposure, sign * bearing_scale * bearing
(what the camera shows, in the planner's calibration). On target: the share of fresh frames, from the
first fresh frame on, in which the ball was found and within 2 deg of centre; frames without a usable
ball count as off target. The ball counts as still below 5 deg/s (base-frame Kalman rate).
"""
import argparse
import bisect
from collections import Counter
import importlib.util
import json
import math
from pathlib import Path

ON_TARGET_DEG = 2.
STILL_DEG_S = 5.
LOSS_S = .5
RECENTRE_FROM_DEG, RECENTRE_TO_DEG, RECENTRE_FRAMES = 3., 1., 3
REVERSAL_DEG = .15
SETTINGS = ('size', 'engine', 'tracker_config', 'threshold', 'pipeline_inference', 'pan_capture_time',
            'pan_capture_lead_ms', 'pan_lead_detect', 'pan_bearing_scale', 'pan_correction_gain',
            'pan_correction_deadband_deg', 'pan_correction_deadband_gain', 'pan_kalman_min_updates',
            'pan_kalman_stop_sigma', 'pan_ramp_hold_on_loss', 'pan_ramp_hold_ms', 'pan_kalman_tau_ms',
            'pan_kalman_sigma_deg', 'pan_kalman_accel', 'pan_max_step_deg', 'pan_max_rate_deg_s',
            'motor_pos_p', 'motor_vel_p', 'motor_vel_i', 'motor_poll_hz', 'pan_setpoint_mode', 'pan_smooth_response_ms',
            'pan_smooth_response_schedule', 'pan_smooth_predict', 'pan_smooth_lead', 'pan_smooth_play_deg',
            'pan_gain_schedule')


def _sibling(name):
    spec = importlib.util.spec_from_file_location(name, str(Path(__file__).with_name(name + '.py')))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bridge = _sibling('gimbal_bridge')
latency = _sibling('pipeline_latency')
smoothness = _sibling('pan_smoothness')


def _finite(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def _deg(value, places=1, signed=True):
    if not _finite(value):
        return '-'
    return ('{:+.%df}' % places if signed else '{:.%df}' % places).format(math.degrees(value)) + 'deg'


def _quantile(values, q):
    ordered = sorted(values)
    if not ordered:
        return None
    position = q * (len(ordered) - 1)
    low = int(math.floor(position))
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (position - low)


def _rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else None


def _pct(part, whole):
    return 100. * part / whole if whole else None


def frame_sample(row):
    """Compact values of one realtime row, or None for metadata and summary lines."""
    if 'sequence' not in row or not _finite(row.get('capture_monotonic_s')):
        return None
    decision = row.get('gimbal') or {}
    ball = dict(decision.get('ball') or bridge.ball_info(row))
    source = row.get('observation_source') or 'detector'
    if source == 'tracker':
        # --track-between: no detector ran on this frame; the selected confidence is a copy of the last
        # detection's, so it would count one detector score once per tracked frame.
        ball['confidence'] = ball['best_score'] = None
    sample = {'t': row['capture_monotonic_s'], 'fresh': row.get('fresh') is not False, 'source': source,
              'confidence': ball.get('confidence'), 'best': ball.get('best_score'), 'threshold': ball.get('threshold'),
              'rate_hz': row.get('result_rate_hz'), 'age_ms': row.get('host_frame_age_ms'),
              'planner': bool(decision), 'lead': decision.get('lead'), 'events': []}
    if not decision:  # --gimbal off: detection only
        angular = row.get('angular_motion') or {}
        sample.update(usable=angular.get('status') == 'available', reason=angular.get('reason') or row.get('state'),
                      offset=angular.get('bearing_yaw_rad_filtered'))
        return sample
    sample.update(usable=bool(decision.get('usable')), reason=decision.get('reason'))
    active = decision.get(decision.get('active_path')) or {}
    if not sample['usable']:
        sample['motor'] = (decision.get('motor') or {}).get('position_rad')
        if active.get('reason') == 'hold_on_loss':
            sample['events'].append('hold on loss')
        return sample
    target, feedback, values = decision['target'], decision['feedback'], decision['input']
    offset = ball.get('offset_rad')
    if not _finite(offset):  # records before 2026-11-14: the planner's own (deadbanded) bearing
        offset = target['raw_angle_rad'] - feedback['capture_position_rad']
    kalman = target.get('kalman') or {}
    if kalman.get('reset') not in (None, 'start'):
        sample['events'].append('filter restart')
    if kalman.get('stop_cut'):
        sample['events'].append('stop cut')
    sample['events'].extend('clamp ' + name for name in active.get('clamped') or () if name != 'restart')
    if 'restart' in (active.get('clamped') or ()):
        sample['events'].append('ramp restart')
    sample.update(offset=offset, ball=target['smooth_angle_rad'], ball_rate=target['smooth_rate_rad_s'],
                  motor=feedback['now_position_rad'], setpoint=active.get('angle_rad'),
                  ref_t=values['capture_monotonic_s'])
    return sample


def _lead_text(lead):
    if not lead or not _finite(lead.get('used_ms')):
        return ''
    text = 'lead {:.0f}ms {}'.format(lead['used_ms'], lead.get('source', ''))
    if lead.get('detect') in (None, 'off'):
        return text
    if lead.get('source') != 'detected':
        if lead.get('clear') and _finite(lead.get('estimate_ms')):
            text += ' (detected {:.0f}ms, not applied)'.format(lead['estimate_ms'])
        else:
            text += ' (detecting {:.0f}%)'.format(100. * (lead.get('progress') or 0.))
    return text


class LiveStatus(object):
    """One summary line per interval: ball, error, angles, lead, events and frame rate."""

    def __init__(self, interval_s=1.):
        self.interval_s = float(interval_s)
        self.window, self.start, self.last = [], None, None

    def add(self, sample, now_s):
        """Add a frame; returns a line to print once per interval, else None."""
        if sample is None:
            return None
        if self.start is None:
            self.start = self.last = now_s
        self.window.append(sample)
        if now_s - self.last < self.interval_s:
            return None
        line = self.line(now_s)
        self.window, self.last = [], now_s
        return line

    def line(self, now_s):
        window = self.window
        fresh = [s for s in window if s['fresh']]
        usable = [s for s in window if s['usable']]
        last = window[-1]
        found = _pct(len(usable), len(fresh)) or 0.
        parts = []
        if usable:
            latest = usable[-1]
            confidences = [s['confidence'] for s in usable if _finite(s['confidence'])]
            offsets = [s['offset'] for s in usable if _finite(s.get('offset'))]
            parts.append('ball found {:.0f}% conf {}'.format(
                found, '{:.2f}'.format(_quantile(confidences, .5)) if confidences else '-'))
            parts.append('off-centre {} (rms {})'.format(_deg(latest.get('offset')), _deg(_rms(offsets), signed=False)))
            if 'ball' in latest:
                parts.append('ball at {} moving {:+.1f}deg/s'.format(_deg(latest['ball']), math.degrees(latest['ball_rate'])))
                parts.append('set {} motor {} error {}'.format(_deg(latest.get('setpoint')), _deg(latest['motor']),
                                                               _deg(latest['ball'] - latest['motor'])))
        else:
            best = [s['best'] for s in window if _finite(s['best'])]
            threshold = last.get('threshold')
            seen = 'no detection'
            if best:
                seen = 'best {:.2f}'.format(max(best)) + (' < {:.2f}'.format(threshold) if _finite(threshold)
                                                         and max(best) < threshold else '')
            reasons = Counter(s['reason'] for s in window if not s['usable']).most_common(1)
            parts.append('ball LOST ({}{})'.format(seen, ', ' + reasons[0][0] if reasons else ''))
            if _finite(last.get('motor')):
                parts.append('motor ' + _deg(last['motor']))
        lead = _lead_text(last.get('lead'))
        if lead:
            parts.append(lead)
        events = Counter(event for s in window for event in s['events'])
        if events:
            parts.append(', '.join('{} {}'.format(count, name) for name, count in sorted(events.items())))
        ages = [s['age_ms'] for s in window if _finite(s['age_ms'])]
        rate = last.get('rate_hz')
        parts.append('{} frames/s{}'.format('{:.1f}'.format(rate) if _finite(rate) else '-',
                                            ', age {:.0f}ms'.format(_quantile(ages, .5)) if ages else ''))
        return '[{:6.1f}s] {}'.format(now_s - self.start, ' | '.join(parts))


def _interpolator(motor):
    times = [m[0] for m in motor]
    positions = [m[1] for m in motor]

    def at(t):
        index = bisect.bisect_left(times, t)
        if index <= 0 or index >= len(times) or times[index] - times[index - 1] > .25:
            return float('nan')
        t0, t1 = times[index - 1], times[index]
        return positions[index - 1] + (positions[index] - positions[index - 1]) * (t - t0) / (t1 - t0)
    return at


def count_reversals(angles, hysteresis):
    """Direction changes of a sampled angle that move back by at least hysteresis from the last extreme."""
    count, direction, extreme = 0, 0, angles[0]
    for angle in angles[1:]:
        if direction == 0:
            if abs(angle - extreme) >= hysteresis:
                direction, extreme = (1 if angle > extreme else -1), angle
        elif (angle - extreme) * direction > 0:
            extreme = angle
        elif abs(angle - extreme) >= hysteresis:
            count, direction, extreme = count + 1, -direction, angle
    return count


def _steadiness(samples, motor):
    """Motor reversals per second and angle spread while a found ball is still (>= 1 s stretches)."""
    stretches, current = [], []
    for s in samples:
        still = s['usable'] and _finite(s.get('ball_rate')) and abs(math.degrees(s['ball_rate'])) < STILL_DEG_S
        if still and (not current or s['t'] - current[-1] <= .3):
            current.append(s['t'])
            continue
        if len(current) > 1 and current[-1] - current[0] >= 1.:
            stretches.append((current[0], current[-1]))
        current = [s['t']] if still else []
    if len(current) > 1 and current[-1] - current[0] >= 1.:
        stretches.append((current[0], current[-1]))
    if not stretches or not motor:
        return None
    times = [m[0] for m in motor]
    reversals, seconds, spreads = 0, 0., []
    for start, end in stretches:
        angles = [m[1] for m in motor[bisect.bisect_left(times, start):bisect.bisect_right(times, end)]]
        if len(angles) < 3:
            continue
        seconds += end - start
        mean = sum(angles) / len(angles)
        spreads.append(math.sqrt(sum((a - mean) ** 2 for a in angles) / len(angles)))
        reversals += count_reversals(angles, math.radians(REVERSAL_DEG))
    if not seconds:
        return None
    return {'still_seconds': seconds, 'reversals_per_s': reversals / seconds,
            'spread_deg': math.degrees(_quantile(spreads, .5))}


def _recentring(usable):
    """Times from more than RECENTRE_FROM_DEG off centre back to RECENTRE_TO_DEG for RECENTRE_FRAMES frames.

    An episode in which the ball is lost for over LOSS_S measures detection, not control: it counts as
    interrupted and is left out of the times."""
    durations, start, good, unresolved, interrupted, previous = [], None, [], 0, 0, None
    for s in usable:
        error = abs(math.degrees(s['offset']))
        if start is not None and s['t'] - previous > LOSS_S:
            start, interrupted = None, interrupted + 1
        previous = s['t']
        if start is None:
            if error > RECENTRE_FROM_DEG:
                start, good = s['t'], []
            continue
        if error <= RECENTRE_TO_DEG:
            good.append(s['t'])
            if len(good) >= RECENTRE_FRAMES:
                durations.append(good[0] - start)
                start = None
        else:
            good = []
    if start is not None:
        unresolved = 1
    return {'count': len(durations), 'median_s': _quantile(durations, .5), 'worst_s': max(durations) if durations else None,
            'unresolved': unresolved, 'interrupted_by_loss': interrupted}


def _lead_offline(usable, motor, fallback_ms):
    """Run the planner's LeadEstimator over the whole record (useful for records made without detection)."""
    if not motor or not _finite(fallback_ms):
        return None
    at = _interpolator(motor)
    estimator = bridge.LeadEstimator(fallback_ms / 1000.)
    previous = None
    for s in usable:
        if previous is not None and s['t'] - previous > .3:
            estimator.interrupt()
        previous = s['t']
        estimator.add(s['ref_t'], s['offset'], [at(t) for t in estimator.query_times(s['ref_t'])])
    estimator._estimate()
    if estimator.estimate_s is None:
        return None
    return {'estimate_ms': estimator.estimate_s * 1000., 'sharpness': estimator.sharpness, 'clear': estimator.clear,
            'progress': estimator.progress}


class RunMetrics(object):
    """Collects frame samples; summary() computes the tracking report."""

    def __init__(self, metadata=None, name=None):
        self.metadata, self.name, self.samples = metadata or {}, name, []

    def add(self, sample):
        if sample is not None:
            self.samples.append(sample)

    def summary(self, motor=None):
        """motor: [(host monotonic s, position rad)] from the .motor.jsonl log, or None."""
        samples = sorted(self.samples, key=lambda s: s['t'])
        first = next((i for i, s in enumerate(samples) if s['fresh']), None)
        options = self.metadata.get('command_options') or {}
        result = {'run': self.name, 'frames': len(samples),
                  'settings': dict((k, options.get(k)) for k in SETTINGS if k in options)}
        if first is None:
            result['error'] = 'no fresh frames'
            return result
        samples = samples[first:]
        fresh = [s for s in samples if s['fresh']]
        usable = [s for s in samples if s['usable'] and _finite(s.get('offset'))]
        errors = [abs(math.degrees(s['offset'])) for s in usable]
        duration = samples[-1]['t'] - samples[0]['t']
        rates = [s['rate_hz'] for s in samples if _finite(s['rate_hz'])]
        result.update(seconds=duration, fresh_frames=len(fresh), stale_frames=len(samples) - len(fresh),
                      results_per_s=_quantile(rates, .5), planner=any(s['planner'] for s in samples))
        on_target = sum(1 for e in errors if e <= ON_TARGET_DEG)
        result['on_target_pct'] = _pct(on_target, len(fresh))
        # detection
        found_times = [s['t'] for s in usable]
        gaps = [b - a for a, b in zip([samples[0]['t']] + found_times, found_times + [samples[-1]['t']])]
        losses = [g for g in gaps if g > LOSS_S]
        reasons = Counter(s['reason'] for s in fresh if not s['usable'])
        confidences = [s['confidence'] for s in usable if _finite(s['confidence'])]
        best = [s['best'] for s in fresh if _finite(s['best'])]  # frozen or stale frames show no real scene
        threshold = next((s['threshold'] for s in samples if _finite(s['threshold'])), options.get('threshold'))
        tracked = sum(1 for s in samples if s.get('source') == 'tracker')
        result['detection'] = {
            'tracker_frames_pct': _pct(tracked, len(samples)),
            'found_pct': _pct(len(usable), len(fresh)), 'median_confidence': _quantile(confidences, .5),
            'median_best_score': _quantile(best, .5), 'threshold': threshold,
            'below_threshold_pct': _pct(sum(1 for b in best if _finite(threshold) and b < threshold), len(best)),
            'losses': len(losses), 'longest_loss_s': max(losses) if losses else 0., 'lost_seconds': sum(losses),
            'reasons_pct': dict((name, _pct(count, len(fresh))) for name, count in reasons.most_common(4))}
        # centring
        if errors:
            result['centring'] = self._errors(errors)
            still = [abs(math.degrees(s['offset'])) for s in usable if abs(math.degrees(s['ball_rate'])) < STILL_DEG_S] \
                if all('ball_rate' in s for s in usable) else []
            moving = [s for s in usable if 'ball_rate' in s and abs(math.degrees(s['ball_rate'])) >= STILL_DEG_S]
            result['still'] = self._errors(still) if still else None
            if moving:
                part = self._errors([abs(math.degrees(s['offset'])) for s in moving])
                trailing = [math.degrees(s['offset']) * (1 if s['ball_rate'] > 0 else -1) for s in moving]
                fast = [s for s in moving if abs(math.degrees(s['ball_rate'])) >= 10.]
                lags = [1000. * s['offset'] * (1 if s['ball_rate'] > 0 else -1) / abs(s['ball_rate']) for s in fast]
                part.update(median_trailing_deg=_quantile(trailing, .5),
                            median_lag_ms=_quantile(lags, .5) if len(lags) >= 10 else None,
                            median_speed_deg_s=_quantile([abs(math.degrees(s['ball_rate'])) for s in moving], .5))
                result['moving'] = part
            else:
                result['moving'] = None
            if all('ball' in s for s in usable):
                result['recentring'] = _recentring(usable)
        # events
        events = Counter(e for s in samples for e in s['events'])
        result['events'] = dict(events)
        if motor:
            result['steadiness'] = _steadiness(samples, motor)
        # lead
        leads = [s['lead'] for s in samples if s.get('lead')]
        fallback = options.get('pan_capture_lead_ms')
        result['lead'] = {'configured_ms': fallback, 'final': leads[-1] if leads else None,
                          'offline': _lead_offline([s for s in usable if 'ref_t' in s], motor, fallback)
                          if usable and 'ref_t' in usable[0] else None}
        return result

    @staticmethod
    def _errors(errors):
        return {'n': len(errors), 'median_deg': _quantile(errors, .5), 'rms_deg': _rms(errors),
                'p90_deg': _quantile(errors, .9), 'max_deg': max(errors),
                'within_1_pct': _pct(sum(1 for e in errors if e <= 1.), len(errors)),
                'within_2_pct': _pct(sum(1 for e in errors if e <= 2.), len(errors)),
                'within_5_pct': _pct(sum(1 for e in errors if e <= 5.), len(errors))}


def _fmt(value, pattern='{:.1f}', missing='-'):
    return pattern.format(value) if _finite(value) else missing


def format_report(summary):
    lines = ['=== Tracking report{} ==='.format(': ' + summary['run'] if summary.get('run') else '')]
    if summary.get('error'):
        return '\n'.join(lines + [summary['error']])
    lines.append('{:.1f} s, {} frames, {} results/s{}'.format(
        summary['seconds'], summary['frames'], _fmt(summary['results_per_s']),
        ', {} stale frames'.format(summary['stale_frames']) if summary['stale_frames'] else ''))
    lines.append('ON TARGET (ball found and within {:.0f}deg of centre): {}% of the time'.format(
        ON_TARGET_DEG, _fmt(summary['on_target_pct'], '{:.0f}')))
    d = summary['detection']
    lines.append('Ball found in {}% of fresh frames; confidence median {} (all detections: median {}, {}% below the '
                 '{} threshold)'.format(_fmt(d['found_pct'], '{:.0f}'), _fmt(d['median_confidence'], '{:.2f}'),
                                        _fmt(d['median_best_score'], '{:.2f}'), _fmt(d['below_threshold_pct'], '{:.0f}'),
                                        _fmt(d['threshold'], '{:.2f}')))
    if d.get('tracker_frames_pct'):
        lines.append('  {:.0f}% of frames came from the tracker between detections; confidence and scores above are '
                     'from detector frames only'.format(d['tracker_frames_pct']))
    lines.append('  lost {} times for over {:.1f} s ({:.1f} s in total, longest {:.1f} s)'.format(
        d['losses'], LOSS_S, d['lost_seconds'], d['longest_loss_s']))
    if d['reasons_pct']:
        lines.append('  why frames could not steer: ' + ', '.join(
            '{} {:.0f}%'.format(name, pct) for name, pct in d['reasons_pct'].items()))
    c = summary.get('centring')
    if c:
        lines.append('Off-centre when found: median {} deg, rms {}, p90 {}, max {}; within 1deg {:.0f}%, 2deg {:.0f}%, '
                     '5deg {:.0f}%'.format(_fmt(c['median_deg'], '{:.2f}'), _fmt(c['rms_deg'], '{:.2f}'),
                                           _fmt(c['p90_deg'], '{:.2f}'), _fmt(c['max_deg']), c['within_1_pct'],
                                           c['within_2_pct'], c['within_5_pct']))
        s = summary.get('still')
        if s:
            lines.append('  ball still  ({} frames): median {} deg, rms {}'.format(
                s['n'], _fmt(s['median_deg'], '{:.2f}'), _fmt(s['rms_deg'], '{:.2f}')))
        m = summary.get('moving')
        if m:
            lines.append('  ball moving ({} frames, median {} deg/s): median {} deg, rms {}, trailing {} deg{}'.format(
                m['n'], _fmt(m['median_speed_deg_s'], '{:.0f}'), _fmt(m['median_deg'], '{:.2f}'), _fmt(m['rms_deg'], '{:.2f}'),
                _fmt(m['median_trailing_deg'], '{:+.2f}'),
                ' (about {:.0f} ms behind)'.format(m['median_lag_ms']) if _finite(m.get('median_lag_ms')) else ''))
        r = summary.get('recentring')
        if r and (r['count'] or r['unresolved'] or r['interrupted_by_loss']):
            lines.append('Recentring after more than {:.0f}deg off: {} times, median {} s, worst {} s{}{}'.format(
                RECENTRE_FROM_DEG, r['count'], _fmt(r['median_s'], '{:.2f}'), _fmt(r['worst_s'], '{:.2f}'),
                '; {} more cut short by a lost ball'.format(r['interrupted_by_loss']) if r['interrupted_by_loss'] else '',
                '; not recentred by the end' if r['unresolved'] else ''))
    st = summary.get('steadiness')
    if st:
        lines.append('Still ball ({:.0f} s): motor reversals {:.1f}/s, angle spread {:.2f} deg'.format(
            st['still_seconds'], st['reversals_per_s'], st['spread_deg']))
    if summary.get('events'):
        lines.append('Events: ' + ', '.join('{} {}'.format(n, name) for name, n in sorted(summary['events'].items())))
    lead = summary.get('lead') or {}
    final, offline = lead.get('final') or {}, lead.get('offline')
    text = 'Capture lead: configured {} ms'.format(_fmt(lead.get('configured_ms'), '{:.0f}'))
    if final.get('detect') not in (None, 'off'):
        text += ', used {:.0f} ms ({}, detection {})'.format(final['used_ms'], final.get('source'), final['detect'])
    if offline:
        text += '; this run points to {:.0f} ms ({}, sharpness {:.2f})'.format(
            offline['estimate_ms'], 'clear' if offline['clear'] else 'not clear yet: needs more camera motion',
            offline['sharpness'] or 0.)
        if offline['clear'] and _finite(lead.get('configured_ms')) and abs(offline['estimate_ms'] - lead['configured_ms']) >= 10:
            text += ' - consider TOAD_PAN_CAPTURE_LEAD_MS={:.0f}'.format(offline['estimate_ms'])
    lines.append(text)
    sm = summary.get('smoothness')
    if sm and not sm.get('error'):
        lines.append('Velocity humps per move (one = a smooth correction):')
        for key in ('commanded', 'motor'):
            lines.append('  ' + smoothness.format_line(key, sm.get(key)))
    if summary.get('latency'):
        lines.append(latency.format_report(summary['latency']))
    return '\n'.join(lines)


def add_smoothness(summary, path):
    """summary['smoothness']: velocity humps per move of the commanded set point and the motor of the record."""
    try:
        result = smoothness.run_smoothness(path)
        for key in ('commanded', 'motor'):
            if result.get(key):
                result[key] = dict((k, v) for k, v in result[key].items() if k != 'worst')
        summary['smoothness'] = result
    except Exception as error:  # the tracking report must not fail because of this section
        summary['smoothness'] = {'error': 'failed: {}'.format(error)}
    return summary


def add_latency(summary, path):
    """summary['latency']: stage latencies of the saved record at path, with this report's capture lead."""
    try:
        summary['latency'] = latency.summarize(path, summary.get('lead'))
    except Exception as error:  # the tracking report must not fail because of the latency table
        summary['latency'] = {'error': 'failed: {}'.format(error)}
    return summary


def read_record(path):
    """(metadata, RunMetrics, motor samples) of a saved realtime record; skips unreadable lines."""
    path = Path(path)
    metadata, metrics = {}, RunMetrics(name=path.name)
    with path.open() as handle:
        for line in handle:
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if row.get('type') == 'metadata':
                metadata = row
                continue
            metrics.add(frame_sample(row))
    metrics.metadata = metadata
    return metrics, read_motor(str(path) + '.motor.jsonl')


def read_motor(path):
    motor = []
    if not Path(path).exists():
        return None
    with open(path) as handle:
        for line in handle:
            try:
                sample = json.loads(line)
                motor.append((sample['t'], sample['position_rad']))
            except (ValueError, KeyError):
                continue
    return motor


def compare(summaries):
    """One row per run plus the settings that differ between runs."""
    header = ('run', 's', 'on%', 'found%', 'conf', 'med', 'rms', 'p90', 'still', 'moving', 'lag', 'rev/s', 'lead', 'e2e',
              '1hump%')
    rows = []
    for s in summaries:
        if s.get('error'):
            rows.append((s['run'],) + ('-',) * (len(header) - 1))
            continue
        c, still, moving = s.get('centring') or {}, s.get('still') or {}, s.get('moving') or {}
        steady, lead = s.get('steadiness') or {}, (s.get('lead') or {}).get('offline') or {}
        rows.append((s['run'], _fmt(s['seconds'], '{:.0f}'), _fmt(s['on_target_pct'], '{:.0f}'),
                     _fmt(s['detection']['found_pct'], '{:.0f}'), _fmt(s['detection']['median_confidence'], '{:.2f}'),
                     _fmt(c.get('median_deg'), '{:.2f}'), _fmt(c.get('rms_deg'), '{:.2f}'), _fmt(c.get('p90_deg'), '{:.2f}'),
                     _fmt(still.get('rms_deg'), '{:.2f}'), _fmt(moving.get('rms_deg'), '{:.2f}'),
                     _fmt(moving.get('median_lag_ms'), '{:.0f}'), _fmt(steady.get('reversals_per_s'), '{:.1f}'),
                     (_fmt(lead.get('estimate_ms'), '{:.0f}') + ('' if lead.get('clear') else '?')) if lead else '-',
                     _e2e(s.get('latency')),
                     _fmt(((s.get('smoothness') or {}).get('commanded') or {}).get('unimodal_pct'), '{:.0f}')))
    widths = [max(len(str(r[i])) for r in [header] + rows) for i in range(len(header))]
    lines = ['  '.join(str(v).rjust(w) if i else str(v).ljust(w) for i, (v, w) in enumerate(zip(r, widths)))
             for r in [header] + rows]
    lines.append('on% within {:.0f}deg of all fresh frames; med/rms/p90 off-centre deg when found; still/moving rms deg; '
                 'lag ms behind a moving ball; rev/s motor reversals with a still ball; lead = detected ms (? not clear); '
                 'e2e = exposure to motor ms (>: to the board only, motor delay not measured; '
                 'stages: pipeline_latency.py); 1hump% = commanded moves with one velocity hump'.format(ON_TARGET_DEG))
    keys = sorted(set(k for s in summaries for k in s.get('settings', {})))
    differing = [k for k in keys if len(set(json.dumps(s.get('settings', {}).get(k)) for s in summaries)) > 1]
    if differing:
        lines.append('Settings that differ:')
        for s in summaries:
            lines.append('  {}: {}'.format(s['run'], ', '.join('{}={}'.format(_short_key(k), _short_value(
                s.get('settings', {}).get(k))) for k in differing)))
    return '\n'.join(lines)


def _e2e(summary):
    total = (summary or {}).get('total') or {}
    if total.get('ends_at') == 'motor':
        return _fmt(total.get('p50'), '{:.0f}')
    if total.get('ends_at') == 'board':
        return '>' + _fmt(total.get('p50'), '{:.0f}')
    return '-'


def _short_key(key):
    return key[4:] if key.startswith('pan_') else key


def _short_value(value):
    if isinstance(value, str) and '/' in value:
        return value.rsplit('/', 1)[1]
    return '-' if value is None else value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('records', nargs='+', type=Path, help='realtime.py JSONL records')
    parser.add_argument('--save', action='store_true', help='Write <records>.metrics.json next to each record')
    args = parser.parse_args(argv)
    summaries, seen = [], set()
    for path in args.records:
        if path.name.endswith(('.motor.jsonl', '.commands.jsonl', '.metrics.json')) or path.resolve() in seen:
            continue
        seen.add(path.resolve())
        metrics, motor = read_record(path)
        summary = add_smoothness(add_latency(metrics.summary(motor), path), path)
        summaries.append(summary)
        if args.save:
            Path(str(path) + '.metrics.json').write_text(json.dumps(summary, indent=2) + '\n')
    if len(summaries) == 1:
        print(format_report(summaries[0]))
    else:
        print(compare(summaries))
    return summaries


if __name__ == '__main__':
    main()
