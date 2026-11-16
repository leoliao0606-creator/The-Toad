"""Latency of every stage of the live pan loop, from the ball in front of the camera to the motor following.

    python3 pipeline_latency.py results/gh5-live-....jsonl     # stage table for one run
    python3 pipeline_latency.py results/gh5-live-*.jsonl       # one row per run, then all runs pooled

The same table is part of the tracking report that realtime.py prints at the end of a run and that
pan_metrics.py prints for a saved record (Python 3.6 or later). Stages, in ms over the fresh frames:

  camera   exposure -> V4L2 buffer time: GH5 readout and processing, HDMI, capture card, USB. This is the
           capture lead: the value pan_metrics detects from this run's camera motion when it is clear,
           else the planner's live estimate, else the configured value (not measured by this run).
  queue    V4L2 buffer time -> frame dequeued by the capture thread (driver buffers)
  decode   OpenCV MJPEG decode in the capture thread
  handoff  the decoded frame waits for the vision loop
  vision   vision loop takes the frame -> ball position (detector or tracker row)
  planner  ball position -> TARGET line handed to the serial sender
  serial   sender: wait behind a line in flight, write, board's OK. From <records>.commands.jsonl
           (realtime.py writes it since 2026-11-16); older records use the next rows' link snapshot,
           which misses commands a ramp refresh overtook.
  motor    board set point -> pan angle: the delay that best aligns the POS samples (.motor.jsonl) with
           the set point the board was given. Needs the set point to move (a moving ball or camera).

Exposure -> board is timed per commanded frame (V4L2 time - camera lead to board OK); the total adds
the fitted motor delay. The planner predicts the target forward over its own horizon, which hides part
of this delay from the tracking error; this report is the raw delay.
"""
import argparse
import bisect
import importlib.util
import json
import math
from pathlib import Path

FIRMWARE_EXTRAPOLATE_S = .1  # the board extrapolates a TARGET rate for at most 100 ms (gimbal_bridge)
MOTOR_LAGS_MS = (0., 300.)
MOTOR_MIN_TRAVEL_DEG = 2.
MOTOR_MIN_SHARPNESS = 1.15
MATCH_BY_TIME_S = .05  # smooth mode: a frame and the line handed over after it, at most this far apart
STAGES = (
    ('camera', 'exposure -> V4L2 time (GH5, HDMI, card, USB)'),
    ('queue', 'V4L2 time -> frame dequeued'),
    ('decode', 'MJPEG decode'),
    ('handoff', 'decoded frame waits for the vision loop'),
    ('vision', 'frame -> ball position'),
    ('planner', 'ball position -> command to the sender'),
    ('serial', 'sender wait + write + board OK'),
    ('motor', 'board set point -> pan angle follows'),
)
CAPTURE_STAGES = ('camera', 'queue', 'decode')


def _finite(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def _quantile(values, q):
    ordered = sorted(values)
    if not ordered:
        return None
    position = q * (len(ordered) - 1)
    low = int(math.floor(position))
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (position - low)


def _stats(values):
    values = [v for v in values if _finite(v)]
    return {'n': len(values), 'p50': _quantile(values, .5), 'p90': _quantile(values, .9)} if values else None


def _read_jsonl(path):
    rows = []
    if not Path(path).exists():
        return None
    with open(str(path)) as handle:
        for line in handle:
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue  # a line cut short by Ctrl+C
    return rows


def read_run(path):
    """(metadata, frame rows, commands or None, motor samples or None) of a realtime record."""
    metadata, frames = {}, []
    for row in _read_jsonl(path) or ():
        if row.get('type') == 'metadata':
            metadata = row
        elif 'sequence' in row and _finite(row.get('capture_monotonic_s')):
            frames.append(row)
    commands = _read_jsonl(str(path) + '.commands.jsonl')
    motor = [(m['t'], m['position_rad']) for m in _read_jsonl(str(path) + '.motor.jsonl') or ()
             if _finite(m.get('t')) and _finite(m.get('position_rad'))]
    return metadata, frames, commands, motor or None


def choose_lead(lead_summary, options):
    """(ms, source text) of the exposure-to-reference delay; lead_summary is pan_metrics' summary['lead']."""
    lead_summary = lead_summary or {}
    offline, final = lead_summary.get('offline') or {}, lead_summary.get('final') or {}
    if offline.get('clear') and _finite(offline.get('estimate_ms')):
        return offline['estimate_ms'], 'detected from this run'
    if final.get('source') == 'detected' and _finite(final.get('used_ms')):
        return final['used_ms'], 'planner estimate during the run'
    configured = lead_summary.get('configured_ms', options.get('pan_capture_lead_ms'))
    if _finite(configured):
        return float(configured), 'configured, not measured by this run (needs camera motion)'
    return None, 'unknown'


def _parse_target(line):
    """(angle, rate) of 'TARGET axis value rate', or None."""
    parts = (line or '').split()
    if len(parts) != 4 or parts[0] != 'TARGET':
        return None
    try:
        return float(parts[2]), float(parts[3])
    except ValueError:
        return None


def ramp_angle(ramp, time_s):
    """gimbal_bridge.ramp_angle: 'rate' from t0 to t1, then 'follow_rate' until 'until', then held."""
    t = min(time_s, ramp['until'])
    t1 = ramp.get('t1', ramp['until'])
    angle = ramp['angle'] + ramp['rate'] * (min(t, t1) - ramp['t0']) + ramp.get('follow_rate', 0.) * max(0., t - t1)
    return max(-ramp['limit'], min(ramp['limit'], angle))


class SetPoint(object):
    """Piecewise set point: each segment (start s, function of t) holds until the next one starts."""

    def __init__(self, segments):
        segments = sorted(segments, key=lambda segment: segment[0])
        self.starts = [s for s, _ in segments]
        self.functions = [f for _, f in segments]

    def __call__(self, time_s):
        index = bisect.bisect_right(self.starts, time_s) - 1
        return self.functions[index](time_s) if index >= 0 else float('nan')


def _line_function(angle, rate, start):
    return lambda t: angle + rate * min(t - start, FIRMWARE_EXTRAPOLATE_S)


def board_setpoint(commands):
    """Set point from the acknowledged lines, each from its OK: the motor stage then starts where the
    exposure -> board time ends (the board acts on a line a millisecond or two before its OK arrives)."""
    segments = []
    for c in commands:
        target = _parse_target(c.get('line'))
        if target is None or not (_finite(c.get('write')) and _finite(c.get('ack'))):
            continue
        start = c['ack']
        segments.append((start, _line_function(target[0], target[1], start)))
    return SetPoint(segments) if segments else None


def host_setpoint(frames):
    """Set point from the planner's own decisions (no command log): ramps, or plain lines."""
    segments = []
    for row in frames:
        decision = row.get('gimbal') or {}
        if not decision.get('submitted'):
            continue
        active = decision.get(decision.get('active_path')) or {}
        ramp = active.get('ramp')
        if ramp and _finite(ramp.get('t0')):
            segments.append((ramp['t0'], (lambda r: lambda t: ramp_angle(r, t))(dict(ramp))))
            continue
        target = _parse_target(decision.get('command'))
        start = _planner_time(decision)
        if target is not None and _finite(start):
            segments.append((start, _line_function(target[0], target[1], start)))
    return SetPoint(segments) if segments else None


def fit_motor_lag(setpoint, motor, lags_ms=MOTOR_LAGS_MS):
    """Delay d minimising the spread of motor(t) - setpoint(t - d) (mean offset removed), or a reason."""
    low, high = lags_ms
    first = setpoint.starts[0] + high / 1000.
    samples = [(t, p) for t, p in motor if t >= first]
    if len(samples) < 50:
        return {'clear': False, 'reason': 'too few motor samples while commanded'}
    reference = [setpoint(t) for t, _ in samples]
    travel = math.degrees(_quantile(reference, .95) - _quantile(reference, .05))

    def score(lag_ms):
        errors = [p - setpoint(t - lag_ms / 1000.) for t, p in samples]
        mean = sum(errors) / len(errors)
        return sum((e - mean) ** 2 for e in errors) / len(errors)

    coarse = [low + 5. * i for i in range(int((high - low) / 5.) + 1)]
    scores = dict((lag, score(lag)) for lag in coarse)
    centre = min(scores, key=scores.get)
    for lag in range(int(max(low, centre - 5.)), int(min(high, centre + 5.)) + 1):
        scores.setdefault(float(lag), score(float(lag)))
    best = min(scores, key=scores.get)
    estimate = best
    left, right = scores.get(best - 1.), scores.get(best + 1.)
    if left is not None and right is not None and left - 2. * scores[best] + right > 0:
        estimate = best + .5 * (left - right) / (left - 2. * scores[best] + right)
    side = [scores[lag] for lag in coarse if abs(lag - best) >= 20.]
    near = [min(score(max(low, best - 20.)), score(min(high, best + 20.)))] if side else []
    sharpness = None
    if near:
        sharpness = near[0] / scores[best] if scores[best] > 0 else float('inf') if near[0] > 0 else None
    result = {'lag_ms': estimate, 'sharpness': sharpness, 'travel_deg': travel,
              'rms_deg': math.degrees(math.sqrt(scores[best])), 'samples': len(samples)}
    if travel < MOTOR_MIN_TRAVEL_DEG:
        result.update(clear=False, reason='set point moved only {:.1f} deg (needs {:.0f}: move the ball)'.format(
            travel, MOTOR_MIN_TRAVEL_DEG))
    elif not low + 10. <= best <= high - 10. or not sharpness or sharpness < MOTOR_MIN_SHARPNESS:
        result.update(clear=False, reason='no clear best delay (sharpness {:.2f})'.format(sharpness or 0.))
    else:
        result.update(clear=True, reason=None)
    return result


def _planner_time(decision):
    """Host time the planner ran: t_ref + horizon - lead (gimbal_bridge.read_input)."""
    values = decision.get('input') or {}
    capture, horizon = values.get('capture_monotonic_s'), values.get('horizon_s')
    lead = values.get('capture_lead_s')
    if not _finite(lead) and _finite(capture) and _finite(values.get('exposure_estimate_s')):
        lead = capture - values['exposure_estimate_s']  # records before capture_lead_s was logged
    if all(_finite(v) for v in (capture, horizon, lead)):
        return capture + horizon - lead
    return None


def _match_commands(frames, commands):
    """{frame index: (submitted or None, write, ack, how)} for frames whose command reached the board.

    how: 'log' (command log), 'snapshot' (a later row's link snapshot names the line), 'estimate' (no
    command log and a ramp refresh overtook the line: planner time + the run's median write-to-OK time).
    """
    matched = {}
    if commands is not None:
        by_line = {}
        for c in commands:
            if not c.get('refresh') and _finite(c.get('submitted')):
                by_line.setdefault(c.get('line'), []).append(c)
        for index, row in enumerate(frames):
            decision = row.get('gimbal') or {}
            done = row.get('processing_completed_monotonic_s')
            if not decision.get('submitted') or not _finite(done):
                continue
            candidates = [c for c in by_line.get(decision.get('command'), ()) if c['submitted'] >= done - 1e-4]
            if candidates:
                c = min(candidates, key=lambda c: c['submitted'])
                matched[index] = (c['submitted'], c['write'], c['ack'], 'log')
        # setpoint_mode smooth: the sender samples the generator when it sends, so the line differs from the frame's;
        # each handed-over line belongs to the latest frame finished before it (within MATCH_BY_TIME_S)
        handed = sorted((c['submitted'], c['write'], c['ack']) for lines in by_line.values() for c in lines)
        waiting = sorted((row.get('processing_completed_monotonic_s'), index) for index, row in enumerate(frames)
                         if index not in matched and (row.get('gimbal') or {}).get('submitted')
                         and _finite(row.get('processing_completed_monotonic_s')))
        dones = [d for d, _ in waiting]
        for submitted, write, ack in handed:
            k = bisect.bisect_right(dones, submitted + 1e-4) - 1
            if k >= 0 and submitted - dones[k] <= MATCH_BY_TIME_S and waiting[k][1] not in matched:
                matched[waiting[k][1]] = (submitted, write, ack, 'log')
        return matched
    acks = []
    for index, row in enumerate(frames):  # older records: a later row's link snapshot names the acked line
        decision = row.get('gimbal') or {}
        if not decision.get('submitted'):
            continue
        for later in frames[index + 1:index + 12]:
            link = (later.get('gimbal') or {}).get('link') or {}
            if link.get('line') == decision.get('command') and _finite(link.get('acked_monotonic_s')):
                ack = link['acked_monotonic_s']
                matched[index] = (None, ack - (link.get('ack_ms') or 0.) / 1000., ack, 'snapshot')
                break
        link = decision.get('link') or {}
        if _finite(link.get('ack_ms')):
            acks.append(link['ack_ms'])
    typical = _quantile(acks, .5)
    for index, row in enumerate(frames):
        decision = row.get('gimbal') or {}
        planned = _planner_time(decision)
        if decision.get('submitted') and index not in matched and _finite(planned) and _finite(typical):
            matched[index] = (None, planned, planned + typical / 1000., 'estimate')
    return matched


def summarize(path, lead_summary=None):
    """Stage latencies of one record; lead_summary: pan_metrics' summary['lead'] (None: configured lead)."""
    metadata, frames, commands, motor = read_run(path)
    options = metadata.get('command_options') or {}
    fresh = [r for r in frames if r.get('fresh') is not False]
    result = {'run': Path(path).name, 'fresh_frames': len(fresh)}
    if not fresh:
        result['error'] = 'no fresh frames'
        return result
    lead_ms, lead_source = choose_lead(lead_summary, options)
    basis = options.get('pan_capture_time') or 'host'
    columns = dict((key, []) for key, _ in STAGES)
    vision_by_source, to_planner = {}, []
    for row in fresh:
        arrived, driver = row['capture_monotonic_s'], row.get('capture_driver_monotonic_s')
        decode = row.get('capture_decode_ms')
        columns['decode'].append(decode)
        if _finite(driver) and _finite(decode):
            columns['queue'].append((arrived - driver) * 1000. - decode)
        columns['handoff'].append(row.get('queue_wait_ms'))
        done = row.get('processing_completed_monotonic_s')
        if _finite(done):
            vision = (done - arrived) * 1000. - (row.get('queue_wait_ms') or 0.)
            columns['vision'].append(vision)
            vision_by_source.setdefault(row.get('observation_source') or 'detector', []).append(vision)
    # Camera stage: the lead covers exposure -> reference time; with host time stamps that includes queue+decode.
    camera = lead_ms
    if basis == 'host' and _finite(lead_ms):
        before_read = [(r['capture_monotonic_s'] - r['capture_driver_monotonic_s']) * 1000. for r in fresh
                       if _finite(r.get('capture_driver_monotonic_s'))]
        camera = lead_ms - (_quantile(before_read, .5) if before_read
                            else _quantile([v for v in columns['decode'] if _finite(v)], .5) or 0.)

    def exposure(row):
        if not _finite(lead_ms):
            return None
        if basis == 'driver':
            return row['capture_driver_monotonic_s'] - lead_ms / 1000. \
                if _finite(row.get('capture_driver_monotonic_s')) else None
        return row['capture_monotonic_s'] - lead_ms / 1000.

    matched = _match_commands(fresh, commands)
    to_board = []
    for index, row in enumerate(fresh):
        decision = row.get('gimbal') or {}
        planned, done, seen = _planner_time(decision), row.get('processing_completed_monotonic_s'), exposure(row)
        if index in matched:
            submitted, write, ack, _ = matched[index]
            start = submitted if _finite(submitted) else planned
            if _finite(start) and _finite(done):
                columns['planner'].append((start - done) * 1000.)
            if _finite(start):
                columns['serial'].append((ack - start) * 1000.)
            if _finite(seen):
                to_board.append((ack - seen) * 1000.)
        elif _finite(planned) and _finite(seen):
            to_planner.append((planned - seen) * 1000.)
            if _finite(done):
                columns['planner'].append((planned - done) * 1000.)
    stages = []
    for key, label in STAGES:
        if key == 'camera':
            stats = {'n': None, 'p50': camera, 'p90': None} if _finite(camera) else None
            note = lead_source + ('; with host time stamps: lead minus V4L2-to-read' if basis == 'host' else '')
        elif key == 'motor':
            stats, note = None, None
        else:
            stats, note = _stats(columns[key]), None
        stages.append({'key': key, 'label': label, 'stats': stats, 'note': note})
    submitted = sum(1 for r in fresh if (r.get('gimbal') or {}).get('submitted'))
    result.update(lead_ms=lead_ms, lead_source=lead_source, capture_time=basis,
                  vision_by_source=dict((k, _stats(v)) for k, v in vision_by_source.items()),
                  vision_parts_ms=_vision_parts(fresh),
                  commands={'submitted': submitted, 'reached_board': len(matched),
                            'estimated': sum(1 for m in matched.values() if m[3] == 'estimate'),
                            'source': 'command log' if commands is not None else 'row link snapshots' if matched else None},
                  to_board=_stats(to_board), to_planner=_stats(to_planner))
    # motor: fitted set point -> position delay (position path only; the velocity path sends rates)
    motor_fit = None
    path_name = options.get('pan_path') or (metadata.get('gimbal') or {}).get('active_path') or 'position'
    if motor and submitted and path_name == 'position':
        setpoint = board_setpoint(commands) if commands else host_setpoint(fresh)
        if setpoint is not None:
            motor_fit = fit_motor_lag(setpoint, motor)
            motor_fit['setpoint'] = 'board (command log)' if commands else 'host plan (includes serial delay)'
    elif motor and submitted:
        motor_fit = {'clear': False, 'reason': 'velocity path: no position set point to align'}
    result['motor'] = motor_fit
    lag = motor_fit['lag_ms'] if motor_fit and motor_fit.get('clear') else None
    serial_p50 = (_stats(columns['serial']) or {}).get('p50')
    if _finite(lag) and commands is None:
        lag -= serial_p50 or 0.  # the host plan's set point starts before the serial stage: count it once
    result['motor_after_board_ms'] = lag
    for stage in stages:
        if stage['key'] == 'motor' and motor_fit:
            if _finite(lag):
                stage['stats'] = {'n': motor_fit['samples'], 'p50': lag, 'p90': None}
                stage['note'] = 'fitted over {:.0f} deg of set point travel{}'.format(
                    motor_fit['travel_deg'], '' if commands else
                    ' against the host plan ({:.0f} ms) minus the serial median'.format(motor_fit['lag_ms']))
            else:
                stage['note'] = motor_fit['reason']
        if stage['key'] == 'serial' and not commands and matched:
            estimated = sum(1 for m in matched.values() if m[3] == 'estimate')
            stage['note'] = 'no command log: {} from link snapshots{}'.format(
                len(matched) - estimated, ', {} estimated from the median write-to-OK time (sender wait not seen)'.format(
                    estimated) if estimated else '')
    result['stages'] = stages
    capture = [s['stats']['p50'] for s in stages if s['key'] in CAPTURE_STAGES and s['stats']]
    result['capture_ms'] = sum(capture) if len(capture) == len(CAPTURE_STAGES) else None
    board = result['to_board']
    result['total'] = {'p50': board['p50'] + lag, 'p90': board['p90'] + lag, 'ends_at': 'motor'} \
        if board and _finite(lag) else dict(board, ends_at='board') if board \
        else dict(result['to_planner'], ends_at='planner') if result['to_planner'] else None
    return result


VISION_PARTS = (('preprocess', 'letterbox'), ('inference_with_copies', 'inference'), ('decode', 'output decode'),
                ('tracker', 'tracker'))


def _vision_parts(fresh):
    """Median letterbox, inference, output decode and tracker time on detector rows (pipelined frames
    also wait for the previous frame's inference, so these need not add up to the vision stage)."""
    parts = {}
    for row in fresh:
        if (row.get('observation_source') or 'detector') != 'detector':
            continue
        timings = row.get('timings_ms') or {}
        for name, label in VISION_PARTS:
            if _finite(timings.get(name)):
                parts.setdefault(label, []).append(timings[name])
    return dict((label, _quantile(values, .5)) for label, values in parts.items() if any(values))


def _ms(value, places=1):
    return ('{:.%df}' % places).format(value) if _finite(value) else '-'


def format_report(summary):
    if summary.get('error'):
        return 'Latency: ' + summary['error']
    lines = ['Latency, ball in front of the camera to motor (ms, median / p90 over {} fresh frames):'.format(
        summary['fresh_frames'])]
    for stage in summary['stages']:
        stats = stage['stats']
        value = '-' if not stats else _ms(stats['p50']) + (' / ' + _ms(stats['p90']) if _finite(stats.get('p90')) else '')
        note = stage.get('note') or ''
        if stage['key'] == 'vision':
            by = summary.get('vision_by_source') or {}
            if len(by) > 1:
                note = ', '.join('{} {} ({} rows)'.format(k, _ms(v['p50']), v['n']) for k, v in sorted(by.items()))
        lines.append('  {:<8} {:<44} {:>13}  {}'.format(stage['key'], stage['label'], value, note).rstrip())
    if _finite(summary.get('capture_ms')):
        lines.append('  capture chain (camera + queue + decode): {} ms'.format(_ms(summary['capture_ms'], 0)))
    parts = summary.get('vision_parts_ms') or {}
    if parts:
        lines.append('  inside vision, detector rows: ' + ', '.join(
            '{} {}'.format(label, _ms(parts[label])) for _, label in VISION_PARTS if _finite(parts.get(label))))
    commands = summary.get('commands') or {}
    if commands.get('submitted'):
        lines.append('  {} of {} commands matched to the board\'s OK ({}{})'.format(
            commands['reached_board'], commands['submitted'], commands.get('source') or 'no timing source',
            ', {} of them estimated'.format(commands['estimated']) if commands.get('estimated') else ''))
    board, total = summary.get('to_board'), summary.get('total')
    if board:
        lines.append('  exposure -> board has the command: {} / {} ms'.format(_ms(board['p50'], 0), _ms(board['p90'], 0)))
    if total and total['ends_at'] == 'motor':
        lines.append('  TOTAL exposure -> motor follows: {} / {} ms'.format(_ms(total['p50'], 0), _ms(total['p90'], 0)))
    elif total and total['ends_at'] == 'board':
        lines.append('  TOTAL exposure -> motor follows: not measured (motor delay unknown: {})'.format(
            (summary.get('motor') or {}).get('reason') or 'no motor log'))
    elif total:
        lines.append('  TOTAL exposure -> planner decision: {} / {} ms (nothing was sent to the motor)'.format(
            _ms(total['p50'], 0), _ms(total['p90'], 0)))
    return '\n'.join(lines)


def compare(summaries):
    """One row per run (stage medians), then all runs: frames pooled for timed stages, medians of run values."""
    keys = [key for key, _ in STAGES]
    header = ('run',) + tuple(keys) + ('to_board', 'total')
    rows = []
    for s in summaries:
        if s.get('error'):
            rows.append((s['run'] + ' (' + s['error'] + ')',) + ('-',) * (len(header) - 1))
            continue
        stage = dict((st['key'], st['stats']) for st in s['stages'])
        mark = dict((k, '' if k != 'camera' or s['lead_source'] == 'detected from this run' else '*') for k in keys)
        rows.append((s['run'],) + tuple(_ms((stage[k] or {}).get('p50'), 0) + (mark[k] if stage[k] else '') for k in keys)
                    + (_ms((s.get('to_board') or {}).get('p50'), 0),
                       _ms((s.get('total') or {}).get('p50'), 0) if (s.get('total') or {}).get('ends_at') == 'motor' else '-'))
    good = [s for s in summaries if not s.get('error')]
    if len(good) > 1:
        def median_of(key):
            values = [st['stats']['p50'] for s in good for st in s['stages'] if st['key'] == key and st['stats']]
            return _quantile(values, .5)
        boards = [(s.get('to_board') or {}).get('p50') for s in good]
        motors = [s['motor_after_board_ms'] for s in good if _finite(s.get('motor_after_board_ms'))]
        board = _quantile([b for b in boards if _finite(b)], .5)
        motor = _quantile(motors, .5)
        rows.append(('ALL ({} runs)'.format(len(good)),) + tuple(_ms(median_of(k), 0) for k in keys)
                    + (_ms(board, 0), _ms(board + motor, 0) if _finite(board) and _finite(motor) else '-'))
    widths = [max(len(str(r[i])) for r in [header] + rows) for i in range(len(header))]
    lines = ['  '.join(str(v).rjust(w) if i else str(v).ljust(w) for i, (v, w) in enumerate(zip(r, widths)))
             for r in [header] + rows]
    lines.append('ms, medians. camera* = configured lead, not measured by that run. to_board = exposure to the '
                 'board\'s OK per frame; total adds the fitted motor delay (- when the set point barely moved). '
                 'ALL = median of the run values; its total = median to_board + median motor delay.')
    return '\n'.join(lines)


def _pan_metrics():
    spec = importlib.util.spec_from_file_location('pan_metrics', str(Path(__file__).with_name('pan_metrics.py')))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('records', nargs='+', type=Path, help='realtime.py JSONL records')
    parser.add_argument('--json', type=Path, help='Also write all summaries to this file')
    args = parser.parse_args(argv)
    pan_metrics = _pan_metrics()
    summaries, seen = [], set()
    for path in args.records:
        if path.name.endswith(('.motor.jsonl', '.commands.jsonl', '.metrics.json')) or path.resolve() in seen:
            continue
        seen.add(path.resolve())
        metrics, motor = pan_metrics.read_record(path)
        summaries.append(summarize(path, metrics.summary(motor).get('lead')))
    if len(summaries) == 1:
        print('=== {} ==='.format(summaries[0]['run']))
        print(format_report(summaries[0]))
    else:
        print(compare(summaries))
    if args.json:
        args.json.write_text(json.dumps(summaries, indent=2) + '\n')
    return summaries


if __name__ == '__main__':
    main()
