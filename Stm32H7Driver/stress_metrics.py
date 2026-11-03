"""Encoder-relative bench measurements. No inferred torque or absolute accuracy."""
import math
import statistics as stats
from autotune import BenchError, validate_capture

RPM_PER_RAD_S = 60 / (2 * math.pi)


def rms(values):
    return math.sqrt(stats.mean(x * x for x in values)) if values else None


def settling_time(rows, target, tolerance):
    """First time after which every remaining sample stays inside the band."""
    if not rows:
        return None
    last_bad = -1
    for i, row in enumerate(rows):
        if abs(row['pos'] - target) > tolerance:
            last_bad = i
    if last_bad >= len(rows) - 3:
        return None
    return (rows[last_bad + 1]['ms'] - rows[0]['ms']) / 1000


def plateaus(rows):
    groups = []
    for row in rows:
        if not groups or abs(row['target'] - groups[-1][0]['target']) > 1e-5:
            groups.append([])
        groups[-1].append(row)
    return groups


def analyse(samples, axis, profile, voltage, amplitude, duration_ms, frequency=1, require_complete=True):
    validate_capture(samples, axis, minimum=20)
    rows = [s for s in samples if s['enabled']]
    if len(rows) < 15:
        raise BenchError('Insufficient active samples')
    if any(abs(s['vq']) > voltage + 0.03 for s in rows):
        raise BenchError('Commanded voltage exceeded the configured ceiling')
    if require_complete and rows[-1]['ms'] - rows[0]['ms'] < duration_ms - 140:
        raise BenchError('Incomplete test capture')
    if require_complete and not any(not s['enabled'] and s['ms'] > rows[-1]['ms'] for s in samples):
        raise BenchError('No disabled tail after the timed test')
    result = dict(samples=len(rows), capture_complete=require_complete, weak_field=any(s['mag'] & 0x10 for s in rows),
                  voltage_limit_V=voltage, peak_q_voltage_V=max(abs(s['vq']) for s in rows),
                  voltage_saturation_fraction=stats.mean(abs(s['vq']) >= voltage * .97 for s in rows),
                  peak_speed_rpm=max(abs(s['vel']) for s in rows) * RPM_PER_RAD_S,
                  max_loop_us=max(s['loop_us'] for s in rows),
                  position_span_deg=math.degrees(max(s['pos'] for s in rows) - min(s['pos'] for s in rows)))
    # Acceleration is a 100 ms finite difference, not a current/torque measurement.
    acceleration = []
    for i in range(5, len(rows)):
        dt = (rows[i]['ms'] - rows[i - 5]['ms']) / 1000
        if dt > 0:
            acceleration.append((rows[i]['vel'] - rows[i - 5]['vel']) / dt)
    result['peak_acceleration_rad_s2_100ms'] = max(map(abs, acceleration), default=0)
    result['unstable'] = False
    if profile in ('SPEED', 'REV'):
        segments = []
        for group in plateaus(rows):
            target = group[0]['target']
            if abs(target) < abs(amplitude) * .5 or len(group) < 8:
                continue
            steady = group[max(2, int(len(group) * .45)):]
            velocities = [s['vel'] for s in steady]
            mean = stats.mean(velocities)
            error = rms([v - target for v in velocities])
            p2p = max(velocities) - min(velocities)
            reached = next((s for s in group if s['vel'] * (1 if target > 0 else -1) >= abs(target) * .9), None)
            segments.append(dict(target_rpm=target * RPM_PER_RAD_S, mean_rpm=mean * RPM_PER_RAD_S,
                                 rms_error_rpm=error * RPM_PER_RAD_S, ripple_pp_rpm=p2p * RPM_PER_RAD_S,
                                 rise_90_ms=None if reached is None else reached['ms'] - group[0]['ms'],
                                 tracking_pass=abs(mean - target) <= max(.15, abs(target) * .15)
                                 and error <= max(.25, abs(target) * .25)))
        if not segments:
            raise BenchError('No measurable speed plateau')
        result['speed_segments'] = segments
        result['tracking_pass'] = all(s['tracking_pass'] for s in segments)
        result['score'] = stats.mean(s['rms_error_rpm'] for s in segments) / max(abs(amplitude) * RPM_PER_RAD_S, 1)
        result['unstable'] = any(s['ripple_pp_rpm'] > max(25, abs(s['target_rpm']) * 2.5) for s in segments)
        result['braking_final_rpm'] = stats.mean(s['vel'] for s in rows[-max(3, len(rows) // 12):]) * RPM_PER_RAD_S
    elif profile in ('STEP', 'SNAP'):
        moves = []
        groups = plateaus(rows)
        for previous, group in zip(groups, groups[1:]):
            if len(group) < 6:
                continue
            target = group[0]['target']
            step = target - previous[0]['target']
            tail = group[-max(3, len(group) // 5):]
            errors = [s['pos'] - target for s in tail]
            direction = 1 if step > 0 else -1
            overshoot = max(0, max(direction * (s['pos'] - target) for s in group))
            moves.append(dict(target_deg=math.degrees(target), step_deg=math.degrees(step),
                              terminal_mean_error_deg=math.degrees(stats.mean(errors)),
                              terminal_rms_error_deg=math.degrees(rms(errors)),
                              overshoot_deg=math.degrees(overshoot),
                              settling_s=settling_time(group, target, max(math.radians(.5), abs(step) * .05))))
        if not moves:
            raise BenchError('No position steps captured')
        result['moves'] = moves
        result['terminal_error_deg'] = max(abs(m['terminal_mean_error_deg']) for m in moves)
        result['overshoot_deg'] = max(m['overshoot_deg'] for m in moves)
        result['settling_s'] = max((m['settling_s'] for m in moves if m['settling_s'] is not None), default=None)
        result['all_moves_settled'] = all(m['settling_s'] is not None for m in moves)
        result['tracking_pass'] = result['terminal_error_deg'] <= max(.5, abs(math.degrees(amplitude)) * .05) and result['all_moves_settled']
        result['score'] = result['terminal_error_deg'] + .3 * result['overshoot_deg'] + (result['settling_s'] or 3)
        result['unstable'] = result['overshoot_deg'] > max(15, abs(math.degrees(amplitude)) * 1.5)
    elif profile == 'SINE':
        errors = [s['pos'] - s['target'] for s in rows]
        result['tracking_rms_deg'] = math.degrees(rms(errors))
        result['tracking_peak_deg'] = math.degrees(max(map(abs, errors)))
        # Fit y = A sin(wt) + B cos(wt) after removing the DC mean.
        mid = rows[len(rows) // 5:len(rows) * 4 // 5]
        x = [s['target'] for s in mid]
        y = [s['pos'] for s in mid]
        xm, ym = stats.mean(x), stats.mean(y)
        best = None
        for lag in range(0, min(26, len(mid) // 3)):
            xx, yy = (x[:-lag], y[lag:]) if lag else (x, y)
            numerator = sum((a - xm) * (b - ym) for a, b in zip(xx, yy))
            denominator = math.sqrt(sum((a - xm) ** 2 for a in xx) * sum((b - ym) ** 2 for b in yy))
            correlation = numerator / denominator if denominator else 0
            if best is None or correlation > best[0]:
                best = correlation, lag
        result['tracking_lag_ms_20ms_resolution'] = best[1] * 20
        result['amplitude_ratio'] = (max(y) - min(y)) / (max(x) - min(x)) if max(x) > min(x) else None
        result['tracking_pass'] = result['tracking_rms_deg'] <= max(1, abs(math.degrees(amplitude)) * .25)
    elif profile == 'HOLD':
        errors = [s['pos'] - s['target'] for s in rows]
        peak_index = max(range(len(errors)), key=lambda i: abs(errors[i]))
        result['peak_deflection_deg'] = math.degrees(abs(errors[peak_index]))
        result['rms_deflection_deg'] = math.degrees(rms(errors))
        result['final_error_deg'] = math.degrees(stats.mean(errors[-max(5, len(errors) // 10):]))
        recovery = settling_time(rows[peak_index:], rows[peak_index]['target'], math.radians(1))
        result['recovery_after_peak_s'] = recovery
        result['torque_Nm'] = None
        result['interpretation'] = 'Manual perturbation; applied torque and release time were not measured.'
    return result
