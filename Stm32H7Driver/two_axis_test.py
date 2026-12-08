#!/usr/bin/env python3
"""Drive two (or three) gimbal axes at the same time and measure their tracking.

Preview the plan and wiring (opens no port, moves nothing):
    python two_axis_test.py --port COM5
Run it (every rotor must be free to turn; each may calibrate first):
    python two_axis_test.py --port COM5 --run

Targets go out in one atomic TARGETS command per cycle, with rates for
feed-forward, and feedback comes from one POS reply for all axes: the same
path the vision tracker uses. Phases: hold, 90-degree-offset sines, steps in
the same direction, steps in opposite directions, all around the angle each
axis rests at (the rig: 0, 90, 45 deg). Every exit sends ESTOP.
Results go to logs/two-axis-<time>/ (samples.csv, result.json).
"""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time

from motor_profiles import AXIS_PROFILES, PROFILES

LOOP_HZ = 50
SETTLE_DEG = 1.0
SINE_RAMP_S = 1.0
STEP_FINAL_WINDOW_S = 0.3
GOALS = {'sine_rms_deg': 2.0, 'step_final_deg': 0.5, 'step_settle_s': 0.8}

# Pins per board: Teensy 4.1/4.0 pin numbers (docs/teensy41-wiring.html) and
# NUCLEO-H753ZI Zio labels with MCU pins (WIRING.md).
TEENSY40_PINS = {
    1: {'IN1': '2', 'IN2': '3', 'IN3': '4', 'EN': '10',
        'encoder': 'AS5048A PWM: white -> 14, red -> 3.3V (not 5 V), black -> GND'},
    2: {'IN1': '5', 'IN2': '6', 'IN3': '9', 'EN': '11',
        'encoder': 'AS5048A PWM: white -> 15, red -> 3.3V (not 5 V), black -> GND'},
    3: {'IN1': '7', 'IN2': '8', 'IN3': '22', 'EN': '12',
        'encoder': 'AS5600 I2C: SDA 18, SCL 19, 3.3V, GND'},
}
NUCLEO_PINS = {
    1: {'IN1': 'D6 (PE9)', 'IN2': 'D5 (PE11)', 'IN3': 'D3 (PE13)', 'EN': 'D49 (PG2)',
        'encoder': 'AS5600 I2C: SDA D14 (PB9), SCL D15 (PB8), 3V3, GND'},
    2: {'IN1': 'D16 (PC6)', 'IN2': 'D21 (PC7)', 'IN3': 'D43 (PC8)', 'EN': 'D50 (PG3)',
        'encoder': 'AS5048A PWM: white -> D20 (PA15), red -> 5V, black -> GND'},
    3: {'IN1': 'D29 (PD12)', 'IN2': 'D28 (PD13)', 'IN3': 'D10 (PD14)', 'EN': 'D54 (PD4)',
        'encoder': 'AS5600 I2C: SDA D44 (PC9), SCL PA8 (Morpho CN12-23), 3V3, GND'},
}
BOARD_PINS = {'teensy41': TEENSY40_PINS, 'teensy40': TEENSY40_PINS, 'nucleo': NUCLEO_PINS}


def parse_axes(text):
    axes = sorted({int(x) for x in text.split(',') if x.strip()})
    if not 2 <= len(axes) <= 3 or not set(axes) <= {1, 2, 3}:
        raise ValueError('Choose two or three distinct axes from 1, 2, 3, e.g. --axes 1,2')
    return axes


def build_phases(amplitude_deg, hz, sine_s, step_s):
    if not 0 < amplitude_deg <= 45:
        raise ValueError('Amplitude must be above 0 and at most 45 degrees')
    if not 0 < hz <= 2 or not 2 <= sine_s <= 30 or not 0.8 <= step_s <= 5:
        raise ValueError('Use 0 < hz <= 2, a 2-30 s sine and 0.8-5 s step segments')
    return [
        {'name': 'hold', 'kind': 'hold', 'duration': 2.0},
        {'name': 'sine', 'kind': 'sine', 'duration': sine_s, 'amplitude': amplitude_deg, 'hz': hz},
        {'name': 'steps_same', 'kind': 'steps', 'duration': 3 * step_s, 'segment': step_s,
         'levels': [[1, 1], [-1, -1], [0, 0]], 'amplitude': amplitude_deg},
        {'name': 'steps_opposite', 'kind': 'steps', 'duration': 3 * step_s, 'segment': step_s,
         'levels': [[1, -1], [-1, 1], [0, 0]], 'amplitude': amplitude_deg},
    ]


def target(phase, t, index):
    """(degrees, degrees/s) for the index-th tested axis at t seconds into phase."""
    if phase['kind'] == 'hold':
        return 0.0, 0.0
    if phase['kind'] == 'sine':
        a, w = phase['amplitude'], 2 * math.pi * phase['hz']
        offset = index * math.pi / 2  # axes 90 degrees apart, so they never mirror
        ramp, ramp_rate = (t / SINE_RAMP_S, 1 / SINE_RAMP_S) if t < SINE_RAMP_S else (1.0, 0.0)
        s, c = math.sin(w * t + offset), math.cos(w * t + offset)
        return a * ramp * s, a * (ramp * w * c + ramp_rate * s)
    segment = min(int(t // phase['segment']), len(phase['levels']) - 1)
    level = phase['levels'][segment]
    return phase['amplitude'] * level[index % len(level)], 0.0


def sine_metrics(rows):
    errors = [r['error'] for r in rows if r['t'] >= SINE_RAMP_S]
    if not errors:
        return None
    return {'rms_deg': math.sqrt(sum(e * e for e in errors) / len(errors)),
            'peak_deg': max(abs(e) for e in errors), 'samples': len(errors)}


def step_metrics(rows, phase):
    results = []
    for k in range(len(phase['levels'])):
        start, end = k * phase['segment'], (k + 1) * phase['segment']
        seg = [r for r in rows if start <= r['t'] < end]
        if not seg:
            continue
        final = [r['error'] for r in seg if r['t'] >= end - STEP_FINAL_WINDOW_S]
        settle = None
        for i, r in enumerate(seg):
            if all(abs(x['error']) < SETTLE_DEG for x in seg[i:]):
                settle = r['t'] - start
                break
        results.append({'target_deg': seg[-1]['target'],
                        'final_error_deg': sum(final) / len(final) if final else None,
                        'settle_s': settle})
    return results


def evaluate(phase, rows):
    if phase['kind'] == 'hold':
        return {'peak_deg': max((abs(r['error']) for r in rows), default=None)}
    if phase['kind'] == 'sine':
        return sine_metrics(rows)
    return {'steps': step_metrics(rows, phase)}


def verdict(results):
    """Compare phase metrics with GOALS; returns a list of human-readable misses."""
    misses = []
    for axis, phases in results.items():
        sine = phases.get('sine')
        if sine and sine['rms_deg'] > GOALS['sine_rms_deg']:
            misses.append(f'axis {axis} sine RMS {sine["rms_deg"]:.2f} deg')
        for name in ('steps_same', 'steps_opposite'):
            for step in (phases.get(name) or {}).get('steps', []):
                err, settle = step['final_error_deg'], step['settle_s']
                if err is None or abs(err) > GOALS['step_final_deg']:
                    misses.append(f'axis {axis} {name} to {step["target_deg"]:+.0f} deg: final error {err}')
                if settle is None or settle > GOALS['step_settle_s']:
                    misses.append(f'axis {axis} {name} to {step["target_deg"]:+.0f} deg: settle {settle}')
    return misses


def print_plan(args, axes, profiles, phases):
    print('Two-axis simultaneous test (preview; add --run to move the motors)\n')
    for axis, name in zip(axes, profiles):
        pins = BOARD_PINS[args.board][axis]
        print(f'Axis {axis}: {PROFILES[name]["label"]}')
        print(f'  Mini IN1 {pins["IN1"]}, IN2 {pins["IN2"]}, IN3 {pins["IN3"]}, EN {pins["EN"]}')
        print(f'  Encoder {pins["encoder"]}')
    print('\nPhases (run on all tested axes at once):')
    for p in phases:
        extra = ''
        if p['kind'] == 'sine':
            extra = f' ±{p["amplitude"]:g}°, {p["hz"]:g} Hz, axes 90° apart'
        elif p['kind'] == 'steps':
            extra = f' ±{p["amplitude"]:g}°, {p["segment"]:g} s per level, levels {p["levels"]}'
        print(f'  {p["name"]:<15} {p["duration"]:4.1f} s{extra}')
    print(f'\nGoals: {GOALS}. Calibration runs first on any axis without a saved one'
          f'{" (forced by --recalibrate)" if args.recalibrate else ""}.')


def run(args, axes, profiles, phases):
    from stm32h7_driver import DriverError, GimbalDriver
    out = Path(args.output) if args.output else (
        Path(__file__).resolve().parent / 'logs' / datetime.now().strftime('two-axis-%Y%m%d-%H%M%S'))
    out.mkdir(parents=True, exist_ok=False)
    rows, results, report = [], {a: {} for a in axes}, {'axes': axes, 'profiles': profiles, 'phases': phases}
    try:
        with GimbalDriver(args.port) as gimbal:
            report['info'] = gimbal.command('INFO', expected='INFO')
            for axis, name in zip(axes, profiles):
                print(f'Setting up axis {axis} ({name})…')
                gimbal.setup_motor(axis, name, recalibrate=args.recalibrate)
            for axis in axes:
                gimbal.enable(axis)
            # Every motion is around where each axis rests (e.g. 0, 90, 45 deg on
            # the rig), not around 0: setup reads the rest angle, not zero.
            fb0 = gimbal.positions()
            center = {a: fb0[a - 1]['position'] for a in axes}
            report['center_deg'] = {a: round(math.degrees(c), 3) for a, c in center.items()}
            period = 1.0 / LOOP_HZ
            for phase in phases:
                print(f'Phase {phase["name"]}…')
                per_axis = {a: [] for a in axes}
                start = time.perf_counter()
                tick = 0
                while True:
                    t = time.perf_counter() - start
                    if t >= phase['duration']:
                        break
                    goals = [target(phase, t, i) for i in range(len(axes))]
                    values = [None, None, None]
                    rates = [None, None, None]
                    for axis, (deg, rate) in zip(axes, goals):
                        values[axis - 1] = center[axis] + math.radians(deg)
                        rates[axis - 1] = math.radians(rate)
                    gimbal.targets(*values, rates=rates)
                    sent = time.perf_counter()
                    feedback = gimbal.positions()
                    t_meas = (sent + time.perf_counter()) / 2 - start
                    row = {'phase': phase['name'], 't': round(t_meas, 4)}
                    for i, axis in enumerate(axes):
                        fb = feedback[axis - 1]
                        if fb['fault'] != 'NONE' or not fb['enabled']:
                            raise DriverError(f'axis {axis} stopped: fault={fb["fault"]} enabled={fb["enabled"]}')
                        goal = target(phase, t_meas, i)[0]
                        pos = math.degrees(fb['position'] - center[axis])   # relative to rest
                        per_axis[axis].append({'t': t_meas, 'target': goal, 'error': pos - goal})
                        row[f'axis{axis}_target_deg'] = round(goal, 4)
                        row[f'axis{axis}_pos_deg'] = round(pos, 4)
                        row[f'axis{axis}_vel_dps'] = round(math.degrees(fb['velocity']), 3)
                    rows.append(row)
                    tick += 1
                    time.sleep(max(0.0, start + tick * period - time.perf_counter()))
                for axis in axes:
                    results[axis][phase['name']] = evaluate(phase, per_axis[axis])
            gimbal.targets(*[center[a] if a in axes else None for a in (1, 2, 3)])
            time.sleep(0.5)
            report['status'] = {a: {k: v for k, v in gimbal.status(a).items()
                                    if k in ('fault', 'loop_us', 'worst_us', 'i2c_errors', 'encoder', 'mag',
                                             'enc_misses', 'enc_rejects', 'enc_gap_max_us', 'bus_resets')}
                                for a in axes}
            report['outcome'] = 'completed'
    except (DriverError, OSError, RuntimeError) as exc:
        report['outcome'] = 'aborted'
        report['reason'] = str(exc)
    report['results'] = results
    report['misses'] = verdict(results) if report['outcome'] == 'completed' else None
    with open(out / 'samples.csv', 'w', newline='') as f:
        fields = sorted({k for r in rows for k in r}, key=lambda k: (k not in ('phase', 't'), k))
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    (out / 'result.json').write_text(json.dumps(report, indent=1, default=str))
    return report, out


def summarize(report, out):
    print(f'\nOutcome: {report["outcome"]}' + (f' ({report["reason"]})' if report.get('reason') else ''))
    for axis, phases in report['results'].items():
        sine = phases.get('sine') or {}
        hold = phases.get('hold') or {}
        print(f'Axis {axis}: hold peak {hold.get("peak_deg", float("nan")):.2f}°, '
              f'sine RMS {sine.get("rms_deg", float("nan")):.2f}° (peak {sine.get("peak_deg", float("nan")):.2f}°)')
        for name in ('steps_same', 'steps_opposite'):
            for s in (phases.get(name) or {}).get('steps', []):
                err = s['final_error_deg']
                print(f'  {name:<15} to {s["target_deg"]:+6.1f}°: final error '
                      f'{"—" if err is None else format(err, "+.2f") + "°"}, '
                      f'settle {"—" if s["settle_s"] is None else format(s["settle_s"], ".2f") + " s"}')
    for axis, status in (report.get('status') or {}).items():
        print(f'Axis {axis} status: {status}')
    if report.get('misses') is not None:
        print('All goals met.' if not report['misses'] else 'Missed goals:\n  ' + '\n  '.join(report['misses']))
    print(f'Saved {out}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='COM5')
    parser.add_argument('--board', choices=sorted(BOARD_PINS), default='teensy41',
                        help='board whose pins the preview lists')
    parser.add_argument('--axes', default='1,2,3', help='two or three axes, e.g. 1,2,3 (default) or 1,3')
    parser.add_argument('--profiles', help='motor profile per axis, default from motor_profiles.AXIS_PROFILES')
    parser.add_argument('--amplitude-deg', type=float, default=20)
    parser.add_argument('--hz', type=float, default=0.5)
    parser.add_argument('--sine-s', type=float, default=8)
    parser.add_argument('--step-s', type=float, default=1.5)
    parser.add_argument('--recalibrate', action='store_true', help='recalibrate even with a saved calibration')
    parser.add_argument('--output', help='new directory for results')
    parser.add_argument('--run', action='store_true', help='actually move the motors')
    args = parser.parse_args()
    try:
        axes = parse_axes(args.axes)
        profiles = args.profiles.split(',') if args.profiles else [AXIS_PROFILES[a] for a in axes]
        if len(profiles) != len(axes) or any(p not in PROFILES for p in profiles):
            raise ValueError(f'Give one profile per axis from: {", ".join(PROFILES)}')
        phases = build_phases(args.amplitude_deg, args.hz, args.sine_s, args.step_s)
    except ValueError as exc:
        parser.error(str(exc))
    print_plan(args, axes, profiles, phases)
    if args.run:
        summarize(*run(args, axes, profiles, phases))


if __name__ == '__main__':
    main()
