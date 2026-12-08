#!/usr/bin/env python3
"""One entry point for bounded, logged gimbal characterization on firmware 11.

Without --run this prints a plan and never opens a serial port.
"""
import argparse
import csv
from dataclasses import dataclass, asdict
import html
import json
import math
from pathlib import Path
import statistics
import threading
import time

from autotune import Bench, BenchError, noise_metrics
from stress_metrics import RPM_PER_RAD_S, analyse
from motor_profiles import SUPPLY_V

ROOT = Path(__file__).resolve().parent


@dataclass
class Settings:
    port: str = 'COM5'
    axis: int = 1
    supply: float = SUPPLY_V   # the rig's 20 V supply; CONFIG must match it
    poles: int = 11
    max_voltage: float = 3.0
    max_rpm: float = 120.0
    angle_deg: float = 30.0
    repeats: int = 3
    allow_weak: bool = False
    quick: bool = False
    tests: str = 'pid,rpm,position,snap,sine'
    manual_hold: bool = False
    hold_ms: int = 15000
    hold_burst: bool = False
    confirm_extended: bool = False
    output: str = ''

    def validate(self):
        numbers = (self.supply, self.max_voltage, self.max_rpm, self.angle_deg)
        if not all(math.isfinite(v) for v in numbers):
            raise ValueError('Settings must be finite numbers')
        if not (8 <= self.supply <= 30 and 1 <= self.poles <= 64 and self.axis in (1, 2, 3)):
            raise ValueError('Invalid supply, pole-pair count, or axis')
        if not (1 <= self.max_voltage <= min(5, self.supply / math.sqrt(3))):
            raise ValueError('Voltage must be 1..5 V and within PWM headroom')
        if self.max_voltage <= 3 and self.max_voltage > self.supply * .5 / math.sqrt(3):
            raise ValueError('Normal HALF drive has insufficient PWM headroom at this supply voltage')
        if not (1 <= self.max_rpm <= 700 and 1 <= self.angle_deg <= 180):
            raise ValueError('RPM must be 1..700 and position amplitude 1..180 degrees')
        if not (1 <= self.repeats <= 10 and 500 <= self.hold_ms <= 30000):
            raise ValueError('Repeats must be 1..10; holding duration 500..30000 ms')
        if self.hold_burst and (not self.manual_hold or self.hold_ms != 15000 or self.max_voltage <= 3):
            raise ValueError('--hold-burst requires --manual-hold, a 15000 ms window and --max-voltage above 3')
        if not set(self.tests.split(',')) <= {'pid', 'rpm', 'position', 'snap', 'sine', 'noise'}:
            raise ValueError('Unknown test name')
        return self

    @property
    def extended(self):
        return self.max_voltage > 3 or self.max_rpm > 120


def plan(settings):
    settings.validate()
    voltage_levels = sorted(set(v for v in (1., 1.5, 2., 2.5, 3., 3.4, 4., 5., settings.max_voltage)
                                if v <= settings.max_voltage))
    rpms = sorted(set(v for v in (5., 10., 20., 40., 60., 90., 120., 180., 240., 300., 450., 600., settings.max_rpm)
                      if v <= settings.max_rpm))
    if settings.quick:
        voltage_levels = sorted(set((1., settings.max_voltage)))
        rpms = sorted(set((min(10., settings.max_rpm), min(30., settings.max_rpm), settings.max_rpm)))
    return dict(settings=asdict(settings), voltage_levels=voltage_levels, rpm_targets=rpms,
                extended_confirmation_required=settings.extended,
                drive_mode='FULL' if settings.max_voltage > 3 else 'HALF',
                torque_measurement='unavailable_without_measured_force_and_lever_arm',
                inertia_measurement='unavailable_without_known_torque_or_added_inertia_experiment',
                position_measurement='relative_to_the_same_AS5600_not_independent_absolute_accuracy')


class StressRunner:
    def __init__(self, settings, on_message=print, on_confirm=None, on_sample=None):
        self.settings = settings.validate()
        self.on_message = on_message
        self.on_confirm = on_confirm
        self.on_sample = on_sample
        self.stop_event = threading.Event()
        self.bench = None
        self.last_high_end = 0
        self.pid = (.2, .5, 20.)
        self.accepted_pid = self.pid
        self.directory = None
        self.report = dict(outcome='incomplete', plan=plan(settings), tests=[], selected_pid=None,
                           max_tested_tracking_rpm=None, torque_Nm=None, inertia_kg_m2=None,
                           limits=['No current, supply-voltage, temperature, or torque sensor is connected.',
                                   'Position and speed use the same weak-field AS5600; no external accuracy reference.',
                                   'Highest passing RPM is a setup-specific tested result, not the motor mechanical limit.'])

    def say(self, message):
        self.on_message(message)

    def cancel(self):
        self.stop_event.set()
        if self.bench is not None:
            try:
                self.bench.link.send('ESTOP')
            except Exception:
                pass

    def check(self):
        if self.stop_event.is_set():
            raise BenchError('Stopped by operator')

    def pause(self, seconds):
        if self.stop_event.wait(max(0, seconds)):
            self.check()

    def command(self, line, expected=None):
        self.check()
        return self.bench.command(line, expected)

    def save(self):
        if self.directory is not None:
            (self.directory / 'result.json').write_text(json.dumps(self.report, indent=2, allow_nan=False) + '\n')

    def confirm(self, message):
        self.check()
        if self.on_confirm is not None:
            accepted = self.on_confirm(message)
        else:
            accepted = input(message + '\nType RUN to continue: ').strip() == 'RUN'
        if not accepted:
            raise BenchError('Operator declined the next test')

    def apply_pid(self, p, integral, position):
        axis = self.settings.axis
        self.command(f'PID {axis} VEL {p} {integral} 0 1000')
        self.command(f'PID {axis} POS {position} 0 0 0')
        self.pid = (p, integral, position)

    def test(self, profile, amplitude, voltage, duration, stage, frequency=1, reference_speed=None,
             travel=None, speed_abort=None, motion_guard=True):
        self.check()
        axis = self.settings.axis
        high = voltage > 3
        if not motion_guard and (profile != 'HOLD' or high):
            raise ValueError('Disabling the motion guard requires a timed HOLD at or below 3 V')
        if high:
            duration = min(duration, 2000)
        self.pause(max(.25, self.last_high_end + 5.15 - time.monotonic()))
        pos = profile not in ('SPEED', 'REV')
        reference_speed = reference_speed or (max(.5, abs(amplitude)) if not pos else 4.)
        self.command(f'LIMIT {axis} {voltage} {reference_speed} 1.0')
        if motion_guard:
            travel = travel or (max(1., abs(amplitude) * 2.5) if pos else max(4., abs(amplitude) * duration / 1000 * 1.5 + 2))
            speed_abort = speed_abort or min(100, max(8., reference_speed * 1.7))
            self.command(f'GUARD {axis} {min(500, travel)} {speed_abort}')
        self.command(f'ZERO {axis}')
        self.bench.stage = stage
        with self.bench.lock:
            offset = len(self.bench.samples)
        self.command(f'STREAM {axis} 50 {duration + 500}')
        self.say(f'{stage}: {profile}, {voltage:g} V, {duration / 1000:g} s')
        option = frequency if motion_guard else 'NO_MOTION_GUARD'
        self.command(f'TEST {axis} {profile} {amplitude} {duration} {option}')
        release_timer = None
        if profile == 'HOLD':
            if high:
                self.say('BURST STARTS — apply gentle pressure now. The motor stops at the deadline.')
            else:
                self.say('HOLD WINDOW STARTS — gently twist and release now.')
                release_timer = threading.Timer(duration / 2000, lambda: self.say('RELEASE NOW — leave the rotor free for the rest of the window.'))
                release_timer.daemon = True
                release_timer.start()
        try:
            self.bench.wait(f'EVENT TEST {axis} DONE', duration / 1000 + 3)
            self.bench.wait(f'EVENT STREAM {axis} DONE', 2)
        except (Exception, KeyboardInterrupt) as exc:
            try:
                self.bench.link.send('ESTOP')
            except Exception:
                pass
            with self.bench.lock:
                partial = list(self.bench.samples[offset:])
            metrics = None
            try:
                metrics = analyse(partial, axis, profile, voltage, amplitude, duration, frequency, require_complete=False)
            except (BenchError, ValueError):
                pass
            self.report['tests'].append(dict(stage=stage, profile=profile, amplitude=amplitude,
                                             duration_ms=duration, motion_guard=motion_guard,
                                             outcome='aborted', reason=str(exc), metrics=metrics))
            self.save()
            raise
        finally:
            if release_timer:
                release_timer.cancel()
        if high:
            self.last_high_end = time.monotonic()
        with self.bench.lock:
            samples = list(self.bench.samples[offset:])
        status = self.command(f'STATUS {axis}', expected=f'STATUS {axis} ')
        if 'enabled=0 ' not in status or 'fault=NONE ' not in status:
            raise BenchError('Test did not finish disabled without fault')
        result = analyse(samples, axis, profile, voltage, amplitude, duration, frequency)
        entry = dict(stage=stage, profile=profile, amplitude=amplitude, duration_ms=duration,
                     frequency_hz=frequency, reference_speed_rad_s=reference_speed,
                     motion_guard=motion_guard, metrics=result)
        self.report['tests'].append(entry)
        self.save()
        if result['unstable']:
            self.say('Response was unstable; this candidate will not be escalated.')
        return result

    def tune(self):
        voltage = min(2.5, self.settings.max_voltage)
        speed = min(2., self.settings.max_rpm / RPM_PER_RAD_S)
        candidates = [(0.2, 0.5), (0.2, 1.0), (0.3, 0.5), (0.2, 2.0)]
        if self.settings.quick:
            candidates = candidates[:2]
        best = None
        for p, integral in candidates:
            self.apply_pid(p, integral, 20)
            result = self.test('REV', speed, voltage, 6000, f'pid_velocity_{p}_{integral}')
            if not result['unstable'] and result['tracking_pass']:
                if best is None or result['score'] < best[0]:
                    best = (result['score'], p, integral)
            if result['unstable']:
                raise BenchError('Velocity oscillation detected during gain search')
        if best is None:
            self.apply_pid(.2, .5, 20)
            raise BenchError('No velocity candidate met the tracking tolerances in both directions')
        best_position = None
        for position in ((12., 20.) if self.settings.quick else (8., 12., 20., 28.)):
            self.apply_pid(best[1], best[2], position)
            result = self.test('STEP', math.radians(5), 1., 4000, f'pid_position_{position}', reference_speed=.5)
            if not result['unstable'] and result['tracking_pass']:
                if best_position is None or result['score'] < best_position[0]:
                    best_position = result['score'], position
            if result['unstable']:
                raise BenchError('Position oscillation detected during gain search')
        if best_position is None:
            self.apply_pid(best[1], best[2], 20)
            raise BenchError('No position candidate settled; further stress tests were not run')
        self.apply_pid(best[1], best[2], best_position[1])
        confirmation = self.test('STEP', -math.radians(5), 1., 4000,
                                 'pid_independent_negative_confirmation', reference_speed=.5)
        if not confirmation['tracking_pass'] or confirmation['unstable']:
            raise BenchError('Independent PID confirmation did not pass')
        low_speed = None
        if speed > .8:
            low = self.test('REV', .8, voltage, 6000, 'pid_low_speed_characterization')
            if low['unstable']:
                raise BenchError('Velocity oscillation detected during low-speed check')
            low_speed = low['tracking_pass']
            if not low_speed:
                self.say('Low-speed tracking at 7.64 RPM fell outside tolerance. See the recorded trace.')
        self.report['selected_pid'] = dict(velocity_P=self.pid[0], velocity_I=self.pid[1], velocity_D=0,
                                           velocity_ramp=1000, position_P=self.pid[2], filter_s=.02,
                                           velocity_tuning_target_rpm=speed * RPM_PER_RAD_S,
                                           low_speed_tracking_pass=low_speed,
                                           validation='Unloaded reversal at the tuning target and 5 degree position steps')
        self.accepted_pid = self.pid
        self.save()

    def rpm_sweep(self):
        p = self.report['plan']
        highest = None
        selected_pid = self.report['selected_pid'] or {}
        # A pair of very low-speed misses does not rule out the operating
        # point that passed the gain search. Test at least through that point.
        tuning_rpm = selected_pid.get('velocity_tuning_target_rpm', 0)
        for voltage in p['voltage_levels']:
            voltage_result = dict(voltage_V=voltage, highest_passing_target_rpm=None)
            self.report.setdefault('rpm_capability_by_voltage', []).append(voltage_result)
            if voltage > 3:
                self.confirm(f'Next voltage stage: {voltage:g} V, up to {self.settings.max_rpm:g} RPM. '
                             'Inspect the stopped motor/driver for heating before continuing. '
                             'Higher-voltage bursts last at most 2 seconds.')
            misses = 0
            for rpm in p['rpm_targets']:
                duration = 1800 if self.settings.quick or voltage > 3 else (6000 if rpm <= 20 else 3000)
                result = self.test('REV', rpm / RPM_PER_RAD_S, voltage, duration,
                                   f'rpm_{voltage:g}V_{rpm:g}RPM')
                if result['unstable']:
                    raise BenchError('Speed oscillation detected; sweep stopped')
                if result['tracking_pass']:
                    misses = 0
                    voltage_result['highest_passing_target_rpm'] = rpm
                    if highest is None or rpm > highest['target_rpm']:
                        highest = dict(target_rpm=rpm, voltage_V=voltage,
                                       measured_segments=result['speed_segments'])
                        self.report['max_tested_tracking_rpm'] = highest
                        self.save()
                else:
                    misses += 1
                    self.say(f'{rpm:g} RPM did not meet tracking tolerance at {voltage:g} V.')
                    if misses >= 2 and rpm >= tuning_rpm:
                        break
        self.report['max_tested_tracking_rpm'] = highest
        self.save()

    def position_tests(self):
        values = []
        repeats = 1 if self.settings.quick else self.settings.repeats
        voltage = min(3, self.settings.max_voltage)
        for cycle in range(repeats):
            for sign in (1, -1):
                result = self.test('STEP', sign * math.radians(self.settings.angle_deg), voltage,
                                   4000, f'position_{cycle}_{sign}', reference_speed=4)
                values.extend(m['terminal_mean_error_deg'] for m in result['moves'])
                if result['unstable']:
                    raise BenchError('Position response unstable')
        self.report['position_repeatability'] = dict(
            terminal_error_std_deg=statistics.pstdev(values) if len(values) > 1 else 0,
            terminal_error_peak_deg=max(map(abs, values)),
            definition='Dispersion of terminal errors across bidirectional moves and returns; same encoder reference')

    def manual_hold(self):
        if self.settings.hold_burst:
            burst_voltage = self.settings.max_voltage
            self.confirm(f'Compare 8 seconds at 3 V, 5 seconds disabled, and 2 seconds at up to {burst_voltage:g} V. '
                         'Release during the pause. Both holds have a 60 degree travel trip and 10 rad/s measured-speed trip. '
                         'Use a gentle twist once each hold starts.')
            self.test('HOLD', 0, 3, 8000, 'manual_hold_reference', reference_speed=5,
                      travel=math.radians(60), speed_abort=10)
            self.say('MOTOR DISABLED — release and leave the rotor free until BURST STARTS.')
            self.pause(5)
            self.test('HOLD', 0, burst_voltage, 2000, 'manual_hold_burst', reference_speed=5,
                      travel=math.radians(60), speed_abort=10)
            self.say('BURST ENDED — motor disabled.')
            return
        voltage = min(3, self.settings.max_voltage)
        self.confirm(f'Manual holding window: {self.settings.hold_ms / 1000:g} seconds at up to {voltage:g} V. '
                     'When HOLD WINDOW STARTS appears, gently twist and release the rotor, then leave it free. '
                     'Travel and measured speed trips are disabled for this hold. '
                     'Applied hand torque is not measured.')
        self.test('HOLD', 0, voltage, self.settings.hold_ms, 'manual_hold', reference_speed=2, motion_guard=False)
        self.say('HOLD WINDOW ENDED — motor disabled.')

    def run(self):
        settings = self.settings
        if settings.extended and not settings.confirm_extended and not (settings.hold_burst and settings.tests == 'noise'):
            self.confirm(f'EXTENDED TEST PLAN: up to {settings.max_voltage:g} V and {settings.max_rpm:g} RPM, '
                         'bare rotor with unrestricted rotation. Current, temperature and torque are unmeasured. '
                         'Keep clear of the rotating part. Confirm this exact test range.')
        self.directory = Path(settings.output) if settings.output else ROOT / 'logs' / time.strftime('stress-suite-%Y%m%d-%H%M%S')
        self.directory.mkdir(parents=True, exist_ok=False)
        self.save()
        try:
            self.bench = Bench(settings.port, settings.axis, self.directory)
            if self.bench.capabilities.get('stress') != '1' or self.bench.capabilities.get('version') not in ('11', '12'):
                raise BenchError('Stress suite requires firmware 11; flash the project first')
            if settings.manual_hold and not settings.hold_burst and self.bench.capabilities.get('hold_motion_guard_optout') != '1':
                raise BenchError('Flash the updated firmware to run hand HOLD without travel or speed trips')
            self.report['firmware_info'] = self.bench.info
            if self.on_sample:
                original = self.bench.on_line
                def on_line(line):
                    original(line)
                    if line.startswith('DATA '):
                        from autotune import parse_sample
                        self.on_sample(parse_sample(line))
                self.bench.link.on_line = on_line
            axis = settings.axis
            for command in ('CLEARSTOP', f'ALLOWWEAK {axis} {"ON" if settings.allow_weak else "OFF"}',
                            f'CLEAR {axis}', f'LIMIT {axis} 1 .5 1', f'CONFIG {axis} {settings.supply} {settings.poles}',
                            f'POWER {axis} {"FULL" if settings.max_voltage > 3 else "HALF"}',
                            f'SENSOR_DT {axis} .005', f'FILTER {axis} .02', f'MODE {axis} POS'):
                self.command(command)
            self.apply_pid(.2, .5, 20)
            self.say('Checking the encoder with motor power disabled; leave the rotor still.')
            self.report['noise'] = self.bench.noise()
            if not self.report['noise']['acceptable']:
                raise BenchError('Disabled encoder noise gate failed')
            tests = set(settings.tests.split(','))
            if tests == {'noise'} and not settings.manual_hold:
                self.report['outcome'] = 'noise_only'
                return self.report
            persistent = self.bench.capabilities.get('saved_calibration') == '1'
            loaded = False
            if persistent:
                try:
                    self.command(f'LOAD_CAL {axis}')
                    loaded = True
                    self.say('Loaded saved electrical calibration.')
                except BenchError as exc:
                    if str(exc) != 'ERR NO_SAVED_CAL':
                        raise
            if not loaded:
                self.say('CALIBRATION — keep the rotor free; alignment uses 1 V.')
                self.command(f'CAL {axis}')
                self.bench.wait(f'EVENT CAL {axis} DONE', 7)
                if persistent:
                    self.command(f'SAVE_CAL {axis}')
            self.command(f'ZERO {axis}')
            if 'pid' in tests:
                self.tune()
            if 'position' in tests:
                self.position_tests()
            if 'snap' in tests:
                result = self.test('SNAP', math.radians(settings.angle_deg), min(3, settings.max_voltage),
                                   4000, 'rotation_snap', reference_speed=6, speed_abort=15)
                if result['unstable']:
                    raise BenchError('Snap response unstable')
            if 'sine' in tests:
                for frequency in ((.5,) if settings.quick else (.25, .5, 1., 2.)):
                    amplitude = math.radians(min(10, settings.angle_deg))
                    self.test('SINE', amplitude, min(3, settings.max_voltage), 6000,
                              f'gimbal_sine_{frequency}Hz', frequency=frequency, reference_speed=6, speed_abort=15)
            if 'rpm' in tests:
                self.rpm_sweep()
            if settings.manual_hold:
                self.manual_hold()
            self.report['outcome'] = 'completed'
        except (Exception, KeyboardInterrupt) as exc:
            self.report['outcome'] = 'aborted'
            self.report['reason'] = str(exc) or 'Interrupted'
            self.say('STOPPED: ' + self.report['reason'])
        finally:
            if self.bench:
                # Restore the accepted controller while stopped, not a rejected gain.
                try:
                    self.bench.command('ESTOP')
                    self.bench.command(f'LIMIT {settings.axis} {min(3, settings.max_voltage)} .5 1')
                    self.bench.command(f'PID {settings.axis} VEL {self.accepted_pid[0]} {self.accepted_pid[1]} 0 1000')
                    self.bench.command(f'PID {settings.axis} POS {self.accepted_pid[2]} 0 0 0')
                    self.bench.command(f'MODE {settings.axis} POS')
                except Exception:
                    pass
                self.bench.close()
            self.save()
            write_report(self.directory, self.report)
            self.say('Results: ' + str(self.directory.resolve()))
        return self.report


def trace_svg(rows, profile):
    if not rows:
        return ''
    mode = 'vel' if profile in ('SPEED', 'REV') else 'pos'
    scale = RPM_PER_RAD_S if mode == 'vel' else 180 / math.pi
    values = [(r['ms'], r[mode] * scale, r['target'] * scale) for r in rows]
    lo = min(min(y, z) for _, y, z in values)
    hi = max(max(y, z) for _, y, z in values)
    spread = max(hi - lo, .1)
    lo -= spread * .1
    hi += spread * .1
    t0, t1 = values[0][0], values[-1][0]
    def points(column):
        return ' '.join(f'{40 + (v[0] - t0) / max(t1 - t0, 1) * 820:.1f},{220 - (v[column] - lo) / (hi - lo) * 190:.1f}' for v in values)
    return (f'<svg viewBox="0 0 900 250" role="img" aria-label="Target and measured trace">'
            '<rect x="40" y="30" width="820" height="190" fill="#111c2b"/>'
            f'<polyline fill="none" stroke="#f4ba50" stroke-width="2" points="{points(2)}"/>'
            f'<polyline fill="none" stroke="#5ad4d0" stroke-width="1.8" points="{points(1)}"/>'
            f'<text x="40" y="245" fill="#c9d6e5">0–{(t1-t0)/1000:.2f} s · {"RPM" if mode == "vel" else "degrees"} · target gold / measured teal</text>'
            f'<text x="2" y="35" fill="#c9d6e5">{hi:.1f}</text><text x="2" y="220" fill="#c9d6e5">{lo:.1f}</text></svg>')


def write_report(directory, report):
    grouped = {}
    trace = directory / 'telemetry.csv'
    if trace.exists():
        with trace.open(newline='') as f:
            for r in csv.DictReader(f):
                grouped.setdefault(r['stage'], []).append({k: float(v) for k, v in r.items() if k != 'stage'})
    sections = []
    table_rows = []
    for test in report['tests']:
        m = test['metrics'] or {}
        tracking = 'aborted' if test.get('outcome') == 'aborted' else ('pass' if m.get('tracking_pass') else 'see trace')
        table_rows.append('<tr><td>' + html.escape(test['stage']) + '</td><td>' + tracking + '</td><td>'
                          + html.escape(str(m.get('voltage_limit_V', '—'))) + '</td><td>'
                          + html.escape(str(round(m['terminal_error_deg'], 3) if 'terminal_error_deg' in m else '—')) + '</td></tr>')
        metrics = html.escape(json.dumps(test, indent=2))
        sections.append(f'<details><summary>{html.escape(test["stage"])}</summary>'
                        + trace_svg(grouped.get(test['stage'], []), test['profile'])
                        + f'<pre>{metrics}</pre></details>')
    summary = {k: v for k, v in report.items() if k not in ('tests', 'plan')}
    document = ('<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">'
                '<title>Gimbal bench results</title><style>body{max-width:1050px;margin:35px auto;padding:20px;background:#0b1421;'
                'color:#dae5f2;font:16px system-ui}h1{color:#5ad4d0}details{padding:16px;margin:12px 0;background:#172337;'
                'border-radius:10px}summary{cursor:pointer}pre{white-space:pre-wrap;overflow-wrap:anywhere;font-size:13px}'
                'svg{width:100%;margin-top:15px}p{line-height:1.5}</style><h1>Gimbal bench results</h1>'
                '<p>Encoder-relative unloaded measurements. Torque, inertia, temperature and current were not measured. '
                'Expand each test to view its target and measured trace.</p>'
                '<table style="width:100%;text-align:left"><tr><th>Test</th><th>Result</th><th>Voltage cap V</th><th>Terminal error °</th></tr>'
                + ''.join(table_rows) + '</table>'
                + f'<details open><summary>Run summary and measurement limits</summary><pre>{html.escape(json.dumps(summary, indent=2))}</pre></details>'
                + ''.join(sections) + '</html>')
    (directory / 'report.html').write_text(document, encoding='utf-8')


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default='COM5')
    p.add_argument('--axis', type=int, choices=(1, 2, 3), default=1)
    p.add_argument('--supply', type=float, default=SUPPLY_V)
    p.add_argument('--poles', type=int, default=11)
    p.add_argument('--max-voltage', type=float, default=3.)
    p.add_argument('--max-rpm', type=float, default=120.)
    p.add_argument('--angle-deg', type=float, default=30.)
    p.add_argument('--repeats', type=int, default=3)
    p.add_argument('--tests', default='pid,rpm,position,snap,sine')
    p.add_argument('--allow-weak', action='store_true')
    p.add_argument('--quick', action='store_true')
    p.add_argument('--manual-hold', action='store_true')
    p.add_argument('--hold-ms', type=int, default=15000)
    p.add_argument('--hold-burst', action='store_true',
                   help='Compare an 8 s hold at 3 V, 5 s disabled and a 2 s guarded hold at --max-voltage')
    p.add_argument('--confirm-extended', action='store_true', help='Explicit approval of the stated extended range; stage heat checks still prompt')
    p.add_argument('--output', default='')
    p.add_argument('--run', action='store_true', help='Authorize calibration and motor motion')
    p.add_argument('--gui', action='store_true')
    return p


def main():
    p = parser()
    args = p.parse_args()
    if args.gui:
        from control_gui import launch_gui
        launch_gui(args.port)
        return 0
    values = vars(args).copy()
    run = values.pop('run')
    values.pop('gui')
    try:
        settings = Settings(**values).validate()
    except ValueError as exc:
        p.error(str(exc))
    if not run:
        print(json.dumps(plan(settings), indent=2))
        print('Plan only. Add --run to calibrate and move the motor.')
        return 0
    runner = StressRunner(settings)
    try:
        report = runner.run()
    except (EOFError, KeyboardInterrupt, BenchError, OSError) as exc:
        runner.cancel()
        print('Stopped:', str(exc) or 'Interrupted')
        return 1
    return 0 if report['outcome'] in ('completed', 'noise_only') else 1


if __name__ == '__main__':
    raise SystemExit(main())
