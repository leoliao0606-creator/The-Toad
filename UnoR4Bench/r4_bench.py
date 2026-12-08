#!/usr/bin/env python3
"""GM5208 bench runner for the UNO R4 WiFi firmware in this folder.

    python r4_bench.py probe                       # encoder + board check, nothing moves
    python r4_bench.py calibrate                   # alignment + open-loop linearity sweep, saves to EEPROM
    python r4_bench.py speed --max 30              # speed sweep: max speed and back-EMF constant
    python r4_bench.py pid                         # step-response sweep over PID gains, applies the best
    python r4_bench.py osc --deg 360 --cycles 5    # back-and-forth full-turn oscillations
    python r4_bench.py hold                        # holding stiffness, voltage ramp up to the cap
    python r4_bench.py hold --mass-g 200 --arm-mm 100   # measured holding torque with a hanging load
    python r4_bench.py all                         # probe, calibrate, speed, pid, osc

Common options: --port (auto-detects the R4), --supply (your bus volts, <= 21 V
rated), --vmax (phase-voltage cap; default and maximum = supply/sqrt(3), the most
the driver can apply at that supply). Every motion is a device-timed TEST with
travel and speed trips, the firmware's thermal budget and a 1 s heartbeat.
Results go to logs/<test>-<time>/ (samples.csv, result.json).
"""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time

for candidate in (Path(__file__).resolve().parent / '.tools' / 'python',
                  Path(__file__).resolve().parent.parent / 'Stm32H7Driver' / '.tools' / 'python'):
    if (candidate / 'serial').is_dir():
        sys.path.insert(0, str(candidate))
        break

import analysis as an  # noqa: E402

RATED_MAX_SUPPLY = 21.0
POLE_PAIRS = 7


class BenchError(RuntimeError):
    pass


class Link:
    """Line protocol over the R4's serial port, with a 250 ms heartbeat."""

    def __init__(self, port=None):
        import serial
        import serial.tools.list_ports
        if not port:
            ports = [p.device for p in serial.tools.list_ports.comports() if p.vid == 0x2341]
            if not ports:
                raise BenchError('No Arduino found; pass --port')
            port = ports[0]
        self.port = port
        self.serial = serial.Serial(port, 115200, timeout=0.05, write_timeout=0.5)
        self.lines = queue.Queue()
        self.capture = None
        self.log = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()
        time.sleep(0.3)
        self.send('')  # finish any partial line from a previous session
        self.send('ESTOP')
        time.sleep(0.4)
        self.drain()  # the ESTOP's own OK / EVENT FAULT lines
        self._beat = threading.Thread(target=self._heartbeat, daemon=True)
        self._beat.start()

    def _read(self):
        buf = b''
        while not self._stop.is_set():
            try:
                buf += self.serial.read(512)
            except Exception as exc:  # unplugged
                self.lines.put('LINK_ERROR ' + str(exc))
                return
            while b'\n' in buf:
                raw, _, buf = buf.partition(b'\n')
                line = raw.decode('ascii', 'replace').strip()
                if not line or line == 'PONG':
                    continue
                if line.startswith('DATA '):
                    sample = an.parse_data(line)
                    if sample is not None and self.capture is not None:
                        self.capture.append(sample)
                    continue
                self.log.append(line)
                self.lines.put(line)

    def _heartbeat(self):
        while not self._stop.wait(0.25):
            try:
                self.send('PING')
            except Exception:
                return

    def send(self, line):
        with self._lock:
            self.serial.write((line + '\n').encode('ascii'))

    def wait(self, prefix, timeout=3.0, ok_faults=()):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                line = self.lines.get(timeout=max(0.01, end - time.monotonic()))
            except queue.Empty:
                break
            if line.startswith(prefix):
                return line
            if line.startswith('EVENT FAULT') and any(f in line for f in ok_faults):
                continue
            if line.startswith(('ERR', 'EVENT FAULT', 'LINK_ERROR', 'EVENT TEST LIMIT', 'EVENT THERMAL')) \
                    or line.endswith('ABORTED') or 'BAD_SWEEP' in line:
                if line.endswith('ABORTED'):  # the reason (EVENT FAULT ...) follows the abort line
                    try:
                        line += ' / ' + self.lines.get(timeout=0.5)
                    except queue.Empty:
                        pass
                raise BenchError(line)
        raise BenchError(f'timed out waiting for {prefix}')

    def command(self, line, expect=None, timeout=3.0):
        self.drain()
        self.send(line)
        return self.wait(expect or 'OK ' + line.split()[0], timeout,
                         ok_faults=('ESTOP',) if line == 'ESTOP' else ())

    def drain(self):
        while True:
            try:
                self.lines.get_nowait()
            except queue.Empty:
                return

    def status(self):
        line = self.command('STATUS', expect='STATUS')
        return dict(f.split('=', 1) for f in line.split()[1:] if '=' in f)

    def run_test(self, spec, hz=50):
        """Run a device-timed TEST while streaming; returns (samples, start_pos)."""
        self.capture = []
        started = self.command(f'TEST {spec}', expect='OK TEST')
        duration = int(started.split('duration_ms=')[1].split()[0])
        start = float(started.split('start=')[1].split()[0])
        self.send(f'STREAM {hz} {duration + 400}')
        try:
            self.wait('EVENT TEST DONE', timeout=duration / 1000 + 3)
        finally:
            time.sleep(0.35)
            samples, self.capture = self.capture, None
            self.send('STREAM OFF')
        return samples, start

    def close(self):
        try:
            self.send('ESTOP')
            time.sleep(0.2)
        except Exception:
            pass
        self._stop.set()
        self.serial.close()


# ---------------------------------------------------------------- helpers ---
def out_dir(name):
    path = Path(__file__).resolve().parent / 'logs' / f'{name}-{datetime.now():%Y%m%d-%H%M%S}'
    path.mkdir(parents=True, exist_ok=False)
    return path


def save(path, result, samples=None):
    (path / 'result.json').write_text(json.dumps(result, indent=1, default=str))
    if samples:
        with open(path / 'samples.csv', 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=['run'] + list(an.FIELDS))
            writer.writeheader()
            writer.writerows(samples)
    print(f'Saved {path}')


def tag(samples, run):
    return [dict(s, run=run) for s in samples]


def vmax_for(args):
    cap = args.supply / math.sqrt(3)
    return min(args.vmax, cap) if args.vmax else cap


def prepare(link, args, vlimit, vellimit=None, guard=(20, 40), calibrated=True):
    """Clear faults, set limits and make sure a calibration is loaded."""
    for line in ('DISABLE', 'CLEAR', f'SUPPLY {args.supply:g}', f'VLIMIT {vlimit:.3f}',
                 f'VELLIMIT {vellimit or args.speed:g}', f'GUARD {guard[0]:g} {guard[1]:g}',
                 f'RES {args.ohms:g}', f'KE {args.ke:g}', 'MODE POS'):
        expect = 'OK ' + line.split()[0]
        link.command(line, expect)
    if calibrated:
        status = link.status()
        if status.get('calibrated') != '1':
            try:
                link.command('LOADCAL')
            except BenchError as exc:
                if 'NO_SAVED_CAL' not in str(exc):
                    raise
                print('No saved calibration: calibrating now (the rotor moves ~±50°)…')
                calibrate_alignment(link)
                link.command('SAVECAL')
        link.command('ZERO')


def calibrate_alignment(link):
    link.command('CAL', expect='OK CAL STARTED')
    done = link.wait('EVENT CAL DONE', timeout=60)
    fields = dict(f.split('=') for f in done.split()[3:] if '=' in f)
    print(f'  alignment: direction {fields["direction"]}, electrical zero {float(fields["zero_electric"]):.4f} rad, '
          f'pole pairs measured {fields["poles_est"]} (expected {POLE_PAIRS})')
    return fields


# ------------------------------------------------------------------ tests ---
def cmd_probe(link, args):
    print(link.command('INFO', expect='INFO'))
    try:
        link.command('CLEAR')  # re-probes the encoder; clears a SENSOR fault latched at boot
    except BenchError as exc:
        print(f'CLEAR: {exc}')
    diags = []
    for _ in range(3):
        diags.append(link.command('DIAG', expect='DIAG'))
        time.sleep(0.3)
    for d in diags:
        print(d)
    frames = [int(d.split('frames=')[1].split()[0]) for d in diags]
    ok = frames[-1] > frames[0] and 'sensor_ok=1' in diags[-1]
    status = link.status()
    print('Encoder', 'OK: frames arriving' if ok else 'NOT READING: check white->D2, red->5V, black->GND')
    print(f'Supply setting {status["supply"]} V, voltage cap {status["vlimit"]} V, calibrated={status["calibrated"]}')
    return {'encoder_ok': ok, 'diag': diags, 'status': status}


def cmd_calibrate(link, args):
    path = out_dir('calibrate')
    prepare(link, args, vlimit=vmax_for(args), calibrated=False)
    link.command(f'ALIGN {args.align:g}')
    print(f'Alignment at {args.align:g} V (rotor moves ~±{360 / POLE_PAIRS:.0f}°)…')
    first = calibrate_alignment(link)
    sweep, lin = [], None
    if args.sweep_turns > 0:
        print(f'Open-loop sweep: {args.sweep_turns:g} slow turn(s), encoder logged against the commanded angle…')
        link.capture = []
        try:
            link.command(f'OPEN {args.align:g} {args.sweep_turns:g} 12000', expect='OK OPEN')
            link.send('STREAM 50 12400')
            link.wait('EVENT OPEN DONE', timeout=15)
        except BenchError as exc:  # a mounted load may not allow a full turn
            print(f'  sweep stopped ({exc}); skipping linearity, keeping the alignment')
            link.command('CLEAR')
        time.sleep(0.3)
        sweep, link.capture = link.capture, None
        lin = an.linearity(sweep, POLE_PAIRS)
    if lin:
        print(f'  measured {lin["turns_measured"]:.3f} turns for 1 commanded (slope {lin["slope"]:+.4f}), '
              f'deviation {lin["error_rms_deg"]:.2f}° RMS / {lin["error_peak_deg"]:.2f}° peak ({lin["note"]})')
    # The open-loop sweep invalidates the alignment; redo it and save.
    second = calibrate_alignment(link)
    link.command('SAVECAL')
    drift = abs(float(first['zero_electric']) - float(second['zero_electric']))
    drift = min(drift, 2 * math.pi - drift)
    print(f'  repeatability: electrical zero changed by {math.degrees(drift):.2f}° electrical between runs. Saved to EEPROM.')
    result = {'alignment': [first, second], 'zero_repeatability_deg_electrical': math.degrees(drift),
              'linearity': lin}
    save(path, result, tag(sweep, 'open_sweep'))
    return result


def cmd_speed(link, args):
    path = out_dir('speed')
    vmax = vmax_for(args)
    prepare(link, args, vlimit=vmax, vellimit=min(60, args.max), guard=(200, min(100, args.max * 1.6 + 5)))
    link.command('MODE VEL')
    targets = [t for t in (1, 2, 4, 6, 8, 12, 16, 20, 25, 30, 35, 40, 50, 60) if t <= args.max]
    points, samples = [], []
    print(f'Speed sweep at {vmax:.2f} V cap (both directions)…')
    for w in targets:
        for sign in (1, -1):
            run, _ = link.run_test(f'SPEED {sign * w:g} 3000')
            samples += tag(run, f'{sign * w:+g}')
            p = an.steady_speed(run, sign * w)
            if p is None:
                continue
            points.append(p)
            print(f'  target {sign * w:+6.1f} rad/s -> {p["speed"]:+7.2f} rad/s ({100 * p["tracking"]:5.1f}%), '
                  f'drive {p["uq"]:+5.2f} V{"  SATURATED" if p["saturated"] else ""}')
        last = [p for p in points if abs(p['target']) == w]
        if any(p['saturated'] or p['tracking'] < 0.85 for p in last):
            print(f'  stopping: cannot hold {w} rad/s at {vmax:.2f} V')
            break
    link.command('MODE POS')
    good = [p for p in points if not p['saturated'] and p['tracking'] > 0.85]
    fit = an.back_emf_fit(good) if len(good) >= 3 else None
    best = max((abs(p['speed']) for p in points), default=0)
    print(f'Highest measured speed: {best:.1f} rad/s ({best * 60 / (2 * math.pi):.0f} rpm) at {vmax:.2f} V')
    if fit:
        free = (vmax - fit['friction_v']) / fit['ke']
        print(f'Back-EMF: Ke = {fit["ke"]:.4f} V per rad/s ({fit["kv_rpm_per_v"]:.1f} rpm/V), friction {fit["friction_v"]:.2f} V; '
              f'no-load speed limit at {vmax:.2f} V ≈ {free:.0f} rad/s')
        link.command(f'KE {fit["ke"]:.4f}')
    result = {'vlimit': vmax, 'points': points, 'back_emf': fit, 'max_speed_rad_s': best}
    save(path, result, samples)
    return result


def cmd_pid(link, args):
    path = out_dir('pid')
    vlimit = min(vmax_for(args), args.pid_volts)
    prepare(link, args, vlimit=vlimit, guard=(4, 25))
    amp = math.radians(args.step_deg)
    grid = [(vp, vi, pp) for vp in args.vel_p for vi in args.vel_i for pp in args.pos_p]
    print(f'PID sweep: {len(grid)} combinations, {args.step_deg:g}° steps at {vlimit:.2f} V…')
    rows, samples = [], []
    for vp, vi, pp in grid:
        link.command(f'PIDV {vp:g} {vi:g} 0 1000')
        link.command(f'PIDP {pp:g} 0 0')
        try:
            run, start = link.run_test(f'STEP {amp:.5f} 2500')
        except BenchError as exc:
            print(f'  vel {vp:g}/{vi:g} pos {pp:g}: stopped ({exc}); clearing')
            rows.append({'vel_p': vp, 'vel_i': vi, 'pos_p': pp, 'error': str(exc), 'cost': float('inf')})
            link.command('CLEAR')
            continue
        m = an.step_metrics(run, start, amp)
        cost = an.step_cost(m)
        rows.append({'vel_p': vp, 'vel_i': vi, 'pos_p': pp, **(m or {}), 'cost': cost})
        samples += tag(run, f'{vp:g}/{vi:g}/{pp:g}')
        if m:
            print(f'  vel {vp:g}/{vi:g} pos {pp:g}: settle {m["settle_ms"]} ms, overshoot {m["overshoot_deg"]:.2f}°, '
                  f'final {m["final_error_deg"]:+.2f}°{"  OSCILLATING" if m["oscillating"] else ""}')
    best = min(rows, key=lambda r: r['cost'])
    if math.isinf(best['cost']):
        print('No combination settled cleanly; gains left at the last tried values. Widen the grid or lower --pid-volts.')
    else:
        link.command(f'PIDV {best["vel_p"]:g} {best["vel_i"]:g} 0 1000')
        link.command(f'PIDP {best["pos_p"]:g} 0 0')
        print(f'Best: velocity P {best["vel_p"]:g} I {best["vel_i"]:g}, position P {best["pos_p"]:g} (applied; RAM only)')
    save(path, {'vlimit': vlimit, 'step_deg': args.step_deg, 'rows': rows, 'best': best}, samples)
    return best


def cmd_osc(link, args):
    path = out_dir('osc')
    amp = math.radians(args.deg)
    prepare(link, args, vlimit=vmax_for(args), vellimit=args.speed, guard=(abs(amp) + 2, min(100, max(30, args.speed * 1.8 + 5))))
    print(f'Oscillation: 0° -> {args.deg:g}° -> 0°, {args.cycles} cycles at {args.speed:g} rad/s…')
    run, start = link.run_test(f'OSC {amp:.5f} {args.speed:g} {args.cycles}')
    tr = an.tracking(run)
    ends = []
    for s in run:  # error at each dwell end-point (target held at 0 or amp)
        if s['enabled'] and abs(s['target'] - (start + amp)) < 1e-4:
            ends.append(math.degrees(s['pos'] - s['target']))
    print(f'  tracking {tr["rms_deg"]:.2f}° RMS, {tr["peak_deg"]:.2f}° peak, travel {tr["travel_deg"]:.1f}°, '
          f'peak drive {tr["peak_uq"]:.2f} V, peak speed {tr["peak_speed"]:.1f} rad/s')
    if ends:
        print(f'  end-point error at {args.deg:g}°: {sum(ends) / len(ends):+.2f}° mean')
    save(path, {'deg': args.deg, 'speed': args.speed, 'cycles': args.cycles, 'tracking': tr}, tag(run, 'osc'))
    return tr


def cmd_hold(link, args):
    path = out_dir('hold')
    vmax = vmax_for(args)
    prepare(link, args, vlimit=vmax, guard=(math.radians(120), 30))
    samples, rows = [], []
    if args.mass_g:
        load = an.load_torque(args.mass_g, args.arm_mm)
        print(f'Loaded hold: {args.mass_g:g} g at {args.arm_mm:g} mm = {load:.3f} N·m. '
              'Support the arm level at the start of each step.')
        levels = [round(vmax * f, 2) for f in (0.15, 0.25, 0.35, 0.5, 0.65, 0.8, 1.0)]
        for v in levels:
            input(f'  {v:.2f} V: hold the arm level, press Enter, then let go…')
            run, start = link.run_test(f'HOLD 3000 {v:.3f} {v:.3f}')
            d = an.hold_deflection(run, start)
            est = an.stall_torque(v, args.ke, args.ohms)
            held = d is not None and abs(d['steady_deg']) < args.tolerance
            rows.append({'volts': v, **(d or {}), 'held': held, 'model_torque_nm': est})
            samples += tag(run, f'{v:.2f}V')
            print(f'    deflection {d["steady_deg"]:+.1f}° (peak {d["peak_deg"]:.1f}°) -> '
                  f'{"HELD" if held else "slipped"}; model torque {est:.3f} N·m')
            if held:
                print(f'  Held {load:.3f} N·m at {v:.2f} V. Torque per volt ≥ {load / v:.4f} N·m/V; '
                      f'extrapolated to {vmax:.2f} V: ≥ {load / v * vmax:.3f} N·m')
                break
    else:
        print(f'Holding stiffness: voltage cap ramps 0.5 -> {vmax:.2f} V over 8 s. Twist the shaft by hand '
              'and feel it stiffen; the log records deflection against voltage.')
        run, start = link.run_test(f'HOLD 8000 0.5 {vmax:.3f}')
        samples += tag(run, 'ramp')
        for lo in range(0, 8000, 1000):
            seg = [s for s in run if s['enabled'] and lo <= s['ms'] - run[0]['ms'] < lo + 1000]
            if seg:
                peak = max(abs(s['pos'] - start) for s in seg)
                rows.append({'vlimit': seg[-1]['vlimit'], 'peak_deflection_deg': math.degrees(peak),
                             'peak_uq': max(abs(s['uq']) for s in seg)})
                print(f'  cap {seg[-1]["vlimit"]:.2f} V: peak deflection {math.degrees(peak):.1f}°, '
                      f'peak drive {rows[-1]["peak_uq"]:.2f} V')
    peak_model = an.stall_torque(vmax, args.ke, args.ohms)
    rated_model = an.stall_torque(RATED_MAX_SUPPLY / math.sqrt(3), args.ke, args.ohms)
    print(f'Model stall torque (1.5·Ke·V/R, Ke {args.ke:g}, R {args.ohms:g} Ω): {peak_model:.3f} N·m at {vmax:.2f} V; '
          f'{rated_model:.3f} N·m at the 21 V rated maximum. Measure R between two motor leads and divide by 2 '
          'for --ohms; run `speed` to measure Ke.')
    save(path, {'vmax': vmax, 'rows': rows, 'model_peak_nm': peak_model, 'model_rated_nm': rated_model}, samples)
    return rows


def cmd_all(link, args):
    if not cmd_probe(link, args)['encoder_ok']:
        raise BenchError('Encoder not reading; fix wiring before moving the motor')
    cmd_calibrate(link, args)
    cmd_speed(link, args)
    cmd_pid(link, args)
    cmd_osc(link, args)


def number_list(text):
    return [float(x) for x in text.split(',')]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('test', choices=('probe', 'calibrate', 'speed', 'pid', 'osc', 'hold', 'all'))
    parser.add_argument('--port')
    parser.add_argument('--supply', type=float, default=12.0, help='actual motor bus voltage (8-21 V)')
    parser.add_argument('--vmax', type=float, help='phase-voltage cap (default supply/sqrt(3))')
    parser.add_argument('--speed', type=float, default=8.0, help='position-move speed cap, rad/s')
    parser.add_argument('--align', type=float, default=2.0, help='calibration voltage')
    parser.add_argument('--sweep-turns', type=float, default=1.0,
                        help='calibrate: open-loop linearity sweep length (0 skips it; 0.25-4)')
    parser.add_argument('--ohms', type=float, default=7.6, help='phase resistance (line-to-line / 2)')
    parser.add_argument('--ke', type=float, default=0.23, help='back-EMF constant, V per rad/s (from `speed`)')
    parser.add_argument('--max', type=float, default=40.0, help='speed sweep: highest target, rad/s')
    parser.add_argument('--deg', type=float, default=360.0, help='osc: travel each way, degrees')
    parser.add_argument('--cycles', type=int, default=5)
    parser.add_argument('--step-deg', type=float, default=30.0)
    parser.add_argument('--pid-volts', type=float, default=6.0)
    parser.add_argument('--vel-p', type=number_list, default=[0.15, 0.3, 0.5])
    parser.add_argument('--vel-i', type=number_list, default=[3, 6, 10])
    parser.add_argument('--pos-p', type=number_list, default=[15, 30, 50])
    parser.add_argument('--mass-g', type=float)
    parser.add_argument('--arm-mm', type=float, default=100.0)
    parser.add_argument('--tolerance', type=float, default=5.0, help='hold: max steady deflection, degrees')
    args = parser.parse_args()
    if not 8 <= args.supply <= RATED_MAX_SUPPLY:
        parser.error(f'--supply must be 8-{RATED_MAX_SUPPLY:g} V (the motor is rated 3-5S)')
    link = Link(args.port)
    try:
        {'probe': cmd_probe, 'calibrate': cmd_calibrate, 'speed': cmd_speed, 'pid': cmd_pid,
         'osc': cmd_osc, 'hold': cmd_hold, 'all': cmd_all}[args.test](link, args)
    except BenchError as exc:
        print(f'STOPPED: {exc}')
        sys.exit(1)
    except KeyboardInterrupt:
        print('Interrupted: motor stopped')
        sys.exit(1)
    finally:
        link.close()


if __name__ == '__main__':
    main()
