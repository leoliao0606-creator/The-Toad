"""Optional Tk control panel. Serial and motor-test work never runs on the UI thread."""
import math
import os
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
from tkinter.scrolledtext import ScrolledText

from usb_control import MotorLink
from stress_metrics import RPM_PER_RAD_S


class ControlGUI:
    def __init__(self, root, port='COM4'):
        self.root = root
        self.link = None
        self.runner = None
        self.busy = False
        self.events = queue.Queue()
        self.closing = False
        self.last_directory = None
        self.history = []
        self.next_stream = 0
        root.title('Three Axis FOC — Gimbal bench')
        root.geometry('1120x850')
        root.minsize(960, 740)
        self.variables = {}
        top = ttk.Frame(root, padding=12)
        top.pack(fill='x')
        self.port = tk.StringVar(value=port)
        self.port_box = ttk.Combobox(top, textvariable=self.port, width=14)
        self.port_box.pack(side='left')
        ttk.Button(top, text='Refresh ports', command=self.refresh_ports).pack(side='left', padx=4)
        ttk.Button(top, text='Connect', command=self.connect).pack(side='left', padx=4)
        ttk.Button(top, text='Disconnect', command=self.disconnect).pack(side='left', padx=4)
        ttk.Label(top, text='Axis').pack(side='left', padx=(18, 4))
        self.axis = tk.StringVar(value='1')
        ttk.Combobox(top, textvariable=self.axis, values=('1', '2', '3'), width=3, state='readonly').pack(side='left')
        tk.Button(top, text='ESTOP / STOP TEST', background='#b52030', foreground='white',
                  font=('Segoe UI', 11, 'bold'), command=self.estop).pack(side='right', padx=4)
        self.state = tk.StringVar(value='Disconnected · every connection sends ESTOP')
        ttk.Label(root, textvariable=self.state, padding=(14, 2)).pack(fill='x')
        self.live = tk.StringVar(value='Position —   RPM —   Drive voltage —')
        ttk.Label(root, textvariable=self.live, padding=(14, 8), font=('Segoe UI', 12)).pack(fill='x')
        tabs = ttk.Notebook(root)
        tabs.pack(fill='x', padx=12, pady=5)
        control = ttk.Frame(tabs, padding=12)
        tests = ttk.Frame(tabs, padding=12)
        tabs.add(control, text='Motor control')
        tabs.add(tests, text='Stress tests')
        self.create_control(control)
        self.create_tests(tests)
        self.canvas = tk.Canvas(root, background='#101c2d', height=135, highlightthickness=0)
        self.canvas.pack(fill='x', padx=12, pady=6)
        self.log = ScrolledText(root, height=9, state='disabled', font=('Consolas', 9))
        self.log.pack(fill='both', expand=True, padx=12, pady=4)
        command_row = ttk.Frame(root, padding=(12, 5, 12, 12))
        command_row.pack(fill='x')
        self.command_var = tk.StringVar()
        entry = ttk.Entry(command_row, textvariable=self.command_var)
        entry.pack(side='left', fill='x', expand=True)
        entry.bind('<Return>', lambda _: self.raw_command())
        ttk.Button(command_row, text='Send command', command=self.raw_command).pack(side='left', padx=5)
        ttk.Button(command_row, text='Open last report', command=self.open_report).pack(side='right')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.refresh_ports()
        self.root.after(50, self.poll)

    def field(self, parent, name, label, value, row, column=0):
        ttk.Label(parent, text=label).grid(row=row, column=column, sticky='w', padx=5, pady=3)
        variable = tk.StringVar(value=str(value))
        self.variables[name] = variable
        ttk.Entry(parent, textvariable=variable, width=11).grid(row=row, column=column+1, sticky='w', padx=5)

    def create_control(self, frame):
        self.field(frame, 'supply', 'Supply V', 12, 0)
        self.field(frame, 'poles', 'Pole pairs', 11, 1)
        self.field(frame, 'voltage', 'Operating cap V', 3, 2)
        self.field(frame, 'reference', 'Position speed rad/s', 2, 3)
        self.field(frame, 'align', 'Calibration V', 1, 4)
        self.field(frame, 'vp', 'Velocity P', .2, 0, 2)
        self.field(frame, 'vi', 'Velocity I', .5, 1, 2)
        self.field(frame, 'vd', 'Velocity D', 0, 2, 2)
        self.field(frame, 'ramp', 'Voltage slew V/s', 1000, 3, 2)
        self.field(frame, 'pp', 'Position P', 20, 0, 4)
        self.field(frame, 'pi', 'Position I', 0, 1, 4)
        self.field(frame, 'pd', 'Position D', 0, 2, 4)
        self.field(frame, 'filter', 'Velocity filter s', .01, 3, 4)
        self.weak = tk.BooleanVar(value=True)
        ttk.Checkbutton(frame, text='Accept weak encoder field', variable=self.weak).grid(row=4, column=2, columnspan=3, sticky='w')
        ttk.Label(frame, text='Setup leaves the motor disabled. Then calibrate, wait for CAL DONE, and choose a test.').grid(row=5, column=0, columnspan=6, sticky='w', pady=8)
        buttons = ttk.Frame(frame)
        buttons.grid(row=6, column=0, columnspan=6, sticky='w')
        for text, action in (('Apply setup', self.apply_setup), ('Calibrate', lambda: self.send(f'CAL {self.axis.get()}')),
                             ('Read status', lambda: self.send(f'STATUS {self.axis.get()}')),
                             ('Zero here', lambda: self.send(f'ZERO {self.axis.get()}')),
                             ('15 s hand HOLD', self.hand_hold),
                             ('Disable', lambda: self.send(f'DISABLE {self.axis.get()}'))):
            ttk.Button(buttons, text=text, command=action).pack(side='left', padx=3)
        target_row = ttk.Frame(frame)
        target_row.grid(row=7, column=0, columnspan=6, sticky='w', pady=8)
        self.target = tk.StringVar(value='10')
        ttk.Label(target_row, text='Position offset degrees').pack(side='left')
        ttk.Entry(target_row, textvariable=self.target, width=9).pack(side='left', padx=5)
        ttk.Button(target_row, text='Timed position step', command=self.position_step).pack(side='left')

    def create_tests(self, frame):
        self.field(frame, 'max_voltage', 'Maximum test V', 3, 0)
        self.field(frame, 'max_rpm', 'RPM sweep target', 120, 1)
        self.field(frame, 'angle', 'Position/snap degrees', 30, 2)
        self.field(frame, 'repeats', 'Position repetitions', 3, 3)
        self.selections = {}
        for i, (name, label) in enumerate((('pid', 'Tune PID'), ('rpm', 'RPM and reversals'), ('position', 'Position repeatability'),
                                            ('snap', 'Rotation snaps'), ('sine', 'Gimbal sine tracking'))):
            var = tk.BooleanVar(value=True)
            self.selections[name] = var
            ttk.Checkbutton(frame, text=label, variable=var).grid(row=i, column=2, sticky='w', padx=20)
        self.quick = tk.BooleanVar(value=False)
        self.manual = tk.BooleanVar(value=True)
        ttk.Checkbutton(frame, text='Short suite', variable=self.quick).grid(row=0, column=3, sticky='w')
        ttk.Checkbutton(frame, text='Guided hand holding test', variable=self.manual).grid(row=1, column=3, sticky='w')
        ttk.Label(frame, text='Above 3 V or 120 RPM requires confirmation. Above 3 V: 2 s maximum bursts, 5 s pauses.').grid(row=5, column=0, columnspan=4, sticky='w', pady=8)
        ttk.Button(frame, text='Preview plan', command=lambda: self.start_suite(preview=True)).grid(row=6, column=0, sticky='w')
        ttk.Button(frame, text='Run selected tests', command=self.start_suite).grid(row=6, column=1, columnspan=2, sticky='w')
        ttk.Label(frame, text='Holding compares resistance/recovery. Numerical torque and inertia are not measured.').grid(row=7, column=0, columnspan=4, sticky='w', pady=6)

    def append(self, message):
        self.log.configure(state='normal')
        self.log.insert('end', str(message) + '\n')
        self.log.see('end')
        self.log.configure(state='disabled')

    def refresh_ports(self):
        try:
            import serial.tools.list_ports
            self.port_box['values'] = [p.device for p in serial.tools.list_ports.comports()]
        except ImportError:
            self.events.put(('log', 'Install requirements.txt to use serial ports.'))

    def connect(self):
        if self.busy:
            return
        if self.link:
            return
        try:
            self.link = MotorLink(self.port.get(), on_line=lambda line: self.events.put(('line', line)))
            self.state.set('Connected · ESTOP sent · configure/calibrate before motion')
            self.link.send('INFO')
            self.link.send(f'STATUS {self.axis.get()}')
            self.next_stream = 0
        except Exception as exc:
            self.link = None
            messagebox.showerror('Connection failed', str(exc))

    def disconnect(self):
        if self.link:
            self.link.close()
            self.link = None
        if not self.busy:
            self.state.set('Disconnected · motor stop requested')

    def send(self, command):
        if self.busy:
            self.append('A stress test owns the connection; use STOP TEST first.')
            return
        if not self.link:
            self.append('Connect to the board first.')
            return
        try:
            self.link.send(command)
            self.append('> ' + command)
        except Exception as exc:
            self.append('Command failed: ' + str(exc))

    def estop(self):
        if self.runner:
            self.runner.cancel()
        if self.link:
            try:
                self.link.send('ESTOP')
            except Exception as exc:
                self.append(str(exc))
        self.state.set('STOP requested')

    def raw_command(self):
        text = self.command_var.get().strip()
        if text:
            self.send(text)
            self.command_var.set('')

    def apply_setup(self):
        try:
            v = {k: float(value.get()) for k, value in self.variables.items() if k in
                 ('supply', 'poles', 'voltage', 'reference', 'align', 'vp', 'vi', 'vd', 'ramp', 'pp', 'pi', 'pd', 'filter')}
            if not all(math.isfinite(x) for x in v.values()) or not 1 <= v['voltage'] <= 6:
                raise ValueError('Use finite values and an operating cap of 1..6 V')
            if not (8 <= v['supply'] <= 30 and 1 <= v['poles'] <= 64 and v['poles'].is_integer()):
                raise ValueError('Supply must be 8..30 V and pole pairs a whole number 1..64')
            if not (0 < v['reference'] <= 80 and 0 < v['align'] <= min(3, v['voltage']) and 0 <= v['filter'] <= 1):
                raise ValueError('Check reference speed, alignment voltage, and filter ranges')
            if not all(0 <= v[k] <= 10000 for k in ('vp', 'vi', 'vd', 'pp', 'pi', 'pd')) or not 0 <= v['ramp'] <= 100000:
                raise ValueError('PID values must be 0..10000 and voltage slew 0..100000')
            # HALF keeps the proven half-supply PWM range whenever it has headroom.
            full = v['voltage'] > v['supply'] * .5 / math.sqrt(3)
            if v['voltage'] > v['supply'] / math.sqrt(3):
                raise ValueError('Requested voltage exceeds PWM headroom at this supply')
            if v['voltage'] > 3 and not messagebox.askyesno('Higher voltage',
                    f'Configure {v["voltage"]:g} V? At a stall this motor can draw about 2x its 0.65 A rating; '
                    'check its temperature during long holds.'):
                return
            a = self.axis.get()
            for command in ('ESTOP', 'CLEARSTOP', f'ALLOWWEAK {a} {"ON" if self.weak.get() else "OFF"}',
                            f'CLEAR {a}', f'LIMIT {a} 1 .5 1', f'CONFIG {a} {v["supply"]} {int(v["poles"])}',
                            f'POWER {a} {"FULL" if full else "HALF"}',
                            f'LIMIT {a} {v["voltage"]} {v["reference"]} {v["align"]}',
                            f'PID {a} VEL {v["vp"]} {v["vi"]} {v["vd"]} {v["ramp"]}',
                            f'PID {a} POS {v["pp"]} {v["pi"]} {v["pd"]} 0',
                            f'FILTER {a} {v["filter"]}', f'SENSOR_DT {a} .005', f'MODE {a} POS', f'STATUS {a}'):
                self.send(command)
        except ValueError as exc:
            messagebox.showerror('Invalid setup', str(exc))

    def hand_hold(self):
        a = self.axis.get()
        try:
            if float(self.variables['voltage'].get()) > 6:
                messagebox.showinfo('Lower the operating cap', 'Use at most 6 V for a 15-second hand holding test. Higher voltage is limited to 2-second bursts.')
                return
        except ValueError:
            return
        if not messagebox.askokcancel('Hand holding test', 'Gently twist and release when TEST STARTED appears. This 15-second hold has travel and speed trips disabled. Use ESTOP to stop early.'):
            return
        self.send(f'ZERO {a}')
        self.send(f'TEST {a} HOLD 0 15000 NO_MOTION_GUARD')

    def position_step(self):
        try:
            angle = float(self.target.get())
            if not math.isfinite(angle) or abs(angle) > 180:
                raise ValueError('Position offset must be within +/-180 degrees')
            a = self.axis.get()
            self.send(f'GUARD {a} {max(1, abs(math.radians(angle)) * 2.5)} 15')
            self.send(f'ZERO {a}')
            self.send(f'TEST {a} STEP {math.radians(angle)} 4000')
        except ValueError as exc:
            messagebox.showerror('Invalid position', str(exc))

    def ask_worker(self, message):
        response = queue.Queue(maxsize=1)
        self.events.put(('confirm', (message, response)))
        while self.runner and not self.runner.stop_event.is_set():
            try:
                return response.get(timeout=.1)
            except queue.Empty:
                pass
        return False

    def start_suite(self, preview=False):
        if self.busy:
            return
        from stress_test import Settings, StressRunner, plan
        import json
        try:
            selected = ','.join(k for k, v in self.selections.items() if v.get()) or 'noise'
            settings = Settings(port=self.port.get(), axis=int(self.axis.get()), supply=float(self.variables['supply'].get()),
                                poles=int(self.variables['poles'].get()), max_voltage=float(self.variables['max_voltage'].get()),
                                max_rpm=float(self.variables['max_rpm'].get()), angle_deg=float(self.variables['angle'].get()),
                                repeats=int(self.variables['repeats'].get()), allow_weak=self.weak.get(), quick=self.quick.get(),
                                manual_hold=self.manual.get(), tests=selected).validate()
            if preview:
                self.append(json.dumps(plan(settings), indent=2))
                return
        except ValueError as exc:
            messagebox.showerror('Invalid test settings', str(exc))
            return
        if not messagebox.askokcancel('Start motor tests', 'The suite will calibrate and move the bare rotor in both directions. Confirm unrestricted rotation and keep clear during automatic tests.'):
            return
        self.disconnect()
        self.busy = True
        self.runner = StressRunner(settings, on_message=lambda m: self.events.put(('log', m)),
                                   on_confirm=self.ask_worker, on_sample=lambda s: self.events.put(('sample', s)))
        self.state.set('Running stress suite · STOP TEST remains available')
        def worker():
            try:
                report = self.runner.run()
                self.events.put(('finished', (report['outcome'], self.runner.directory)))
            except Exception as exc:
                self.events.put(('finished', (str(exc), self.runner.directory)))
        threading.Thread(target=worker, daemon=True).start()

    def display_sample(self, s):
        self.live.set(f'Position {math.degrees(s["pos"]):.2f}°   RPM {s["vel"] * RPM_PER_RAD_S:.1f}   '
                      f'q voltage {s["vq"]:.2f} V   {"ENABLED" if s["enabled"] else "disabled"}')
        self.history.append(math.degrees(s['pos']))
        self.history = self.history[-250:]
        if len(self.history) < 2:
            return
        width = max(100, self.canvas.winfo_width())
        lo, hi = min(self.history), max(self.history)
        span = max(1, hi - lo)
        points = []
        for i, y in enumerate(self.history):
            points.extend((10 + i / 249 * (width - 20), 110 - (y - lo) / span * 85))
        self.canvas.delete('all')
        self.canvas.create_text(12, 14, anchor='w', fill='#bed2ed', text='Encoder position · rolling trace · degrees')
        self.canvas.create_line(*points, fill='#53d5cd', width=2)

    def poll(self):
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind == 'log':
                    self.append(value)
                elif kind == 'line':
                    if value.startswith('DATA '):
                        from autotune import parse_sample
                        try:
                            self.display_sample(parse_sample(value))
                        except Exception as exc:
                            self.estop()
                            self.append('Invalid telemetry; STOP requested: ' + str(exc))
                    else:
                        self.append(value)
                elif kind == 'sample':
                    self.display_sample(value)
                elif kind == 'confirm':
                    message, response = value
                    response.put(False if self.closing else messagebox.askyesno('Confirm next motor test', message))
                elif kind == 'finished':
                    outcome, self.last_directory = value
                    self.busy = False
                    self.runner = None
                    self.state.set('Suite finished: ' + outcome + ' · outputs stopped')
                    self.append('Suite finished: ' + outcome)
        except queue.Empty:
            pass
        if self.link and self.link.failure is not None:
            self.append('Serial link failed: ' + str(self.link.failure))
            self.disconnect()
        if self.link and not self.busy and time.monotonic() >= self.next_stream:
            self.next_stream = time.monotonic() + 30
            self.send(f'STREAM {self.axis.get()} 20 35000')
        if self.closing and not self.busy:
            self.disconnect()
            self.root.destroy()
            return
        self.root.after(50, self.poll)

    def open_report(self):
        if self.last_directory:
            path = Path(self.last_directory) / 'report.html'
            if path.exists():
                if os.name == 'nt':
                    os.startfile(path)
                else:
                    import webbrowser
                    webbrowser.open(path.as_uri())

    def close(self):
        self.closing = True
        self.estop()
        if not self.busy:
            self.disconnect()


def launch_gui(port='COM4'):
    root = tk.Tk()
    ControlGUI(root, port)
    root.mainloop()
