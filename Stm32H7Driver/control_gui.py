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

from motor_profiles import AXIS_ALIGN_CAPS, AXIS_PROFILES, AXIS_VOLTAGE_CAPS, PROFILES, SUPPLY_V
from usb_control import MotorLink
from stress_metrics import RPM_PER_RAD_S

# Firmware 12 limits (board_config.h, stress_policy.h). The firmware enforces
# them again; these only give early, readable errors.
CONTINUOUS_V = 6.0       # fallback caps; the real ones are per axis (AXIS_VOLTAGE_CAPS)
BURST_V = 8.0


def caps(axis):
    """(continuous, burst) voltage caps the firmware enforces on this axis."""
    return AXIS_VOLTAGE_CAPS.get(int(axis), (CONTINUOUS_V, BURST_V))
ALIGN_V = 3.0             # fallback; the firmware's caps are per axis (AXIS_ALIGN_CAPS)


def align_cap(axis):
    return AXIS_ALIGN_CAPS.get(int(axis), ALIGN_V)
STEP_MAX_DEG = 360.0     # TEST STEP amplitude bound
TARGET_MAX_DEG = math.degrees(1000.0)


class MotorDial:
    """Shaft dial: teal needle = measured position, orange knob = target.

    Drag anywhere or scroll (Shift = 10 degrees) to move the target. Dragging
    past 180 degrees keeps counting, so multi-turn targets are possible.
    """

    def __init__(self, parent, on_target, size=260):
        self.size = size
        self.on_target = on_target
        self.actual = None
        self.enabled = None
        self.target = 0.0
        self.dragging = False
        self.last_angle = 0.0
        self.user_until = 0.0
        self.canvas = tk.Canvas(parent, width=size, height=size, background='#101c2d',
                                highlightthickness=0, cursor='hand2')
        self.canvas.bind('<ButtonPress-1>', self.press)
        self.canvas.bind('<B1-Motion>', self.drag)
        self.canvas.bind('<ButtonRelease-1>', self.release)
        self.canvas.bind('<MouseWheel>', self.wheel)
        self.draw()

    def point(self, degrees, radius):
        centre = self.size / 2
        angle = math.radians(degrees)
        return centre + radius * math.sin(angle), centre - radius * math.cos(angle)

    def mouse_angle(self, event):
        centre = self.size / 2
        return math.degrees(math.atan2(event.x - centre, centre - event.y)) % 360

    def move_target(self, degrees):
        self.target = max(-TARGET_MAX_DEG, min(TARGET_MAX_DEG, degrees))
        self.user_until = time.monotonic() + 0.5
        self.on_target(self.target)
        self.draw()

    def press(self, event):
        self.dragging = True
        angle = self.mouse_angle(event)
        self.last_angle = angle
        # Jump to the nearest equivalent of the clicked angle.
        self.move_target(self.target + (angle - self.target + 180) % 360 - 180)

    def drag(self, event):
        if self.dragging:
            angle = self.mouse_angle(event)
            delta = (angle - self.last_angle + 180) % 360 - 180
            self.last_angle = angle
            self.move_target(self.target + delta)

    def release(self, _event):
        self.dragging = False
        self.user_until = time.monotonic() + 0.5

    def wheel(self, event):
        step = 10 if event.state & 0x1 else 1
        self.move_target(self.target + (step if event.delta > 0 else -step))

    def show(self, actual, target, enabled=None):
        self.actual = actual
        self.enabled = enabled
        # Keep the knob where the user put it until the board reports it back.
        if target is not None and not self.dragging and time.monotonic() > self.user_until:
            self.target = target
        self.draw()

    def draw(self):
        c, centre = self.canvas, self.size / 2
        radius = centre - 22
        c.delete('all')
        c.create_oval(centre - radius, centre - radius, centre + radius, centre + radius,
                      outline='#3a5272', width=2)
        for degrees in range(0, 360, 15):
            major = degrees % 90 == 0
            c.create_line(*self.point(degrees, radius - (12 if major else 6)), *self.point(degrees, radius),
                          fill='#6f87a8', width=2 if major else 1)
        for degrees in (0, 90, 180, 270):
            c.create_text(*self.point(degrees, radius + 12), text=f'{degrees}°', fill='#8fa6c4',
                          font=('Segoe UI', 8))
        if self.actual is not None:
            c.create_line(centre, centre, *self.point(self.actual, radius - 18), fill='#53d5cd',
                          width=4, capstyle='round')
        x, y = self.point(self.target, radius)
        c.create_oval(x - 8, y - 8, x + 8, y + 8, fill='#f39c4a', outline='')
        c.create_oval(centre - 5, centre - 5, centre + 5, centre + 5, fill='#bed2ed', outline='')
        c.create_text(centre, centre + radius * 0.35,
                      text='—' if self.actual is None else f'{self.actual:.1f}°',
                      fill='#e8f0fb', font=('Segoe UI', 13, 'bold'))
        c.create_text(centre, centre + radius * 0.35 + 20, text=f'target {self.target:.1f}°',
                      fill='#f39c4a', font=('Segoe UI', 9))
        if self.enabled is not None:
            c.create_text(8, 10, anchor='w', text='● ENABLED' if self.enabled else '○ disabled',
                          fill='#53d5cd' if self.enabled else '#8fa6c4', font=('Segoe UI', 9, 'bold'))


class ControlGUI:
    def __init__(self, root, port='COM5'):
        self.root = root
        self.link = None
        self.runner = None
        self.busy = False
        self.events = queue.Queue()
        self.closing = False
        self.last_directory = None
        self.history = []
        self.next_stream = 0
        self.last_sample = None
        self.pending_target = None
        self.target_scheduled = False
        self.enable_requested_at = None
        self.user_estop = False  # pressed ESTOP since the last deliberate enable
        self.save_after_cal = False
        root.title('Three Axis FOC — Gimbal bench')
        root.geometry('1180x940')
        root.minsize(1000, 820)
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
        self.axis.trace_add('write', lambda *_: self.axis_changed())
        tk.Button(top, text='ESTOP / STOP TEST', background='#b52030', foreground='white',
                  font=('Segoe UI', 11, 'bold'), command=self.estop).pack(side='right', padx=4)
        self.state = tk.StringVar(value='Disconnected · every connection sends ESTOP')
        ttk.Label(root, textvariable=self.state, padding=(14, 2)).pack(fill='x')
        self.live = tk.StringVar(value='Position —   Target —   RPM —   Drive voltage —')
        ttk.Label(root, textvariable=self.live, padding=(14, 8), font=('Segoe UI', 12)).pack(fill='x')
        tabs = ttk.Notebook(root)
        tabs.pack(fill='x', padx=12, pady=5)
        control = ttk.Frame(tabs, padding=12)
        tests = ttk.Frame(tabs, padding=12)
        tabs.add(control, text='Motor control')
        tabs.add(tests, text='Stress tests')
        self.create_control(control)
        self.create_tests(tests)
        self.canvas = tk.Canvas(root, background='#101c2d', height=100, highlightthickness=0)
        self.canvas.pack(fill='x', padx=12, pady=6)
        self.log = ScrolledText(root, height=6, state='disabled', font=('Consolas', 9))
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

    def choice(self, parent, name, label, values, value, row, column=0):
        ttk.Label(parent, text=label).grid(row=row, column=column, sticky='w', padx=5, pady=3)
        variable = tk.StringVar(value=value)
        self.variables[name] = variable
        ttk.Combobox(parent, textvariable=variable, values=values, width=9,
                     state='readonly').grid(row=row, column=column+1, sticky='w', padx=5)

    def create_control(self, frame):
        frame.columnconfigure(0, weight=1)
        setup = ttk.LabelFrame(frame, text='Setup', padding=8)
        setup.grid(row=0, column=0, sticky='nsew')
        timed = ttk.LabelFrame(frame, text='Timed tests', padding=8)
        timed.grid(row=1, column=0, sticky='nsew', pady=(8, 0))
        live = ttk.LabelFrame(frame, text='Live position', padding=8)
        live.grid(row=0, column=1, rowspan=2, sticky='nsew', padx=(10, 0))

        # Defaults are the bench-tuned firmware 12 profile (VALIDATION.md).
        self.field(setup, 'supply', 'Supply V (must match)', SUPPLY_V, 0)
        self.field(setup, 'poles', 'Pole pairs', 11, 1)
        self.field(setup, 'voltage', 'Voltage cap V', caps(1)[0], 2)
        self.field(setup, 'reference', 'Speed cap rad/s', 8, 3)
        self.field(setup, 'align', 'Calibration V', 1, 4)
        self.field(setup, 'vp', 'Velocity P', .4, 0, 2)
        self.field(setup, 'vi', 'Velocity I', 8, 1, 2)
        self.field(setup, 'vd', 'Velocity D', 0, 2, 2)
        self.field(setup, 'ramp', 'Voltage slew V/s', 1000, 3, 2)
        self.field(setup, 'filter', 'Velocity filter s', .02, 4, 2)
        self.field(setup, 'pp', 'Position P', 60, 0, 4)
        self.field(setup, 'pi', 'Position I', 0, 1, 4)
        self.field(setup, 'pd', 'Position D', 0, 2, 4)
        self.field(setup, 'ff', 'Feed-forward gain', 1, 3, 4)
        self.choice(setup, 'power', 'PWM range', ('FULL', 'HALF'), 'FULL', 4, 4)
        self.choice(setup, 'i2c', 'Encoder bus Hz', ('100000', '400000', '1000000'), '400000', 5, 0)
        self.field(setup, 'brake', 'Brake rad/s² (0=off)', 0, 6)
        self.weak = tk.BooleanVar(value=True)
        ttk.Checkbutton(setup, text='Accept weak encoder field', variable=self.weak).grid(
            row=5, column=4, columnspan=2, sticky='w', padx=5)
        # Picking a motor fills in its profile; changing axis picks that axis's motor.
        ttk.Label(setup, text='Motor').grid(row=5, column=2, sticky='w', padx=5)
        self.motor = tk.StringVar(value=PROFILES[AXIS_PROFILES[1]]['label'])
        motor_box = ttk.Combobox(setup, textvariable=self.motor, values=[p['label'] for p in PROFILES.values()],
                                 width=30, state='readonly')
        motor_box.grid(row=5, column=3, sticky='w', padx=5)
        motor_box.bind('<<ComboboxSelected>>', lambda _: self.apply_profile())
        buttons = ttk.Frame(setup)
        buttons.grid(row=6, column=0, columnspan=6, sticky='w', pady=(8, 2))
        for text, action in (('Apply setup', self.apply_setup), ('Calibrate + save', self.calibrate),
                             ('Load saved cal', lambda: self.send(f'LOAD_CAL {self.axis.get()}')),
                             ('Read status', lambda: self.send(f'STATUS {self.axis.get()}'))):
            ttk.Button(buttons, text=text, command=action).pack(side='left', padx=3)
        ttk.Label(setup, text='Apply setup loads the saved calibration if one exists; otherwise use Calibrate + save.',
                  foreground='#555').grid(row=7, column=0, columnspan=6, sticky='w', padx=5)

        self.field(timed, 'step_deg', f'Step offset ° (±{STEP_MAX_DEG:g})', 90, 0)
        self.field(timed, 'step_s', 'Step duration s', 4, 1)
        self.field(timed, 'hold_s', 'Hold time s', 15, 2)
        self.field(timed, 'guard_travel', 'Trip: travel °', 720, 0, 2)
        self.field(timed, 'guard_speed', 'Trip: speed rad/s', 20, 1, 2)
        self.hold_guard = tk.BooleanVar(value=False)
        ttk.Checkbutton(timed, text='Use trips during hold', variable=self.hold_guard).grid(
            row=2, column=2, columnspan=2, sticky='w', padx=5)
        timed_buttons = ttk.Frame(timed)
        timed_buttons.grid(row=3, column=0, columnspan=4, sticky='w', pady=(8, 2))
        ttk.Button(timed_buttons, text='Timed position step', command=self.position_step).pack(side='left', padx=3)
        ttk.Button(timed_buttons, text='Hand HOLD', command=self.hand_hold).pack(side='left', padx=3)
        ttk.Label(timed, text="Steps and holds run up to 8 s / 30 s at or below the axis's continuous cap "
                              '(GM5208 10 V, FIT1036 6 V), and 2 s above it. Steps always use the trips.',
                  foreground='#555').grid(row=4, column=0, columnspan=4, sticky='w', padx=5)

        self.dial = MotorDial(live, self.dial_target)
        self.dial.canvas.grid(row=0, column=0, columnspan=4)
        live_buttons = ttk.Frame(live)
        live_buttons.grid(row=1, column=0, columnspan=4, pady=(8, 4))
        for text, action in (('Enable (hold here)', self.enable_axis),
                             ('Disable', lambda: self.send(f'DISABLE {self.axis.get()}')),
                             ('Zero here', self.zero)):
            ttk.Button(live_buttons, text=text, command=action).pack(side='left', padx=3)
        goto = ttk.Frame(live)
        goto.grid(row=2, column=0, columnspan=4, pady=4)
        ttk.Label(goto, text='Go to °').pack(side='left')
        self.goto = tk.StringVar(value='0')
        entry = ttk.Entry(goto, textvariable=self.goto, width=10)
        entry.pack(side='left', padx=5)
        entry.bind('<Return>', lambda _: self.go_to())
        ttk.Button(goto, text='Go', command=self.go_to).pack(side='left')
        jog = ttk.Frame(live)
        jog.grid(row=3, column=0, columnspan=4, pady=4)
        for step in (-360, -90, -15, 15, 90, 360):
            ttk.Button(jog, text=f'{step:+d}°', width=6,
                       command=lambda s=step: self.dial.move_target(self.dial.target + s)).pack(side='left', padx=1)
        ttk.Label(live, text='Drag the dial, scroll it (Shift = 10°), jog or Go to: the axis\n'
                             'enables itself if needed. Enable also re-arms after ESTOP.\n'
                             'Dragging past 180° keeps counting turns.',
                  foreground='#555', justify='left').grid(row=4, column=0, columnspan=4, sticky='w', pady=(4, 0))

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
        ttk.Label(frame, text='The stress runner keeps its own bench policy: at most 5 V, with confirmation above '
                              '3 V or 120 RPM. The firmware itself allows 6 V continuous and 8 V bursts.').grid(
            row=5, column=0, columnspan=4, sticky='w', pady=8)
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
            self.state.set('Connected · ESTOP sent · drag the dial or Go to (Apply setup first on a freshly reset board)')
            self.user_estop = False  # the connect-time ESTOP is a safe default, not a user stop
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
        self.last_sample = None
        if not self.busy:
            self.state.set('Disconnected · motor stop requested')

    def send(self, command, quiet=False):
        if self.busy:
            self.append('A stress test owns the connection; use STOP TEST first.')
            return
        if not self.link:
            self.append('Connect to the board first.')
            return
        try:
            self.link.send(command)
            if not quiet:
                self.append('> ' + command)
        except Exception as exc:
            self.append('Command failed: ' + str(exc))

    def apply_profile(self):
        profile = next(p for p in PROFILES.values() if p['label'] == self.motor.get())
        for name, key in (('poles', 'pole_pairs'), ('voltage', 'volts'), ('reference', 'speed'),
                          ('align', 'alignment'), ('pp', 'position_p')):
            self.variables[name].set(f'{profile[key]:g}')
        self.variables['vp'].set(f'{profile["velocity_pi"][0]:g}')
        self.variables['vi'].set(f'{profile["velocity_pi"][1]:g}')
        self.variables['brake'].set(f'{profile.get("brake", 0):g}')
        self.variables['filter'].set(f'{profile.get("filter", 0.02):g}')
        self.weak.set(profile['allow_weak'])

    def axis_changed(self):
        self.restart_stream()
        self.motor.set(PROFILES[AXIS_PROFILES[int(self.axis.get())]]['label'])
        self.apply_profile()

    def restart_stream(self):
        self.next_stream = 0
        self.last_sample = None

    def estop(self):
        self.user_estop = True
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
                 ('supply', 'poles', 'voltage', 'reference', 'align', 'vp', 'vi', 'vd', 'ramp',
                  'pp', 'pi', 'pd', 'filter', 'ff', 'brake', 'i2c')}
            power = self.variables['power'].get()
            cont, burst = caps(self.axis.get())
            if not all(math.isfinite(x) for x in v.values()) or not 0 < v['voltage'] <= burst:
                raise ValueError(f'Use finite values and a voltage cap above 0 and at most {burst:g} V on this axis')
            if not (8 <= v['supply'] <= 30 and 1 <= v['poles'] <= 64 and v['poles'].is_integer()):
                raise ValueError('Supply must be 8..30 V and pole pairs a whole number 1..64')
            if not (0 < v['reference'] <= 80 and 0 < v['align'] <= min(align_cap(self.axis.get()), v['voltage']) and 0 <= v['filter'] <= 1):
                raise ValueError(f'Speed cap must be 0..80 rad/s, calibration voltage ≤ {align_cap(self.axis.get()):g} V on this axis '
                                 'and ≤ the voltage cap, filter 0..1 s')
            if not all(0 <= v[k] <= 10000 for k in ('vp', 'vi', 'vd', 'pp', 'pi', 'pd')) or not 0 <= v['ramp'] <= 100000:
                raise ValueError('PID values must be 0..10000 and voltage slew 0..100000')
            if not 0 <= v['ff'] <= 1.5:
                raise ValueError('Feed-forward gain must be 0..1.5')
            if not 0 <= v['brake'] <= 1000:
                raise ValueError('Brake must be 0..1000 rad/s² (0 turns it off)')
            headroom = v['supply'] * (1 if power == 'FULL' else .5) / math.sqrt(3)
            if v['voltage'] > headroom:
                raise ValueError(f'{v["voltage"]:g} V exceeds the {headroom:.2f} V PWM headroom of {power} '
                                 f'at {v["supply"]:g} V' + ('; choose FULL' if power == 'HALF' else ''))
            if v['voltage'] > cont and not messagebox.askyesno('Burst-only voltage',
                    f'Above {cont:g} V the firmware only runs timed tests of at most 2 s; '
                    'Hold here and the dial will be refused. Continue?'):
                return
            self.user_estop = False
            a = self.axis.get()
            for command in ('ESTOP', 'CLEARSTOP', f'ALLOWWEAK {a} {"ON" if self.weak.get() else "OFF"}',
                            f'I2CHZ {a} {int(v["i2c"])}', f'CLEAR {a}', f'LIMIT {a} 1 .5 1',
                            f'CONFIG {a} {v["supply"]:g} {int(v["poles"])}', f'POWER {a} {power}',
                            f'LIMIT {a} {v["voltage"]:g} {v["reference"]:g} {v["align"]:g}',
                            f'PID {a} VEL {v["vp"]:g} {v["vi"]:g} {v["vd"]:g} {v["ramp"]:g}',
                            f'PID {a} POS {v["pp"]:g} {v["pi"]:g} {v["pd"]:g} 0',
                            f'FILTER {a} {v["filter"]:g}', f'SENSOR_DT {a} .005', f'FFGAIN {a} {v["ff"]:g}',
                            f'BRAKE {a} {v["brake"]:g}', f'MODE {a} POS', f'LOAD_CAL {a}', f'STATUS {a}'):
                self.send(command)
        except ValueError as exc:
            messagebox.showerror('Invalid setup', str(exc))

    def calibrate(self):
        if not messagebox.askokcancel('Calibrate', 'The rotor sweeps about ±33° during calibration. '
                                      'Keep it free to move. The result is saved to flash.'):
            return
        self.save_after_cal = True
        self.send(f'CAL {self.axis.get()}')

    def zero(self):
        self.send(f'ZERO {self.axis.get()}')
        self.dial.target = 0.0

    def seconds_to_ms(self, name, label, normal_max):
        seconds = float(self.variables[name].get())
        voltage = float(self.variables['voltage'].get())
        limit = 2 if voltage > caps(self.axis.get())[0] else normal_max
        if not (math.isfinite(seconds) and .5 <= seconds <= limit):
            raise ValueError(f'{label} must be 0.5..{limit:g} s with a {voltage:g} V cap')
        return int(round(seconds * 1000))

    def guard_command(self, axis):
        travel = math.radians(float(self.variables['guard_travel'].get()))
        speed = float(self.variables['guard_speed'].get())
        if not (math.isfinite(travel) and math.isfinite(speed) and 0 < travel <= 500 and 0 < speed <= 100):
            raise ValueError('Trip travel must be above 0 and at most 28648° (500 rad); '
                             'trip speed above 0 and at most 100 rad/s')
        return f'GUARD {axis} {travel:.6f} {speed:g}', travel

    def hand_hold(self):
        a = self.axis.get()
        try:
            ms = self.seconds_to_ms('hold_s', 'Hold time', 30)
            commands = [f'DISABLE {a}']
            if self.hold_guard.get():
                commands.append(self.guard_command(a)[0])
            elif float(self.variables['voltage'].get()) > caps(a)[0]:
                raise ValueError(f'A hold without trips needs a voltage cap of at most {caps(a)[0]:g} V on this axis')
        except ValueError as exc:
            messagebox.showerror('Invalid hold', str(exc))
            return
        trips = 'with the travel/speed trips' if self.hold_guard.get() else 'with travel and speed trips disabled'
        if not messagebox.askokcancel('Hand holding test', f'Holds the current angle for {ms / 1000:g} s {trips}. '
                                      'Gently twist and release when TEST STARTED appears. ESTOP stops early.'):
            return
        for command in commands:
            self.send(command)
        self.send(f'TEST {a} HOLD 0 {ms}' + ('' if self.hold_guard.get() else ' NO_MOTION_GUARD'))

    def position_step(self):
        try:
            angle = float(self.variables['step_deg'].get())
            if not math.isfinite(angle) or angle == 0 or abs(angle) > STEP_MAX_DEG:
                raise ValueError(f'A timed step must be nonzero and within ±{STEP_MAX_DEG:g}°. '
                                 'Use Go to or the dial for larger, multi-turn moves.')
            a = self.axis.get()
            ms = self.seconds_to_ms('step_s', 'Step duration', 8)
            guard, travel = self.guard_command(a)
            if math.radians(abs(angle)) > travel:
                raise ValueError('Raise the trip travel above the step size')
            # Steps are relative to the angle where the test starts; zero is unchanged.
            for command in (f'DISABLE {a}', guard, f'TEST {a} STEP {math.radians(angle):.6f} {ms}'):
                self.send(command)
        except ValueError as exc:
            messagebox.showerror('Invalid position step', str(exc))

    def go_to(self):
        try:
            degrees = float(self.goto.get())
            if not math.isfinite(degrees) or abs(degrees) > TARGET_MAX_DEG:
                raise ValueError(f'Target must be within ±{TARGET_MAX_DEG:.0f}°')
        except ValueError as exc:
            messagebox.showerror('Invalid target', str(exc))
            return
        self.dial.move_target(degrees)

    def dial_target(self, degrees):
        # Coalesce drag events: at most one TARGET per 40 ms.
        self.pending_target = degrees
        if not self.target_scheduled:
            self.target_scheduled = True
            self.root.after(40, self.flush_target)

    def enable_axis(self):
        # Deliberate re-arm: also clears a latched ESTOP/timeout and rechecks the encoder.
        self.user_estop = False
        self.state.set('Enable requested · axis holds its current angle')
        a = self.axis.get()
        for command in ('CLEARSTOP', f'CLEAR {a}', f'ENABLE {a}'):
            self.send(command)

    def flush_target(self):
        self.target_scheduled = False
        degrees = self.pending_target
        if degrees is None:
            return
        if not self.link:
            self.pending_target = None
            self.state.set('Connect to the board first')
            self.dial.user_until = 0
            return
        sample = self.last_sample
        if not (sample and sample['enabled'] and sample['axis'] == int(self.axis.get())):
            # Moving the dial is a request to move: enable (holding the current
            # angle) and send the target once telemetry shows the axis enabled.
            # An ESTOP the user pressed stays latched until Enable is pressed.
            now = time.monotonic()
            if self.enable_requested_at is None:
                if self.user_estop:
                    self.pending_target = None
                    self.state.set('ESTOP is latched: press Enable (hold here) to re-arm')
                    self.dial.user_until = 0
                    return
                self.enable_requested_at = now
                self.state.set('Enabling axis…')
                a = self.axis.get()
                for command in ('CLEARSTOP', f'CLEAR {a}', f'ENABLE {a}'):
                    self.send(command, quiet=True)
            if now - self.enable_requested_at < 1.5:
                self.dial.user_until = now + 0.5
                self.target_scheduled = True
                self.root.after(50, self.flush_target)
                return
            self.pending_target = None
            self.enable_requested_at = None
            self.state.set('Axis did not enable; see the log, then press Enable (hold here)')
            self.dial.user_until = 0
            return
        self.pending_target = None
        self.enable_requested_at = None
        self.state.set(f'Moving to {degrees:.1f}° · axis enabled')
        self.send(f'TARGET {self.axis.get()} {math.radians(degrees):.6f}', quiet=True)

    def explain_error(self, line):
        reasons = {
            'ERR CONFIG_CALIBRATE_CLEAR_FAULT_FIRST': 'Not ready: stopped (ESTOP/timeout/fault) or not calibrated. '
                                                       'Press Enable (hold here), or Apply setup first.',
            'ERR HIGH_VOLTAGE_REQUIRES_TIMED_TEST': "Voltage cap is above this axis's continuous limit "
                                                     '(GM5208 10 V, FIT1036 6 V). Lower it and Apply setup.',
            'ERR TEST_ACTIVE': 'A timed test is running; wait for it or press ESTOP.',
            'ERR ENABLE_FIRST': 'Axis is disabled: press Enable (hold here).',
            'ERR NO_SAVED_CAL': 'No saved calibration for this axis: use Calibrate + save.',
            'ERR SENSOR_OR_MAGNET': 'Encoder problem: check wiring or tick Accept weak encoder field.',
        }
        self.state.set(reasons.get(' '.join(line.split()[:2]), 'Board refused: ' + line))
        if self.enable_requested_at is not None:
            # The auto-enable failed: drop the queued move and show the real target.
            self.pending_target = None
            self.enable_requested_at = None
            self.dial.user_until = 0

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
        self.last_sample = s
        target = math.degrees(s['target']) if 'target' in s else None
        self.live.set(f'Position {math.degrees(s["pos"]):.2f}°   Target '
                      f'{"—" if target is None else format(target, ".2f") + "°"}   '
                      f'RPM {s["vel"] * RPM_PER_RAD_S:.1f}   q voltage {s["vq"]:.2f} V   '
                      f'{"ENABLED" if s["enabled"] else "disabled"}')
        self.dial.show(math.degrees(s['pos']), target, bool(s['enabled']))
        self.history.append(math.degrees(s['pos']))
        self.history = self.history[-250:]
        if len(self.history) < 2:
            return
        width = max(100, self.canvas.winfo_width())
        lo, hi = min(self.history), max(self.history)
        span = max(1, hi - lo)
        points = []
        for i, y in enumerate(self.history):
            points.extend((10 + i / 249 * (width - 20), 90 - (y - lo) / span * 70))
        self.canvas.delete('all')
        self.canvas.create_text(12, 12, anchor='w', fill='#bed2ed',
                                text=f'Encoder position · rolling trace · {lo:.1f}° to {hi:.1f}°')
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
                    elif value.startswith(('OK TARGET', 'OK STREAM', 'EVENT STREAM')):
                        pass  # routine dial/telemetry acknowledgements
                    else:
                        self.append(value)
                        if value.startswith('ERR '):
                            self.explain_error(value)
                        elif value.startswith('EVENT TEST') and value.endswith((' DONE', ' ABORTED')):
                            self.state.set('Timed test finished · axis disabled · moving the dial re-enables it')
                        elif value.startswith('EVENT FAULT') and not value.endswith(' ESTOP'):
                            self.state.set(f'Axis stopped: {value[12:]} · moving the dial or Enable re-arms it')
                        if self.save_after_cal and value.startswith('EVENT CAL') and ' DONE' in value:
                            self.save_after_cal = False
                            self.send(f'SAVE_CAL {value.split()[2]}')
                        elif value.startswith('EVENT CAL') or value.startswith('EVENT FAULT'):
                            self.save_after_cal = False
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
            self.send(f'STREAM {self.axis.get()} 25 35000', quiet=True)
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


def launch_gui(port='COM5'):
    root = tk.Tk()
    ControlGUI(root, port)
    root.mainloop()
