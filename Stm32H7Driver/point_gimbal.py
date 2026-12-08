"""Point the three-axis gimbal with the mouse (azimuth/elevation inverse kinematics).

    python point_gimbal.py --port COM5             # drive the rig
    python point_gimbal.py --dry-run               # simulated gimbal, no hardware
    python point_gimbal.py --port COM5 --lift 70   # prefer poses with M2 at 70 deg

The window is a map of directions: left-right is azimuth (-180..180 deg),
up-down is elevation. Hold the LEFT mouse button and move to steer; let go
and the gimbal holds. Space toggles follow-without-clicking. Arrow keys nudge
the target 2 deg, H returns to home, Esc (or closing the window) glides home,
lowers the arm and releases the motors.

Feedback on the map: the cross is your target, the ring is where the IK can
actually point (it differs only outside reach), and the dot with its trail is
where the camera points now, computed from the encoders. Bars on the right
show each joint's command, measured angle and limits.

The camera is the pointer. At the rest pose, motors (0, 90, 45), it looks
straight down (el -90, the top of the image toward azimuth 0); lowering M3
from there raises it toward azimuth 0, and the base pans. The spare joint
freedom keeps the camera upright and near the rest pose. --camera-el sets
the camera's elevation at rest (0 for the old level-ahead mount).

Start with the rig at home: base at cable-neutral, M2 resting on its
counterweight at 90, M3 resting balanced at 45 (camera looking down). Each axis
reads its --start angle there (default motor_profiles.AXIS_HOME_DEG, 0, 90,
45: the encoders are only zeroed at connect, so this is how the joints know
where they start). The gimbal holds home until the
first aim, and Esc glides back to it.

Panel under the map:
  - "Rest pose" (or L) holds the reference pose, camera straight down;
    "Home" (or H) drives every joint back to the start pose.
  - "Reverse M1/M2/M3" flips that motor's commanded (and measured) angle;
    the target and the model stay put, and the motor glides over to the
    mirrored command. Use it when a motor turns the wrong way.
  - "Aim straight down" / "45° down" / "level ahead" / "level, 90°
    left/right": the camera should do exactly that. Level needs M3 90 deg
    from rest, more than its 6 V cap holds against gravity: expect a sag.
  - Roll slider (side panel, or [ and ]): turns the camera about its
    forward axis; 0 = upright. M2 leaves 90 to make roll; how much is
    reachable depends on the aim, and none looking straight down.
  - "Save geometry" writes pointing_geometry.json, loaded on every start.
A fault or a tracking error over 25 deg stops all axes at once.

Motion: the mouse aim is smoothed on the map, the IK stays on its wrist
branch while you steer (it may reconfigure once the aim pauses), and the
base parks at its cable limit instead of unwinding. Each run logs every
tick to logs/pointing/ (--log "" for none).
"""
import argparse, math, os, threading, time
import tkinter as tk
from dataclasses import asdict

import numpy as np

from pointing_ik import Geometry, az_el, direction, forward, roll, solve
from gimbal_pointing import (  # noqa: F401  (re-exported for scripts and tests)
    D, DEG, GEOMETRY_FILE, LOOP_S, ERROR_STOP, MOTION, AIM_OMEGA, AIM_SPEED, AIM_ACCEL, BRANCH_JUMP, SETTLED_JUMP, SETTLED_DEG_S, ROLL_SPEED, ROLL_RANGE, EL_RANGE, NAMES, chase, smooth_aim, Pointer, SimGimbal, Controller)


class App:
    W, H, SIDE = 900, 420, 260

    # Test poses: (label, model joint angles M1, M2, M3 in degrees, or None
    # for the reference pose); motors get polarity * these.
    POSES = (('Home', 'home'),
             ('Rest pose', None))
    # Test aims: (label, azimuth, elevation in degrees).
    AIMS = (('Aim straight down', 0, -90), ('Aim 45° down', 0, -45), ('Aim level ahead', 0, 0),
            ('Aim level, 90° left', 90, 0), ('Aim level, 90° right', -90, 0))

    def __init__(self, root, ctrl, geom, save_path=None):
        self.root, self.c, self.geom = root, ctrl, geom
        self.base_geom, self.save_path = geom, save_path
        self.follow = False; self.held = False; self.trail = []
        root.title('Point the gimbal')
        self.canvas = tk.Canvas(root, width=self.W + self.SIDE, height=self.H + 40, bg='#101418',
                                highlightthickness=0)
        self.canvas.pack()
        self.build_panel()
        self.draw_grid()
        cv = self.canvas
        cv.bind('<ButtonPress-1>', lambda e: self.press(e, True))
        cv.bind('<ButtonRelease-1>', lambda e: self.press(e, False))
        cv.bind('<Motion>', self.move)
        root.bind('<space>', lambda e: self.toggle())
        root.bind('<Escape>', lambda e: self.close())
        root.bind('h', lambda e: self.c.hold_joints(self.c.p.home()))
        root.bind('l', lambda e: self.c.hold_joints([D(x) for x in self.geom.reference_deg]))
        root.bind('[', lambda e: self.set_roll(self.roll_var.get() - 5))
        root.bind(']', lambda e: self.set_roll(self.roll_var.get() + 5))
        for key, (da, de) in {'<Left>': (-2, 0), '<Right>': (2, 0), '<Up>': (0, 2), '<Down>': (0, -2)}.items():
            root.bind(key, lambda e, da=da, de=de: self.nudge(da, de))
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.aim_deg = [0.0, float(geom.reference_el_deg)]   # arrow nudges start from the rest aim
        self.redraw()

    def build_panel(self):
        """Polarity checkboxes, test poses and aims, Save; the roll slider
        sits in the side panel.

        Widgets never take keyboard focus, so Space and the arrows keep
        steering instead of pressing the last button clicked.
        """
        bg, fg = '#1a2027', '#e6edf3'
        opts = dict(bg=bg, fg=fg, activebackground='#26303a', activeforeground=fg, takefocus=0,
                    font=('Segoe UI', 9))
        row1 = tk.Frame(self.root, bg=bg); row1.pack(fill='x')
        row2 = tk.Frame(self.root, bg=bg); row2.pack(fill='x')
        tk.Label(row1, text='Motor polarity:', **{k: opts[k] for k in ('bg', 'fg', 'font')}).pack(side='left', padx=(8, 2))
        self.flips = []
        for i in range(3):
            var = tk.BooleanVar(value=self.base_geom.polarity[i] < 0)
            tk.Checkbutton(row1, text=f'reverse M{i + 1}', variable=var, command=self.apply_geometry,
                           selectcolor='#26303a', **opts).pack(side='left')
            self.flips.append(var)
        tk.Button(row1, text='Save geometry', command=self.save, **opts).pack(side='right', padx=8, pady=3)
        self.model_text = tk.StringVar()
        tk.Label(row1, textvariable=self.model_text, **{k: opts[k] for k in ('bg', 'fg', 'font')}).pack(side='right')
        tk.Label(row2, text='Test:', **{k: opts[k] for k in ('bg', 'fg', 'font')}).pack(side='left', padx=(8, 2))
        for text, q in self.POSES:
            tk.Button(row2, text=text, command=lambda q=q: self.c.hold_joints(
                self.c.p.home() if q == 'home' else [D(x) for x in (q if q is not None else self.geom.reference_deg)]),
                      **opts).pack(side='left', padx=2, pady=3)
        for text, az, el in self.AIMS:
            tk.Button(row2, text=text, command=lambda az=az, el=el: self.set_target(az, el),
                      **opts).pack(side='left', padx=2, pady=3)
        self.describe_model()
        # Roll slider, in the side panel under the joint bars.
        side = tk.Frame(self.canvas, bg='#101418')
        tk.Label(side, text='Camera roll setpoint (deg)   [ / ] = ±5', bg='#101418', fg='#9fb0bf',
                 font=('Segoe UI', 9)).pack(anchor='w')
        self.roll_var = tk.DoubleVar(value=0.0)
        tk.Scale(side, from_=-ROLL_RANGE, to=ROLL_RANGE, orient='horizontal', resolution=1, length=self.SIDE - 70,
                 variable=self.roll_var, command=lambda v: self.c.set_roll(float(v)), takefocus=0,
                 bg='#101418', fg='#e6edf3', troughcolor='#26303a', highlightthickness=0,
                 font=('Segoe UI', 8)).pack(side='left')
        tk.Button(side, text='0', width=2, command=lambda: self.set_roll(0.0), **opts).pack(side='left', padx=4)
        self.canvas.create_window(self.W + 10, 330, anchor='nw', window=side)

    def set_roll(self, deg):
        deg = max(-ROLL_RANGE, min(ROLL_RANGE, deg))
        self.roll_var.set(deg)
        self.c.set_roll(deg)

    def current_geometry(self):
        b = self.base_geom
        polarity = tuple(-1 if f.get() else 1 for f in self.flips)
        return Geometry(**{**asdict(b), 'polarity': polarity})

    def apply_geometry(self):
        self.geom = self.current_geometry()
        self.c.set_geometry(self.geom)
        self.describe_model()

    def describe_model(self):
        g = self.geom
        sent = [p * x for p, x in zip(g.polarity, g.reference_deg)]
        self.model_text.set(f'rest (az 0, el {g.reference_el_deg:+.0f}) = motors ' + '  '.join(f'M{i + 1} {round(v) + 0:+d}' for i, v in enumerate(sent))
                            + '   ')

    def save(self):
        if not self.save_path:
            return
        self.geom.save(self.save_path)
        self.model_text.set(self.model_text.get().rstrip() + f'   saved to {self.save_path}   ')

    # map <-> angles (degrees)
    def to_xy(self, az, el):
        lo, hi = EL_RANGE
        return 20 + (az + 180) / 360 * (self.W - 40), 20 + (hi - el) / (hi - lo) * (self.H - 40)

    def from_xy(self, x, y):
        lo, hi = EL_RANGE
        az = (x - 20) / (self.W - 40) * 360 - 180
        el = hi - (y - 20) / (self.H - 40) * (hi - lo)
        return max(-180, min(180, az)), max(lo, min(hi, el))

    def draw_grid(self):
        cv = self.canvas
        x0, y0 = self.to_xy(-180, EL_RANGE[1]); x1, y1 = self.to_xy(180, EL_RANGE[0])
        cv.create_rectangle(x0, y0, x1, y1, outline='#3a4450')
        for az in range(-180, 181, 30):
            x, _ = self.to_xy(az, 0)
            cv.create_line(x, y0, x, y1, fill='#1f272f' if az else '#3a4450')
            cv.create_text(x, y1 + 12, text=f'{az}', fill='#7f8b96', font=('Segoe UI', 8))
        for el in range(int(EL_RANGE[0]), int(EL_RANGE[1]) + 1, 15):
            _, y = self.to_xy(0, el)
            cv.create_line(x0, y, x1, y, fill='#1f272f' if el else '#3a4450')
            cv.create_text(x0 - 2, y, text=f'{el}', fill='#7f8b96', anchor='e', font=('Segoe UI', 8))
        cv.create_text(x0, y1 + 26, anchor='w', fill='#7f8b96', font=('Segoe UI', 9),
                       text='azimuth (deg) →    elevation (deg) ↑    hold left button to steer · space: follow · H: home · Esc: land & quit')

    def press(self, event, down):
        self.held = down
        if down:
            self.move(event)

    def toggle(self):
        self.follow = not self.follow

    def move(self, event):
        if (self.held or self.follow) and event.x <= self.W:
            self.set_target(*self.from_xy(event.x, event.y))

    def nudge(self, da, de):
        self.set_target(max(-180, min(180, self.aim_deg[0] + da)),
                        max(EL_RANGE[0], min(EL_RANGE[1], self.aim_deg[1] + de)))

    def set_target(self, az, el):
        self.aim_deg = [az, el]
        self.c.aim(D(az), D(el))

    def close(self):
        snap = self.c.snapshot()
        if snap['state'] in ('done', 'stopped') or not self.c.is_alive():
            self.root.destroy()
        else:
            self.c.quit.set()

    def redraw(self):
        s = self.c.snapshot()
        self.geom = s['geom']
        cv = self.canvas
        cv.delete('live')
        # where the camera points now (encoders) and its trail
        maz, mel = (DEG(v) for v in az_el(forward(self.geom, s['model'])))
        self.trail = (self.trail + [self.to_xy(maz, mel)])[-60:]
        for (xa, ya), (xb, yb) in zip(self.trail, self.trail[1:]):
            if abs(xa - xb) < self.W / 2:
                cv.create_line(xa, ya, xb, yb, fill='#2f7d6d', width=2, tags='live')
        x, y = self.trail[-1]
        cv.create_oval(x - 6, y - 6, x + 6, y + 6, fill='#3ad6b0', outline='', tags='live')
        # the IK's reachable aim
        gaz, gel = (DEG(v) for v in az_el(forward(self.geom, s['goal'])))
        x, y = self.to_xy(gaz, gel)
        cv.create_oval(x - 10, y - 10, x + 10, y + 10, outline='#f2c14e', width=2, tags='live')
        # the requested target
        taz, tel = (DEG(v) for v in az_el(s['target']))
        x, y = self.to_xy(taz, tel)
        color = '#ff6b6b' if DEG(s['residual']) > 1 else '#e6edf3'
        cv.create_line(x - 12, y, x + 12, y, fill=color, width=2, tags='live')
        cv.create_line(x, y - 12, x, y + 12, fill=color, width=2, tags='live')
        # side panel: joints
        px = self.W + 10
        lines = [f'target  az {taz:+6.1f}  el {tel:+5.1f}',
                 f'camera  az {maz:+6.1f}  el {mel:+5.1f}',
                 f'off target {DEG(np.arccos(np.clip(np.dot(s["target"], forward(self.geom, s["model"])), -1, 1))):5.1f} deg',
                 f'camera roll {DEG(roll(self.geom, s["model"])):+5.1f} deg (set {s["roll_set"]:+.0f})',
                 'OUT OF REACH' if DEG(s['residual']) > 1 else '',
                 f'loop {s["rate"]:4.0f} Hz   ' + ('JOINT TEST POSE' if s['holding'] else
                                                    'FOLLOW' if self.follow else
                                                    'steering' if self.held else 'holding')]
        for k, text in enumerate(lines):
            cv.create_text(px, 22 + 18 * k, anchor='w', text=text, tags='live', font=('Consolas', 10),
                           fill='#ff6b6b' if text == 'OUT OF REACH' else '#e6edf3')
        for i, ((lo, hi), name) in enumerate(zip(self.geom.limits_deg, NAMES)):
            top = 150 + 60 * i
            cv.create_text(px, top, anchor='w', text=f'{name}: cmd {DEG(s["set"][i]):+6.1f}  meas {DEG(s["measured"][i]):+6.1f}',
                           fill='#e6edf3', font=('Consolas', 9), tags='live')
            x0, x1 = px, px + self.SIDE - 30
            cv.create_rectangle(x0, top + 12, x1, top + 26, outline='#3a4450', tags='live')
            for val, col, w in ((s['set'][i], '#f2c14e', 3), (s['measured'][i], '#3ad6b0', 2)):
                xv = x0 + (DEG(val) - lo) / (hi - lo) * (x1 - x0)
                cv.create_line(xv, top + 10, xv, top + 28, fill=col, width=w, tags='live')
        cv.create_text(px, self.H + 10, anchor='w', width=self.SIDE - 20, text=s['message'], tags='live',
                       fill='#ff6b6b' if s['state'] == 'stopped' else '#9fb0bf', font=('Segoe UI', 9))
        if s['state'] == 'done' and self.c.quit.is_set():
            self.root.after(400, self.root.destroy)
            return
        self.root.after(33, self.redraw)


def parse_signs(text):
    signs = tuple(int(x) for x in text.split(','))
    if len(signs) != 3 or any(s not in (1, -1) for s in signs):
        raise argparse.ArgumentTypeError('three of 1/-1, e.g. 1,-1,1')
    return signs


def parse_floats(text):
    values = tuple(float(x) for x in text.split(','))
    if len(values) != 3:
        raise argparse.ArgumentTypeError('three angles in degrees, e.g. 0,90,0')
    return values


def main():
    from motor_profiles import AXIS_HOME_DEG
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', default='COM5')
    ap.add_argument('--dry-run', action='store_true', help='simulated gimbal, no hardware')
    ap.add_argument('--geometry', default=GEOMETRY_FILE,
                    help='saved geometry (the Save button writes it); defaults are used if missing')
    ap.add_argument('--polarity', type=parse_signs, help='motor polarities, e.g. 1,1,-1 (overrides the file)')
    ap.add_argument('--signs', type=parse_signs, help='model joint signs, e.g. -1,1,-1 (overrides the file)')
    ap.add_argument('--facing', type=int, choices=(1, -1), help='flip which way is forward (overrides the file)')
    ap.add_argument('--camera-el', type=float,
                    help="camera elevation at the rest pose, deg (default -90: straight down; overrides the file)")
    ap.add_argument('--lift', type=float, help='preferred M2 angle while pointing, deg (default: reference pose)')
    ap.add_argument('--start', type=parse_floats,
                    help='motor angles (deg) the axes read where they are at connect (default: the '
                         'profile rest pose, 0,90,45: M2 on its counterweight at 90, M3 resting at 45)')
    ap.add_argument('--speed', type=float, default=1.0, help='scale the joint speed/accel limits (max 1.5)')
    ap.add_argument('--log', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs', 'pointing',
                                                  time.strftime('point-%Y%m%d-%H%M%S.csv')),
                    help='per-tick CSV of aims, setpoints and encoder angles (default logs/pointing/); "" for none')
    args = ap.parse_args()
    if args.start is None:
        args.start = tuple(float(AXIS_HOME_DEG[a]) for a in (1, 2, 3))
    if not 0 < args.speed <= 1.5:
        ap.error('--speed must be in (0, 1.5]')
    overrides = {k: v for k, v in (('signs', args.signs), ('polarity', args.polarity), ('facing', args.facing),
                                   ('reference_el_deg', args.camera_el)) if v is not None}
    if os.path.exists(args.geometry):
        geom = Geometry.load(args.geometry, **overrides)
        print(f'Geometry from {args.geometry}: polarity {geom.polarity}, facing {geom.facing}')
    else:
        geom = Geometry(**overrides)
    if args.lift is not None:
        lo, hi = geom.limits_deg[1]
        if not lo <= args.lift <= hi:
            ap.error(f'--lift must be within M2 limits {lo}..{hi}')
        geom = Geometry(**{**asdict(geom), 'rest_deg': (geom.rest_deg[0], args.lift, geom.rest_deg[2])})
    pointer = Pointer(geom, args.speed, args.start)
    if args.dry_run:
        gimbal, setup = SimGimbal([D(x) for x in args.start]), (lambda g: None)
    else:
        from stm32h7_driver import GimbalDriver
        gimbal = GimbalDriver(args.port)

        def setup(g):
            g.setup_rig(home=[D(x) for x in args.start])
    ctrl = Controller(gimbal, pointer, setup, args.log or None)
    root = tk.Tk()
    App(root, ctrl, geom, args.geometry)
    ctrl.start()
    try:
        root.mainloop()
    finally:
        ctrl.quit.set()
        ctrl.join(timeout=8)
        try:
            gimbal.estop()
        except Exception:
            pass
        gimbal.close()


if __name__ == '__main__':
    main()
