"""Azimuth/elevation pointing kinematics for the three-axis arm.

The arm is a spherical wrist: all three joint axes meet at one point above
the base, and the red camera mount's forward axis passes through it.
The rig (2026-12-04), at home:

  M1 (base)    vertical.
  M2           tilted `m2_tilt_deg` (45) from vertical.
  M3           tilted `m3_tilt_deg` (45) from vertical, leaning the other
               way in the same vertical plane, so M2 and M3 are 90 deg apart.
  Camera       the camera's axis is perpendicular to M3's axis.

The reference pose `reference_deg` (M1 0, M2 +90, M3 +45) is the rig's rest
pose. M2 at 90 lays M3's axis horizontal, so from there M3 alone tilts the
camera in the vertical plane through "forward" (the horizontal direction
perpendicular to M3), with no roll, and the base pans: a pan/tilt head.
Roll needs M2 to leave 90. `reference_el_deg` is the camera's elevation at
the reference pose, in that plane: -90 since the camera went on
(2026-12-07), so the rig rests looking straight down with the top of the
image toward forward; 0 is level ahead (the 2026-12-04 model).
`facing` (+1/-1) picks which of the two horizontal directions
perpendicular to M3 is forward. If a motor turns the other way than the
model, flip its `polarity` (a checkbox per motor in point_gimbal.py): that
reverses the motor's command, not the model.

World frame: z up; x = forward, so azimuth 0 is where the camera faces
once tilted up from rest, and (az 0, el reference_el_deg) solves to
exactly the reference pose. The rig rests at (0, 90, 45) since the
counterweight (2026-12-04); setup_motor tells each axis its rest angle
(motor_profiles.AXIS_HOME_DEG). `signs` flips a joint whose positive direction turns
the other way about its axis (u2 and u3 point out of each motor's face, u1
up).

Three joints point a two-dimensional direction, so one degree of freedom is
spare: the camera's roll about its forward axis. solve() steers it to a
roll setpoint (`roll_target`, 0 = upright as at the reference pose) with
`level_weight`; a weak pull toward the rest pose picks between equivalent
solutions.
"""
from dataclasses import dataclass, asdict, fields
import functools
import json
import math

import numpy as np

D = math.radians


@dataclass
class Geometry:
    m2_tilt_deg: float = 45.0
    m3_tilt_deg: float = 45.0
    facing: int = 1               # which way along the perpendicular to M3 is forward
    # A positive base command turns clockwise seen from above (rig,
    # 2026-12-04); M2 and M3 turn opposite ways, which makes the reference
    # pose level.
    signs: tuple = (-1, 1, 1)
    offsets_deg: tuple = (0.0, 0.0, 0.0)
    # Motor polarity: motor command = polarity * model joint angle (and
    # model angle = polarity * measured). Flipping one reverses that motor
    # without touching the model, so targets and predictions stay put.
    # Only point_gimbal.py applies it; the kinematics here are model-space.
    polarity: tuple = (1, 1, 1)
    # Joint limits in degrees: base cable wind-up (+/-280 measured); M2 held
    # +/-90 with 2 V of its 10 V spare and its travel is < 180; M3 is light.
    limits_deg: tuple = ((-200, 200), (-120, 120), (-120, 120))
    # The rest pose (joint angles, degrees): defines azimuth 0 and the
    # mount's upright roll. On the rig 2026-12-04: M2 +90, M3 +45.
    reference_deg: tuple = (0.0, 90.0, 45.0)
    # Camera elevation at the reference pose: -90 = straight down, the rig
    # with its camera on (2026-12-07); 0 = level ahead (camera weight only).
    reference_el_deg: float = -90.0
    rest_deg: tuple = (0.0, 90.0, 45.0)     # preferred posture (= reference)
    rest_weights: tuple = (0.002, 0.01, 0.005)
    # Use the spare degree of freedom to keep the red mount upright (its
    # top face level side to side, like a camera horizon). 0 frees the roll.
    level_weight: float = 0.5

    def frame(self):
        """(u1, u2, u3, boresight, up) at home, in the world frame. `up` is
        the mount's upright direction (perpendicular to the boresight)."""
        return _frame(self.m2_tilt_deg, self.m3_tilt_deg, int(self.facing),
                      tuple(self.signs), tuple(self.offsets_deg), tuple(self.reference_deg),
                      float(self.reference_el_deg))

    def axes_home(self):
        return self.frame()[:3]

    def boresight_home(self):
        return self.frame()[3]

    def save(self, path):
        with open(path, 'w') as f:
            json.dump(asdict(self), f, indent=1)

    @classmethod
    def load(cls, path, **overrides):
        with open(path) as f:
            data = json.load(f)
        known = {f.name for f in fields(cls)}
        data = {k: v for k, v in data.items() if k in known}   # drop retired keys
        data = {k: tuple(tuple(x) if isinstance(x, list) else x for x in v) if isinstance(v, list) else v
                for k, v in data.items()}
        data.update(overrides)
        return cls(**data)


def rotation(axis, angle):
    """Rodrigues rotation matrix about a unit axis."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


@functools.lru_cache(maxsize=64)
def _frame(t2, t3, facing, signs, offsets, reference, reference_el=0.0):
    t2, t3 = D(t2), D(t3)
    z = np.array([0.0, 0.0, 1.0])
    # Photo frame: x right, y into the picture, z up.
    u2 = np.array([math.sin(t2), 0.0, math.cos(t2)])
    u3 = np.array([-math.sin(t3), 0.0, math.cos(t3)])
    # At the reference pose, forward is horizontal and perpendicular to M3's
    # axis. The camera looks along forward tilted by reference_el in the
    # vertical plane through it (a turn about M3's axis), its 'up' tilted
    # with it: upright when level, toward forward when looking straight
    # down. Carry both back to the home pose.
    r_ref = _chain((z, u2, u3), signs, offsets, [D(a) for a in reference])
    f_ref = np.cross(r_ref @ u3, z)
    if np.linalg.norm(f_ref) < 1e-6:
        raise ValueError("M3's axis is vertical at the reference pose; forward is undefined")
    f_ref = facing * f_ref / np.linalg.norm(f_ref)
    e = D(reference_el)
    b_ref = math.cos(e) * f_ref + math.sin(e) * z
    up_ref = -math.sin(e) * f_ref + math.cos(e) * z
    b, up = r_ref.T @ b_ref, r_ref.T @ up_ref
    # Turn the frame so forward is +x.
    r = rotation(z, -math.atan2(f_ref[1], f_ref[0]))
    out = (z, r @ u2, r @ u3, r @ b, r @ up)
    for v in out:
        v.setflags(write=False)
    return out


def _chain(axes, signs, offsets, q):
    """Rotation of the mount from home for joint angles q, given home axes."""
    u1, u2, u3 = axes
    a = [signs[i] * (q[i] + D(offsets[i])) for i in range(3)]
    r1 = rotation(u1, a[0])
    r12 = rotation(r1 @ u2, a[1]) @ r1
    return rotation(r12 @ u3, a[2]) @ r12


def joint_frames(geom, q):
    """World-frame joint axes and the boresight for joint angles q (radians)."""
    u1, u2, u3 = geom.axes_home()
    a = [geom.signs[i] * (q[i] + D(geom.offsets_deg[i])) for i in range(3)]
    r1 = rotation(u1, a[0])
    w2 = r1 @ u2
    r12 = rotation(w2, a[1]) @ r1
    w3 = r12 @ u3
    r123 = rotation(w3, a[2]) @ r12
    return (u1 * geom.signs[0], w2 * geom.signs[1], w3 * geom.signs[2]), r123 @ geom.boresight_home()


def body_rotation(geom, q):
    """Rotation of the red mount from home for joint angles q (radians)."""
    return _chain(geom.axes_home(), geom.signs, geom.offsets_deg, q)


def up_home(geom):
    """The mount's 'up' at home: the body direction that is straight up
    (perpendicular to the red axis) at the reference pose."""
    return geom.frame()[4]


def roll(geom, q):
    """Signed roll (radians) of the mount about its axis away from upright."""
    r = body_rotation(geom, q)
    b, n = r @ geom.boresight_home(), r @ up_home(geom)
    z = np.array([0.0, 0.0, 1.0])
    up = z - np.dot(z, b) * b
    if np.linalg.norm(up) < 1e-6:
        return 0.0          # pointing straight up or down: roll is undefined
    up /= np.linalg.norm(up)
    return math.atan2(float(np.dot(np.cross(up, n), b)), float(np.dot(up, n)))


def forward(geom, q):
    """Unit boresight direction for joint angles q (radians)."""
    return joint_frames(geom, q)[1]


def direction(az, el):
    """Unit vector for azimuth (from +x toward +y) and elevation, radians."""
    return np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])


def az_el(v):
    """(azimuth, elevation) of a direction; azimuth 0 straight up or down,
    where it is undefined (the rig rests looking straight down)."""
    v = np.asarray(v, float)
    norm = np.linalg.norm(v)
    el = math.asin(max(-1.0, min(1.0, v[2] / norm)))
    if math.hypot(v[0], v[1]) < 1e-9 * norm:
        return 0.0, el
    return math.atan2(v[1], v[0]), el


def angle_between(a, b):
    return math.acos(max(-1.0, min(1.0, float(np.dot(a, b)))))


def _tasks(geom, q, target, rest, w, roll_target=0.0):
    """Primary task (pointing error, 3) and secondary task (roll, rest pull)."""
    r = body_rotation(geom, q)
    b, n = r @ geom.boresight_home(), r @ up_home(geom)
    # Roll error: the mount's 'up' minus upright (the vertical plane through
    # its axis). Zero only when upright, not upside down; scaled by how
    # horizontal the axis is, so it fades out near straight up/down, where
    # roll is undefined.
    up = np.array([0.0, 0.0, 1.0]) - b[2] * b
    if roll_target:
        # Upright turned by the roll setpoint about the forward axis.
        up = math.cos(roll_target) * up + math.sin(roll_target) * np.cross(b, up)
    level = geom.level_weight * (np.linalg.norm(up) * n - up)
    return b - target, np.concatenate([level, w * (q - rest)])


MERIT_POINTING = 1e4   # pointing error outweighs the roll/rest terms in line searches


def _cap(step, limit=0.5):
    """Scale a joint step down to at most `limit` rad on any joint. Uniform
    scaling keeps its direction; clipping each joint separately bent a
    roll-only step off the pointing-preserving direction, and the line
    search then rejected every trial (rolls of 30 deg or more never moved)."""
    biggest = np.max(np.abs(step))
    return step * (limit / biggest) if biggest > limit else step


def _damped_pinv(j, damping):
    return j.T @ np.linalg.inv(j @ j.T + damping ** 2 * np.eye(j.shape[0]))


def _solve_from(geom, target, q0, iterations=40, damping=0.03, roll_target=0.0, unwind=True, align_base=True):
    """Joint angles (radians) that point the red axis along `target`.

    Task-priority Gauss-Newton from the warm start q0 (pass the previous
    solution for smooth tracking): pointing first; then, only in the joint
    motion that leaves the pointing unchanged, keep the mount upright
    (level_weight) and stay near the rest pose. Joint limits are respected.
    Returns (q, residual pointing angle in radians).

    align_base=False skips the first base turn toward the target azimuth: the
    joints then move only as far as the warm start needs. Near straight down
    the azimuth is ill-defined (a target crossing under the camera flips it by
    180 deg), so image-based tracking around the camera-down rest pose uses it
    (deploy/jetson_nano/arm_tracking.py).
    """
    lo = np.array([D(l) for l, _ in geom.limits_deg])
    hi = np.array([D(h) for _, h in geom.limits_deg])
    rest = np.array([D(r) for r in geom.rest_deg])
    w = np.array(geom.rest_weights, float)
    q = np.clip(np.array(q0, float), lo, hi)
    # Base: start from the warm start's shortest turn toward the target
    # azimuth. Tracking (a small turn) past a cable limit stops at the limit
    # (the aim is reported out of reach) rather than unwinding a full turn:
    # a 360 deg spin mid-drag is far worse than a few degrees short at the
    # map's edge. A big re-aim may still go the other way round (unwind,
    # never while tracking: solve(seeds=False)).
    az_now, _ = az_el(forward(geom, q))
    az_goal, el_goal = az_el(target)
    if align_base and math.cos(el_goal) > 0.05:
        turn = math.atan2(math.sin(az_goal - az_now), math.cos(az_goal - az_now))
        q1 = q[0] + geom.signs[0] * turn   # azimuth grows with signs[0] * q1
        if not unwind or abs(turn) < D(30) or lo[0] <= q1 <= hi[0]:
            q[0] = min(hi[0], max(lo[0], q1))
        else:
            q[0] = next((c for c in (q1 - 2 * math.pi, q1 + 2 * math.pi) if lo[0] <= c <= hi[0]),
                        min(hi[0], max(lo[0], q1)))
    h = 1e-6
    for _ in range(iterations):
        ep, es = _tasks(geom, q, target, rest, w, roll_target)
        cols = [_tasks(geom, q + h * e, target, rest, w, roll_target) for e in np.eye(3)]
        jp = np.column_stack([(c[0] - ep) / h for c in cols])
        js = np.column_stack([(c[1] - es) / h for c in cols])
        free = np.ones(3, bool)
        for _ in range(3):
            # Active set: a joint pinned at a limit and pushed further is
            # frozen, so the other joints take over its share.
            m = np.diag(free.astype(float))
            jpm, jsm = jp @ m, js @ m
            pinv = _damped_pinv(jpm, damping)
            step1 = -pinv @ ep
            null = m - pinv @ jpm                     # motions that keep the pointing
            step = step1 + null @ (-_damped_pinv(jsm @ null, damping) @ (es + jsm @ step1))
            pushed = free & (((q <= lo + 1e-9) & (step < 0)) | ((q >= hi - 1e-9) & (step > 0)))
            if not pushed.any():
                break
            free &= ~pushed
        step = _cap(step)
        if np.max(np.abs(step)) < 1e-7:
            break
        # Backtrack until the merit (pointing first, by far) improves. Where
        # the mount can't be fully upright the roll task has a nonzero
        # minimum, and plain Gauss-Newton steps wander around it: the goal
        # jittered several degrees from one 20 ms tick to the next.
        merit = MERIT_POINTING * (ep @ ep) + es @ es
        for _ in range(8):
            trial = np.clip(q + step, lo, hi)
            tp, ts = _tasks(geom, trial, target, rest, w, roll_target)
            if MERIT_POINTING * (tp @ tp) + ts @ ts < merit:
                break
            step = step / 2
        else:
            break                                   # no descent left: converged
        q = trial
    # Damping lets a little of the secondary task leak into the pointing near
    # singular poses; finish with pointing-only steps.
    for _ in range(10):
        ep, _ = _tasks(geom, q, target, rest, w, roll_target)
        if np.linalg.norm(ep) < 1e-7:
            break
        jp = np.column_stack([(_tasks(geom, q + h * e, target, rest, w, roll_target)[0] - ep) / h for e in np.eye(3)])
        free = np.ones(3, bool)
        for _ in range(3):
            m = np.diag(free.astype(float))
            step = -(m @ _damped_pinv(jp @ m, 1e-3) @ ep)
            pushed = free & (((q <= lo + 1e-9) & (step < 0)) | ((q >= hi - 1e-9) & (step > 0)))
            if not pushed.any():
                break
            free &= ~pushed
        q = np.clip(q + _cap(step), lo, hi)
    return q, angle_between(forward(geom, q), target)


# Extra starting poses (M2, M3 in degrees) for when the warm start lands in a
# local minimum: the wrist has two branches for most directions.
SEEDS_DEG = ((0, 0), (-60, 0), (60, 60), (0, -60), (-90, 30), (90, 90), (30, -40), (-30, 60))


def solve(geom, target, q0, tolerance_deg=0.05, seeds=True, roll_target=0.0, align_base=True):
    """Joint angles (radians) that point the red axis along `target`.

    Pointing comes first; the spare freedom keeps the mount upright
    (level_weight) and near the rest pose; joint limits are respected. Warm
    starts from q0 (pass the previous solution for smooth tracking) and, if
    that misses by more than tolerance_deg, retries from SEEDS_DEG and keeps
    the reachable solution nearest q0 (seeds=False: warm start only, which
    never changes wrist branch). roll_target (radians) turns the camera
    about its forward axis from upright. align_base=False: no first base turn
    toward the target azimuth (see _solve_from). Returns (q, residual pointing
    angle).
    """
    target = np.asarray(target, float)
    target = target / np.linalg.norm(target)
    q0 = np.array(q0, float)
    best = _solve_from(geom, target, q0, roll_target=roll_target, unwind=seeds, align_base=align_base)
    if best[1] <= D(tolerance_deg) or not seeds:
        return best
    for m2, m3 in SEEDS_DEG:
        cand = _solve_from(geom, target, np.array([q0[0], D(m2), D(m3)]), roll_target=roll_target,
                           align_base=align_base)
        if cand[1] <= D(tolerance_deg) and (best[1] > D(tolerance_deg) or
                                             np.sum(np.abs(cand[0] - q0)) < np.sum(np.abs(best[0] - q0))):
            best = cand
        elif best[1] > D(tolerance_deg) and cand[1] < best[1]:
            best = cand
    return best
