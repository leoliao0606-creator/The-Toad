"""Per-motor setup defaults shared by GimbalDriver, the GUI and the bench tests.

Values feed GimbalDriver.setup_axis(). The FIT1036 gains are bench-tuned on a
bare rotor (VALIDATION.md). The GM5208 values are untuned starting points:
retune both with the camera payload mounted.
"""
import math


# Motor supply on the bench, in volts. CONFIG must match the real supply: the
# drive turns each voltage command into a PWM duty using it, so a wrong value
# scales every voltage, including the safety caps (12 V configured on a 20 V
# supply drove 1.67x the commanded voltage until 2026-12-03).
SUPPLY_V = 20

PROFILES = {
    'fit1036': {
        'label': 'DFRobot FIT1036 4015 · AS5600 I2C',
        'pole_pairs': 11,
        'volts': 6, 'speed': 8, 'alignment': 1,
        'velocity_pi': (.4, 8), 'position_p': 60,
        'allow_weak': True,  # this motor's built-in AS5600 reports a weak field
    },
    'gm5208': {
        # iFlight GM5208-12: 12N14P, 15.2 ohm, 3-5S, ~24 rpm/V; AS5048A read over
        # its PWM lead (~1 kHz frames). Heavier rotor and a slower encoder than
        # the FIT1036, hence softer gains and a stronger alignment.
        'label': 'iFlight GM5208-12 · AS5048A PWM',
        'pole_pairs': 7,
        'volts': 10, 'speed': 6, 'alignment': 2,
        'velocity_pi': (.3, 5), 'position_p': 30,
        'allow_weak': False,
    },
    'gm5208_base': {
        # The base GM5208 carries the whole arm. The bare-rotor gains above
        # oscillated (10 deg step: 18 deg overshoot, growing); a bounded sweep
        # on 2026-12-03 picked more velocity damping and less integral:
        # 5 deg step 1.4 deg overshoot, 360 ms settle; 1 Hz sine 0.57 deg RMS.
        # That sweep ran with CONFIG at 12 V on a 20 V supply, so its 1.6 / 2
        # velocity gains are 2.7 / 3.3 in true volts.
        # brake 20 rad/s^2 (firmware 14): 90 deg step overshoot 33 -> 2.7 deg,
        # settle 1.0 -> 0.64 s at 10 V; 0 turns it off.
        # Retuned 2026-12-04 with the camera weight and M2 counterweight, at
        # the level pose (0, 90, 45): velocity P 2.7 overshot 5.3 deg on a
        # 20 deg step and took >1.5 s; P 10 overshoots 0.7-0.9 deg, settles
        # in 0.45-0.5 s, holds 0.08 deg. Stable up to 14 (hum rises).
        'label': 'iFlight GM5208-12 · base (loaded) · AS5048A PWM',
        'pole_pairs': 7,
        'volts': 10, 'speed': 6, 'alignment': 2,
        'velocity_pi': (10, 3.3), 'position_p': 25, 'brake': 20,
        'allow_weak': False,
    },
    'gm5208_joint': {
        # Axis 2 (first joint): angled axis with an off-center fixture. Holding
        # it takes about 8 V x sin(angle from where it hangs), so 10 V leaves
        # ~2 V near horizontal. 3 V calibration could not lift it (14 of 51
        # deg); 6 V works and repeats to 0.03 rad electrical. Velocity 3/10
        # with position 25 chattered at the hanging point on a 0.02 s filter,
        # so it uses 0.04 s. Tuned 2026-12-03 with axis 1 holding center.
        # 2026-12-04, camera weight + counterweight (rests at 90, about
        # 9 V x sin(M2 - 90) toward it), 11.5 V cap: 3/10/25 is still best
        # (more velocity gain rang longer); filter 0.02 cuts the 20 deg step
        # overshoot 1.5 -> 0.8 deg, settle 0.6-1.1 s, holds 0.07 deg.
        'label': 'iFlight GM5208-12 · joint 1 (angled, loaded) · AS5048A PWM',
        'pole_pairs': 7,
        'volts': 11.5, 'speed': 6, 'alignment': 6,
        'velocity_pi': (3, 10), 'position_p': 25, 'brake': 20, 'filter': 0.02,
        'home_deg': 90,   # rests on its counterweight at 90 (2026-12-04)
        'allow_weak': False,
    },
    'fit1036_joint': {
        # Axis 3 (second joint) on the Teensy rig. Its AS5600 sits at the end
        # of a ~1.5 m I2C run past the motors; firmware 16 bridges the odd
        # corrupted/failed read by extrapolation, so 400 kHz works (100 kHz
        # slowed the whole control loop to 580 us). The bare-rotor gains
        # (.4/8, 60) overshot 5 deg on a 10 deg step and oscillated against
        # the joint load; .6/4 with position 30: 10 deg steps overshoot
        # 0.5-0.8 deg and settle in 0.2-0.28 s, 1 Hz sine 0.6 deg RMS
        # (2026-12-03, axes 1-2 disabled).
        # 2026-12-04 with the camera weight (rests at 45, about 10 V x
        # sin(M3 - 45) toward it, so +/-35 deg is the most 6 V holds):
        # velocity P .9 overshoots 0.9-1.6 deg on 10-20 deg steps, settles
        # 0.6-0.9 s; it hunts from 1.6 and oscillates at 2.2.
        'label': 'DFRobot FIT1036 4015 · joint 2 · AS5600 I2C (long bus)',
        'pole_pairs': 11,
        'volts': 6, 'speed': 8, 'alignment': 1,
        'velocity_pi': (.9, 4), 'position_p': 30,
        'home_deg': 45,   # rests balanced at 45, level ahead (2026-12-04)
        # 400 kHz with the firmware's maximum I2C glitch filter (2026-12-07):
        # under 25 kHz PWM it bridges gaps of at most ~0.5 ms; 100 kHz had
        # fewer errors but 1.5-2 ms gaps.
        'allow_weak': True, 'i2c_hz': 400000,
    },
}

# Motor per axis on the Teensy 4.1 rig (docs/teensy41-wiring.html): axis 1 is
# the base, axis 2 the first joint, axis 3 the second joint. The Nucleo bench
# used {1: fit1036, 2: gm5208}.
AXIS_PROFILES = {1: 'gm5208_base', 2: 'gm5208_joint', 3: 'fit1036_joint'}
AXIS_NAMES = {1: 'base', 2: 'first joint', 3: 'second joint'}
# What each axis reads where it rests at connect (setup_motor sends
# ZERO axis home, firmware 18+): base at cable-neutral, M2 on its
# counterweight at 90, M3 balanced at 45. This is the level-ahead pose.
AXIS_HOME_DEG = {axis: PROFILES[name].get('home_deg', 0) for axis, name in AXIS_PROFILES.items()}
# Firmware voltage caps per axis on this rig (continuous, timed burst), from
# AXIS_CONTINUOUS_V / AXIS_BURST_V in include/board_config.h.
AXIS_VOLTAGE_CAPS = {1: (10, 11), 2: (11.5, 11.5), 3: (6, 8)}
# Calibration sweep voltage caps per axis (AXIS_ALIGN_V, firmware 15+).
AXIS_ALIGN_CAPS = {1: 6, 2: 8, 3: 3}
# Axis 1 cable wind-up (intentional): drive voltage rises from about +300 deg
# and -280 deg of the zero taken on 2026-12-03, so keep base moves within
# about +/-280 deg of center. Unpowered, the cables pull the base back ~11 deg.


def setup_kwargs(name, **overrides):
    """setup_axis() keyword arguments for a profile, with optional overrides."""
    if name not in PROFILES:
        raise ValueError('Unknown motor profile %r; choose from %s' % (name, ', '.join(PROFILES)))
    values = {k: v for k, v in PROFILES[name].items() if k not in ('label', 'home_deg')}
    values.setdefault('supply', SUPPLY_V)
    values['home'] = math.radians(PROFILES[name].get('home_deg', 0))   # rest angle, rad
    values.update(overrides)
    return values
