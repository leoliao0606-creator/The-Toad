"""Play an annoying jingle on a gimbal motor, on repeat, using its windings as
a speaker (Teensy 4.1 rig, firmware 17's TONE command).

    python buzz_jingle.py --dry-run                     # notes and timing, no hardware
    python buzz_jingle.py --port COM5                   # axis 3 (FIT1036), default tune
    python buzz_jingle.py --port COM5 --tune elise --volume 4
    python buzz_jingle.py --list                        # the built-in tunes
    python buzz_jingle.py --port COM5 --bpm 140 --notes "E5:.5 G5:.5 A5:1 R:.5 A5:.5"  # your own tune

How it sounds: the axis is ENABLEd and holds where it sits; each note is one
`TONE axis hz volts ms` command, which adds an audible AC voltage on top of the
hold. The firmware clamps tone + hold to the axis's continuous voltage cap,
ends every note by itself and silences it on DISABLE, ESTOP, a fault or the
1 s heartbeat timeout.

Before starting: close point_gimbal.py, the GUI and any console (one program
per COM port). The axis loads its saved calibration and zeroes where it sits;
nothing sweeps. Ctrl+C silences the motor, glides the axis back to where it
started and releases it. A fault, or the axis drifting more than 10 deg, stops
everything at once (ESTOP). Feel the motor now and then on long runs: nothing
measures its temperature.

Axis 2 (first joint) is refused: it is gravity-loaded and drops when released.
"""
import argparse, math, signal, sys, threading, time

from motor_profiles import AXIS_PROFILES, AXIS_VOLTAGE_CAPS
from stm32h7_driver import DriverError, GimbalDriver

# Firmware TONE limits (include/tone_policy.h).
TONE_MIN_HZ, TONE_MAX_HZ = 50.0, 2000.0
TONE_MIN_MS, TONE_MAX_MS = 10, 3000
PLAYABLE_AXES = (1, 3)
DRIFT_STOP = math.radians(10)
POLL_S = 0.05          # fault / drift check between notes
STREAM_RENEW_S = 30    # keep telemetry flowing: avoids Windows USB stalls
GLIDE_S = 1.0

# Tunes: tempo (quarter notes per minute), pause between repeats (beats) and
# (note, beats) pairs. 'R' is a rest. Notes are scientific pitch (A4 = 440 Hz);
# small motors are loudest from about 500 Hz to 1.6 kHz, so most sit there.
TUNES = {
    'valse': dict(  # Tarrega's Gran Vals (1902): the classic phone ringtone
        about="Tarrega's Gran Vals phrase, the phone ringtone everyone knows",
        tempo=180, pause=2, notes=[
            ('E6', .5), ('D6', .5), ('F#5', 1), ('G#5', 1),
            ('C#6', .5), ('B5', .5), ('D5', 1), ('E5', 1),
            ('B5', .5), ('A5', .5), ('C#5', 1), ('E5', 1),
            ('A5', 3)]),
    'elise': dict(  # Beethoven, Fur Elise (1810), opening
        about='Fur Elise, the opening every piano student overplays',
        tempo=72, pause=1, notes=[
            ('E6', .25), ('D#6', .25), ('E6', .25), ('D#6', .25), ('E6', .25),
            ('B5', .25), ('D6', .25), ('C6', .25), ('A5', .5), ('R', .25),
            ('C5', .25), ('E5', .25), ('A5', .25), ('B5', .5), ('R', .25),
            ('E5', .25), ('G#5', .25), ('B5', .25), ('C6', .5), ('R', .25),
            ('E5', .25), ('E6', .25), ('D#6', .25), ('E6', .25), ('D#6', .25), ('E6', .25),
            ('B5', .25), ('D6', .25), ('C6', .25), ('A5', .5), ('R', .25),
            ('C5', .25), ('E5', .25), ('A5', .25), ('B5', .5), ('R', .25),
            ('E5', .25), ('C6', .25), ('B5', .25), ('A5', 1)]),
    'weasel': dict(  # traditional, the jack-in-the-box tune
        about="Pop Goes the Weasel, the jack-in-the-box tune",
        tempo=200, pause=1.5, notes=[
            ('C6', 1), ('C6', .5), ('D6', 1), ('D6', .5), ('E6', .5), ('G6', .5), ('E6', .5), ('C6', 1.5),
            ('C6', 1), ('C6', .5), ('D6', 1), ('D6', .5), ('E6', 1.5), ('C6', 1.5),
            ('C6', 1), ('C6', .5), ('D6', 1), ('D6', .5), ('E6', .5), ('G6', .5), ('E6', .5), ('C6', 1.5),
            ('A6', 1.5), ('D6', 1), ('F6', .5), ('E6', 1.5), ('C6', 1.5)]),
    'alarm': dict(  # original: a car alarm working through its routine
        about='a car alarm: whoops, then chirps, then a two-tone wail',
        tempo=240, pause=1, notes=(
            [(n, .25) for n in ('C5', 'E5', 'G5', 'C6', 'E6', 'G6')] * 2 +
            [('B6', .25), ('R', .25)] * 4 +
            [('A5', 1), ('D6', 1)] * 3)),
    'beeper': dict(  # original: an appliance that really wants you to know
        about='the microwave is done. The microwave is DONE.',
        tempo=150, pause=3, notes=[('A6', .75), ('R', .25)] * 3 + [('R', .5), ('E6', .25), ('A6', .25), ('E6', .25), ('A6', 1)]),
}
DEFAULT_TUNE = 'valse'

SEMITONE = {'C': -9, 'D': -7, 'E': -5, 'F': -4, 'G': -2, 'A': 0, 'B': 2}


def note_hz(name, transpose=0):
    """Frequency of a note name such as 'A4', 'F#5' or 'Bb3' (A4 = 440 Hz)."""
    letter, rest = name[0].upper(), name[1:]
    shift = 0
    while rest and rest[0] in '#b':
        shift += 1 if rest[0] == '#' else -1
        rest = rest[1:]
    if letter not in SEMITONE or not rest.lstrip('-').isdigit():
        raise ValueError(f'Bad note {name!r}')
    semis = SEMITONE[letter] + shift + 12 * (int(rest) - 4) + transpose
    return 440.0 * 2 ** (semis / 12)


def parse_notes(text):
    """Notes typed on the command line: 'E5:.5 G5:.5 R:1 A5:2' (note:beats,
    space- or comma-separated; R is a rest; beats default to 1)."""
    notes = []
    for token in text.replace(',', ' ').split():
        name, _, beats = token.partition(':')
        try:
            beats = float(beats) if beats else 1.0
        except ValueError:
            raise ValueError(f'Bad beats in {token!r}') from None
        if not 0 < beats <= 16:
            raise ValueError(f'Beats must be within 0..16 in {token!r}')
        if name.upper() != 'R':
            note_hz(name)                    # raises on a bad note name
        notes.append((name, beats))
    if not any(n.upper() != 'R' for n, _ in notes):
        raise ValueError('--notes needs at least one note')
    return notes


def schedule(tune, transpose=0, tempo_scale=1.0, legato=0.85):
    """Notes of one pass: list of (start_s, on_ms, hz, name), and the pass length in s.

    Each note sounds for `legato` of its slot (at least 15 ms of gap), so
    repeated notes stay separate.
    """
    beat = 60.0 / (tune['tempo'] * tempo_scale)
    t, events = 0.0, []
    for name, beats in tune['notes']:
        slot = beats * beat
        if name.upper() != 'R':
            on = min(slot * legato, slot - 0.015)
            on_ms = int(round(min(max(on * 1000, TONE_MIN_MS), TONE_MAX_MS)))
            events.append((t, on_ms, note_hz(name, transpose), name))
        t += slot
    return events, t + tune.get('pause', 0) * beat


def volume_volts(axis, volume):
    """Tone amplitude in volts: default 1 V under the axis's continuous cap
    (room for the hold), never above the cap."""
    cap = AXIS_VOLTAGE_CAPS[axis][0]
    if volume is None:
        return cap - 1.0
    if not volume > 0:
        raise ValueError('--volume must be above 0 V')
    return min(float(volume), float(cap))


def check_tune(events):
    bad = [(n, hz) for _, _, hz, n in events if not TONE_MIN_HZ <= hz <= TONE_MAX_HZ]
    if bad:
        raise ValueError('Notes outside %g..%g Hz: %s (try --transpose)' % (
            TONE_MIN_HZ, TONE_MAX_HZ, ', '.join(f'{n} {hz:.0f} Hz' for n, hz in bad)))


def tone_command(axis, hz, volts, ms, drive='Q'):
    return f'TONE {axis} {hz:.2f} {volts:.3f} {int(ms)} {drive.upper()}'


def print_plan(axis, tune_name, events, length, volts, drive):
    print(f'Tune {tune_name!r}: {TUNES[tune_name]["about"] if tune_name in TUNES else "your notes"}')
    print(f'Axis {axis}, {volts:.2f} V peak on {drive.upper()} (cap {AXIS_VOLTAGE_CAPS[axis][0]} V), '
          f'{len(events)} notes, {length:.2f} s per pass, repeats until Ctrl+C')
    print('   start   on_ms     Hz  note  command')
    for start, on_ms, hz, name in events:
        print(f'{start:8.3f} {on_ms:7d} {hz:6.0f}  {name:4s}  {tone_command(axis, hz, volts, on_ms, drive)}')


class Stopped(Exception):
    """The axis faulted, was disabled or drifted: everything was stopped."""


def check_axis(g, axis, home):
    f = g.positions()[axis - 1]
    if f['fault'] != 'NONE' or not f['enabled']:
        raise Stopped(f'axis {axis} stopped: {f["fault"]}')
    if abs(f['position'] - home) > DRIFT_STOP:
        raise Stopped(f'axis {axis} drifted {math.degrees(f["position"] - home):+.1f} deg')
    return f['position']


def play(g, axis, events, length, volts, drive, stop, clock=time.perf_counter, sleep=time.sleep,
         out=print, passes=0):
    """Loop the jingle until `stop` is set (or after `passes` passes, if not 0).
    Raises Stopped or DriverError on a fault."""
    home = check_axis(g, axis, g.positions()[axis - 1]['position'])
    streamed = polled = -1e9
    t0 = clock(); done = 0
    while not stop.is_set():
        for start, on_ms, hz, name in events:
            due = t0 + start
            while True:                      # wait for the note, checking the axis
                now = clock()
                if stop.is_set():
                    return home
                if now - streamed > STREAM_RENEW_S:
                    g.command(f'STREAM {axis} 50 35000', expected=f'OK STREAM {axis}'); streamed = now
                if now - polled > POLL_S:
                    check_axis(g, axis, home); polled = clock()
                    now = polled
                if now >= due:
                    break
                sleep(min(due - now, POLL_S, 0.01))
            if clock() - due > 0.2:          # a USB stall: shift the rest instead of rushing
                t0 += clock() - due
            g.command(tone_command(axis, hz, volts, on_ms, drive))
        t0 += length; done += 1
        out(f'pass {done} done', flush=True)
        if passes and done >= passes:
            return home
        while not stop.is_set() and clock() < t0:   # the pause between repeats
            if clock() - polled > POLL_S:
                check_axis(g, axis, home); polled = clock()
            sleep(0.01)
    return home


def ease(u):
    u = min(1.0, max(0.0, u))
    return u * u * u * (10 - 15 * u + 6 * u * u)


def glide_home(g, axis, home, sleep=time.sleep, steps=int(GLIDE_S / 0.02)):
    """Min-jerk glide back to the starting angle (with rates), settle, release."""
    start = g.positions()[axis - 1]['position']
    dt = GLIDE_S / steps
    for k in range(1, steps + 1):
        u = k / steps
        s = ease(u)
        rate = (home - start) * 30 * u * u * (1 - u) ** 2 / GLIDE_S
        values = [None, None, None]; rates = [None, None, None]
        values[axis - 1], rates[axis - 1] = start + (home - start) * s, rate
        g.targets(*values, rates=rates)
        sleep(dt)
    values = [None, None, None]; values[axis - 1] = home
    for _ in range(15):
        g.targets(*values, rates=[0, 0, 0]); sleep(0.02)
    g.disable(axis)


def run(port, axis, events, length, volts, drive, passes=0):
    stop = threading.Event()
    # Ctrl+C only sets a flag: an exception in the middle of a command would
    # make GimbalDriver send ESTOP, and the glide home could not run.
    previous = signal.signal(signal.SIGINT, lambda *_: stop.set())
    try:
        with GimbalDriver(port) as g:
            info = g.command('INFO', expected='INFO')
            if ' tone=1' not in info:
                print('This firmware has no TONE command (needs firmware 17). '
                      'Flash it: .\\build.ps1 -Board teensy41 -Flash')
                return 2
            print(f'Loading axis {axis} calibration ({AXIS_PROFILES[axis]})...')
            g.setup_motor(axis, AXIS_PROFILES[axis])
            g.enable(axis)
            print('Playing. Ctrl+C stops.', flush=True)
            try:
                home = play(g, axis, events, length, volts, drive, stop, passes=passes)
            except (Stopped, DriverError) as exc:
                try:
                    g.estop()
                except Exception:
                    pass
                print('STOPPED:', exc)
                return 1
            print('Stopping: silencing and gliding back...', flush=True)
            g.command(f'TONE {axis} OFF')
            glide_home(g, axis, home)
            print('Released.')
            return 0
    finally:
        signal.signal(signal.SIGINT, previous)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', default='COM5')
    ap.add_argument('--axis', type=int, default=3, choices=PLAYABLE_AXES,
                    help='3 = FIT1036 second joint (default), 1 = base; axis 2 is refused')
    ap.add_argument('--volume', type=float,
                    help='tone peak in volts, capped at the axis continuous cap '
                         '(default: 1 V under it, e.g. 5 V on axis 3)')
    ap.add_argument('--tune', default=DEFAULT_TUNE, choices=sorted(TUNES))
    ap.add_argument('--notes', help="your own tune instead of --tune: note:beats pairs, e.g. "
                    "'E5:.5 G5:.5 R:.5 A5:1.5' (R = rest); notes must land in 50..2000 Hz")
    ap.add_argument('--bpm', type=float, default=120, help='tempo for --notes, quarter notes per minute')
    ap.add_argument('--transpose', type=int, default=0, help='semitones, e.g. -12 for an octave down')
    ap.add_argument('--tempo', type=float, default=1.0, help='tempo scale, e.g. 1.5 for faster')
    ap.add_argument('--drive', default='q', choices=('q', 'd'),
                    help='q: torque ripple (louder, default); d: field axis (no torque)')
    ap.add_argument('--passes', type=int, default=0, help='stop after N passes (default 0: until Ctrl+C)')
    ap.add_argument('--dry-run', action='store_true', help='print the notes and timing, no hardware')
    ap.add_argument('--list', action='store_true', help='list the tunes')
    args = ap.parse_args(argv)
    if args.list:
        for name in sorted(TUNES):
            print(f'{name:8s} {TUNES[name]["about"]}')
        return 0
    if not 0.25 <= args.tempo <= 4:
        ap.error('--tempo must be within 0.25..4')
    try:
        volts = volume_volts(args.axis, args.volume)
        if args.notes:
            if not 20 <= args.bpm <= 400:
                raise ValueError('--bpm must be within 20..400')
            args.tune = 'custom'
            tune = dict(tempo=args.bpm, pause=2, notes=parse_notes(args.notes))
        else:
            tune = TUNES[args.tune]
        events, length = schedule(tune, args.transpose, args.tempo)
        check_tune(events)
    except ValueError as exc:
        ap.error(str(exc))
    if args.volume is not None and args.volume > volts:
        print(f'--volume {args.volume} V capped to {volts} V (axis {args.axis} continuous cap)')
    print_plan(args.axis, args.tune, events, length, volts, args.drive)
    if args.dry_run:
        return 0
    return run(args.port, args.axis, events, length, volts, args.drive, args.passes)


if __name__ == '__main__':
    sys.exit(main())
