from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
import io
import math
import sys
import threading
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import buzz_jingle as bj
from usb_control import targets_command


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.001)


class FakeGimbal:
    """Records commands; holds axis 3 at `pos`, optionally faulting later."""

    def __init__(self, stop, stop_after_tones=None, fault_after_polls=None, pos=0.0):
        self.lines, self.stop, self.pos = [], stop, pos
        self.stop_after_tones, self.fault_after_polls = stop_after_tones, fault_after_polls
        self.polls, self.enabled = 0, True

    def command(self, line, expected=None):
        self.lines.append(line)
        if line.startswith('TONE') and not line.endswith('OFF'):
            tones = sum(1 for l in self.lines if l.startswith('TONE') and not l.endswith('OFF'))
            if tones == self.stop_after_tones:
                self.stop.set()

    def positions(self):
        self.polls += 1
        fault = 'NONE'
        if self.fault_after_polls and self.polls >= self.fault_after_polls:
            fault, self.enabled = 'SENSOR', False
        return [dict(position=0.0, velocity=0.0, enabled=False, fault='NONE')] * 2 + [
            dict(position=self.pos, velocity=0.0, enabled=self.enabled, fault=fault)]

    def targets(self, *values, rates=None):
        self.lines.append(targets_command(values, rates))

    def disable(self, axis):
        self.lines.append(f'DISABLE {axis}')


class JingleTests(unittest.TestCase):
    def test_note_frequencies(self):
        self.assertAlmostEqual(bj.note_hz('A4'), 440.0)
        self.assertAlmostEqual(bj.note_hz('A5'), 880.0)
        self.assertAlmostEqual(bj.note_hz('C#5'), bj.note_hz('Db5'))
        self.assertAlmostEqual(bj.note_hz('A4', transpose=-12), 220.0)
        for bad in ('H4', 'A', 'Ax'):
            with self.subTest(note=bad), self.assertRaises(ValueError):
                bj.note_hz(bad)

    def test_every_tune_fits_the_firmware_tone_range(self):
        for name, tune in bj.TUNES.items():
            with self.subTest(tune=name):
                events, length = bj.schedule(tune)
                bj.check_tune(events)
                self.assertTrue(events)
                starts = [e[0] for e in events]
                self.assertEqual(starts, sorted(starts))
                self.assertGreater(length, starts[-1] + events[-1][1] / 1000)
                for _, on_ms, _, _ in events:
                    self.assertTrue(bj.TONE_MIN_MS <= on_ms <= bj.TONE_MAX_MS)

    def test_notes_leave_a_gap_so_repeats_stay_separate(self):
        events, _ = bj.schedule(bj.TUNES['beeper'])
        for (s0, on, _, _), (s1, _, _, _) in zip(events, events[1:]):
            self.assertLessEqual(s0 + on / 1000 + 0.015, s1 + 1e-9)

    def test_out_of_range_notes_are_refused(self):
        events, _ = bj.schedule(bj.TUNES['weasel'], transpose=12)
        with self.assertRaises(ValueError):
            bj.check_tune(events)

    def test_volume_is_capped_at_the_axis_continuous_cap(self):
        cap = bj.AXIS_VOLTAGE_CAPS[3][0]
        self.assertEqual(bj.volume_volts(3, 100), cap)
        self.assertEqual(bj.volume_volts(3, None), cap - 1)
        self.assertEqual(bj.volume_volts(3, 2.5), 2.5)
        with self.assertRaises(ValueError):
            bj.volume_volts(3, 0)

    def test_axis_2_is_refused(self):
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                bj.main(['--dry-run', '--axis', '2'])
            self.assertEqual(bj.main(['--dry-run', '--axis', '1']), 0)

    def test_custom_notes(self):
        self.assertEqual(bj.parse_notes('E5:.5, G#5 R:2'), [('E5', .5), ('G#5', 1.0), ('R', 2.0)])
        for bad in ('', 'R:1', 'H5:1', 'E5:x', 'E5:0'):
            with self.subTest(notes=bad), self.assertRaises(ValueError):
                bj.parse_notes(bad)
        with redirect_stdout(io.StringIO()) as out:
            self.assertEqual(bj.main(['--dry-run', '--bpm', '150', '--notes', 'A5:1 R:1 E6:.5']), 0)
        self.assertIn('TONE 3 880.00 5.000 340 Q', out.getvalue())   # 0.4 s beat x 0.85
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            bj.main(['--dry-run', '--notes', 'C8:1'])                 # above 2 kHz

    def test_tone_command_format(self):
        self.assertEqual(bj.tone_command(3, 440, 5, 142), 'TONE 3 440.00 5.000 142 Q')
        self.assertEqual(bj.tone_command(1, 880.5, 2, 50, 'd'), 'TONE 1 880.50 2.000 50 D')


class PlayTests(unittest.TestCase):
    def play(self, g, stop, clock):
        events, length = bj.schedule(bj.TUNES['valse'])
        return bj.play(g, 3, events, length, 5.0, 'Q', stop, clock=clock, sleep=clock.sleep,
                       out=lambda *a, **k: None)

    def test_loops_the_jingle_until_stopped_and_keeps_time(self):
        stop, clock = threading.Event(), FakeClock()
        events, length = bj.schedule(bj.TUNES['valse'])
        g = FakeGimbal(stop, stop_after_tones=len(events) + 3)   # into the second pass
        self.play(g, stop, clock)
        tones = [l for l in g.lines if l.startswith('TONE')]
        self.assertEqual(len(tones), len(events) + 3)
        self.assertEqual(tones[0], 'TONE 3 1318.51 5.000 142 Q')
        self.assertEqual(tones[len(events)], tones[0])           # it repeats
        self.assertIn('STREAM 3 50 35000', g.lines)
        self.assertGreaterEqual(clock.t, length)

    def test_passes_end_the_loop(self):
        stop, clock = threading.Event(), FakeClock()
        events, length = bj.schedule(bj.TUNES['beeper'])
        g = FakeGimbal(stop)
        bj.play(g, 3, events, length, 5.0, 'Q', stop, clock=clock, sleep=clock.sleep,
                out=lambda *a, **k: None, passes=2)
        self.assertEqual(sum(l.startswith('TONE') for l in g.lines), 2 * len(events))

    def test_fault_or_drift_stops(self):
        for kwargs, words in ((dict(fault_after_polls=5), 'SENSOR'), (dict(pos=math.radians(12)), 'drifted')):
            with self.subTest(**kwargs):
                stop, clock = threading.Event(), FakeClock()
                g = FakeGimbal(stop, **kwargs)
                if 'pos' in kwargs:          # starts at 0, then jumps past the drift stop
                    real = g.positions
                    g.positions = lambda: (real() if g.polls < 3 else
                                           [*real()[:2], dict(real()[2], position=math.radians(12))])
                    g.pos = 0.0
                with self.assertRaises(bj.Stopped) as ctx:
                    self.play(g, stop, clock)
                self.assertIn(words, str(ctx.exception))

    def test_glide_returns_to_start_with_rates_then_releases(self):
        stop, clock = threading.Event(), FakeClock()
        g = FakeGimbal(stop, pos=0.1)
        bj.glide_home(g, 3, 0.0, sleep=clock.sleep)
        moves = [l for l in g.lines if l.startswith('TARGETS')]
        self.assertTrue(all(l.startswith('TARGETS - - ') and len(l.split()) == 7 for l in moves))
        values = [float(l.split()[3]) for l in moves]
        self.assertAlmostEqual(values[0], 0.1, delta=0.01)
        self.assertEqual(values[-1], 0.0)
        self.assertTrue(all(a >= b for a, b in zip(values, values[1:])))   # monotonic, no overshoot
        self.assertEqual(g.lines[-1], 'DISABLE 3')


if __name__ == '__main__':
    unittest.main()
