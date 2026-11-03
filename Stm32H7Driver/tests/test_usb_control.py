import collections
import math
from pathlib import Path
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from usb_control import MotorLink, encode_command, targets_command


class FakeSerial:
    def __init__(self, *_args, **_kwargs):
        self.writes = []
        self.rx = collections.deque()
        self.lock = threading.Lock()
        self.closed = False
        self.break_read = False

    @property
    def in_waiting(self):
        with self.lock:
            return sum(len(chunk) for chunk in self.rx)

    def write(self, data):
        with self.lock:
            self.writes.append(data)
        return len(data)

    def read(self, count):
        if self.break_read:
            raise IOError('unplugged')
        with self.lock:
            if self.rx:
                data = self.rx.popleft()
                if len(data) > count:
                    self.rx.appendleft(data[count:])
                return data[:count]
        time.sleep(0.002)
        return b''

    def inject(self, *chunks):
        with self.lock:
            self.rx.extend(chunks)

    def close(self):
        self.closed = True


def eventually(predicate, timeout=0.8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return False


class ProtocolTests(unittest.TestCase):
    def test_single_command_line(self):
        self.assertEqual(encode_command('PID 2 VEL 0.2 0 0 50'), b'PID 2 VEL 0.2 0 0 50\n')

    def test_rejects_line_injection_and_binary(self):
        for command in ('', 'PING\nENABLE 1', 'PING\r', 'TARGET 1 \x00', 'é'):
            with self.subTest(command=command), self.assertRaises(ValueError):
                encode_command(command)

    def test_length_boundary(self):
        self.assertEqual(len(encode_command('A' * 190)), 191)
        with self.assertRaises(ValueError):
            encode_command('A' * 191)

    def test_atomic_target_message(self):
        self.assertEqual(targets_command((0.1, -0.2, 3)), 'TARGETS 0.1 -0.2 3')
        for values in ((1, 2), (1, 2, 3, 4), (1, math.nan, 3), (1, math.inf, 3)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                targets_command(values)

    def test_targets_skip_axes_and_carry_rates(self):
        self.assertEqual(targets_command((0.1, -0.2, None)), 'TARGETS 0.1 -0.2 -')
        self.assertEqual(targets_command((0.1, None, 0.3), (1.5, 9, None)),
                         'TARGETS 0.1 - 0.3 1.5 - 0')
        for values, rates in (((None, None, None), None), ((1, 2, 3), (1, 2)),
                              ((1, 2, 3), (1, math.nan, 0))):
            with self.subTest(values=values, rates=rates), self.assertRaises(ValueError):
                targets_command(values, rates)

    def test_start_and_exit_send_estop(self):
        serial = FakeSerial()
        with MotorLink('fake', heartbeat=False, serial_factory=lambda *a, **k: serial):
            self.assertEqual(serial.writes[:2], [b'\n', b'ESTOP\n'])
        self.assertEqual(serial.writes[-1], b'ESTOP\n')
        self.assertTrue(serial.closed)

    def test_connect_estop_is_separate_from_previous_partial_command(self):
        serial = FakeSerial()
        partial = b'X' * 220
        with MotorLink('fake', heartbeat=False, serial_factory=lambda *a, **k: serial):
            commands = (partial + b''.join(serial.writes)).split(b'\n')
            self.assertEqual(commands[0], partial)
            self.assertEqual(commands[1], b'ESTOP')

    def test_heartbeat_runs_while_user_is_idle(self):
        serial = FakeSerial()
        with MotorLink('fake', serial_factory=lambda *a, **k: serial):
            self.assertTrue(eventually(lambda: serial.writes.count(b'PING\n') >= 2))

    def test_fragmented_receive_preserves_events_and_filters_pong(self):
        serial, lines = FakeSerial(), []
        with MotorLink('fake', on_line=lines.append, heartbeat=False,
                       serial_factory=lambda *a, **k: serial):
            serial.inject(b'EVENT CAL 1 ', b'DONE\r', b'\nPONG\nOK EN', b'ABLE 1\n')
            self.assertTrue(eventually(lambda: len(lines) == 2))
            self.assertEqual(lines, ['EVENT CAL 1 DONE', 'OK ENABLE 1'])

    def test_unplug_is_reported_and_future_commands_rejected(self):
        serial, lines = FakeSerial(), []
        with MotorLink('fake', on_line=lines.append, heartbeat=False,
                       serial_factory=lambda *a, **k: serial) as link:
            serial.break_read = True
            self.assertTrue(eventually(lambda: link.failure is not None))
            self.assertTrue(any(line.startswith('LINK_ERROR') for line in lines))
            with self.assertRaises(RuntimeError):
                link.send('ENABLE 1')

    def test_concurrent_targets_and_heartbeat_remain_whole_lines(self):
        serial = FakeSerial()
        with MotorLink('fake', serial_factory=lambda *a, **k: serial) as link:
            threads = [threading.Thread(target=lambda: [link.targets(0.1, 0.2, 0.3)
                                                        for _ in range(20)]) for _ in range(3)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
        target_lines = [line for line in serial.writes if line.startswith(b'TARGETS')]
        self.assertEqual(len(target_lines), 60)
        self.assertTrue(all(line == b'TARGETS 0.1 0.2 0.3\n' for line in target_lines))


if __name__ == '__main__':
    unittest.main()
