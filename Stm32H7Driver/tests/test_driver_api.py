from pathlib import Path
from queue import Queue
from threading import RLock
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from stm32h7_driver import GimbalDriver


class ScriptedLink:
    """Answers each sent command with a scripted reply, like the firmware."""

    def __init__(self, driver, replies):
        self.driver, self.replies, self.sent, self.failure = driver, replies, [], None

    def send(self, line):
        self.sent.append(line)
        reply = self.replies.get(line.split()[0], 'OK ' + line.split()[0])
        self.driver._receive(reply)


def driver_with(replies=None):
    driver = GimbalDriver.__new__(GimbalDriver)
    driver._lines, driver._lock = Queue(), RLock()
    driver._link = ScriptedLink(driver, replies or {})
    return driver


class DriverApiTests(unittest.TestCase):
    def test_target_rate_is_optional(self):
        driver = driver_with()
        driver.target(1, 0.25)
        driver.target(2, -0.1, rate=0.75)
        self.assertEqual(driver._link.sent, ['TARGET 1 0.25', 'TARGET 2 -0.1 0.75'])

    def test_two_axis_targets_skip_the_third(self):
        driver = driver_with()
        driver.targets(0.1, 0.2, None, rates=(0.5, -0.5, None))
        self.assertEqual(driver._link.sent, ['TARGETS 0.1 0.2 - 0.5 -0.5 -'])

    def test_positions_parses_compact_feedback(self):
        driver = driver_with({'POS': 'POS 0.1 -0.2 0 1.5 0 0 110 NONE NONE SENSOR'})
        axes = driver.positions()
        self.assertEqual(axes[0], dict(position=0.1, velocity=1.5, enabled=True, fault='NONE'))
        self.assertEqual(axes[1]['position'], -0.2)
        self.assertEqual(axes[2], dict(position=0.0, velocity=0.0, enabled=False, fault='SENSOR'))

    def test_setup_applies_tuned_defaults_and_optional_bus_clock(self):
        driver = driver_with({'LOAD_CAL': 'OK LOAD_CAL 1'})
        driver.setup_axis(1, allow_weak=True, i2c_hz=100000)
        sent = driver._link.sent
        self.assertIn('I2CHZ 1 100000', sent)
        self.assertLess(sent.index('I2CHZ 1 100000'), sent.index('CLEAR 1'))
        self.assertIn('PID 1 VEL 0.4 8 0 1000', sent)
        self.assertIn('PID 1 POS 60 0 0 0', sent)
        self.assertIn('FFGAIN 1 1', sent)
        self.assertNotIn('CAL 1', sent)
        # 6 V needs full-supply PWM; the cap is lowered before CONFIG/POWER change.
        self.assertLess(sent.index('LIMIT 1 1 0.5 1'), sent.index('CONFIG 1 12 11'))
        self.assertLess(sent.index('POWER 1 FULL'), sent.index('LIMIT 1 6 8 1'))


if __name__ == '__main__':
    unittest.main()
