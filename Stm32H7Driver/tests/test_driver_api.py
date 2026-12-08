from pathlib import Path
from queue import Queue
from threading import RLock
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from stm32h7_driver import DriverError, GimbalDriver

INFO_18 = 'INFO THREE_AXIS_FOC version=18 zero_value=1 board=TEENSY41 continuous_voltage=10,11.5,6'


class ScriptedLink:
    """Answers each sent command with a scripted reply, like the firmware."""

    def __init__(self, driver, replies):
        self.driver, self.replies, self.sent, self.failure = driver, replies, [], None

    def send(self, line):
        self.sent.append(line)
        # Default: OK plus the command and axis, as the firmware replies.
        reply = self.replies.get(line.split()[0], 'OK ' + ' '.join(line.split()[:2]))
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
        self.assertIn('BRAKE 1 0', sent)  # off unless a profile asks for it
        self.assertIn('FILTER 1 0.02', sent)
        self.assertNotIn('CAL 1', sent)
        # 6 V needs full-supply PWM; the cap is lowered before CONFIG/POWER change.
        self.assertLess(sent.index('LIMIT 1 1 0.5 1'), sent.index('CONFIG 1 20 11'))   # the rig's 20 V supply
        self.assertLess(sent.index('POWER 1 FULL'), sent.index('LIMIT 1 6 8 1'))

    def test_profiles_set_each_rig_axis_to_its_rest_angle(self):
        # 2026-12-04: M2 rests on its counterweight at 90, M3 balanced at 45.
        driver = driver_with({'INFO': INFO_18})
        driver.setup_rig()
        sent = driver._link.sent
        self.assertIn('ZERO 1', sent)
        self.assertIn('ZERO 2 1.570796', sent)
        self.assertIn('ZERO 3 0.7853982', sent)
        self.assertNotIn('ENABLE 2', sent)

    def test_setup_rig_refuses_old_firmware(self):
        driver = driver_with({'INFO': INFO_18.replace('version=18', 'version=17')})
        with self.assertRaisesRegex(DriverError, 'firmware 17 is too old'):
            driver.setup_rig()
        self.assertFalse(any(line.startswith('ZERO') for line in driver._link.sent))

    def test_info_parses_fields(self):
        info = driver_with({'INFO': INFO_18}).info()
        self.assertEqual((info['version'], info['board']), (18, 'TEENSY41'))

    def test_home_override_and_plain_profiles_zero_at_rest(self):
        driver = driver_with()
        driver.setup_motor(2, 'gm5208_joint', home=0)
        driver.setup_motor(1, 'gm5208')
        self.assertIn('ZERO 2', driver._link.sent)
        self.assertIn('ZERO 1', driver._link.sent)
        self.assertFalse(any(line.startswith('ZERO ') and len(line.split()) == 3 for line in driver._link.sent))


if __name__ == '__main__':
    unittest.main()
