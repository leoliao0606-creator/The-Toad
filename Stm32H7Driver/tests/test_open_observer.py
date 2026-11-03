import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.record_open_loop import measure_rotation

def trace(turns, moving_ms=9000):
    return [dict(axis=1, seq=i, ms=20*(i+1),
                 pos=turns*2*math.pi*min(1,max(0,(20*(i+1)-500)/moving_ms)),
                 mag=0x73, i2c_errors=0, tx_dropped=0, sensor_ok=1)
            for i in range(int((moving_ms + 1000) / 20) - 1)]

class ObserverTests(unittest.TestCase):
    def test_full_turn_either_direction(self):
        for turns in (1, -1):
            result = measure_rotation(trace(turns))
            self.assertTrue(result['one_turn_within_0_1_rad'])
            self.assertAlmostEqual(result['encoder_turns'], turns)
            self.assertAlmostEqual(result['linear_fit_speed_rad_s'], turns*2*math.pi/9)
    def test_stall_or_partial_turn_is_not_full_turn(self):
        for turns in (0, .14, .5):
            self.assertFalse(measure_rotation(trace(turns))['one_turn_within_0_1_rad'])
    def test_shorter_faster_turn_is_measured(self):
        result = measure_rotation(trace(1, 4488), 4488)
        self.assertTrue(result['one_turn_within_0_1_rad'])
        self.assertAlmostEqual(result['linear_fit_speed_rad_s'], 2*math.pi/4.488)

if __name__ == '__main__':
    unittest.main()
