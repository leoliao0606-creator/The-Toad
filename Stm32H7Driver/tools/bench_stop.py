"""Read board state and leave all axes stopped; --position sets axis 1 to POS."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from usb_control import MotorLink

with MotorLink(sys.argv[1] if len(sys.argv) > 1 else 'COM4') as link:
    time.sleep(0.3)
    if '--position' in sys.argv:
        link.send('MODE 1 POS')
        time.sleep(0.1)
    link.send('STATUS')
    time.sleep(0.4)
