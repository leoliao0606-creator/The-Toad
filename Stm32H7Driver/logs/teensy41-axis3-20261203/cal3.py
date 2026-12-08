"""Calibrate axis 3 (axes 1-2 disabled): cal3.py DRIVER_DIR PORT alignment_V i2c_hz [save]"""
import sys, time
sys.path.insert(0, sys.argv[1])
from stm32h7_driver import GimbalDriver, DriverError
align, hz = float(sys.argv[3]), int(sys.argv[4])
with GimbalDriver(sys.argv[2]) as g:
    orig = g._receive
    def rx(l):
        if 'CAL' in l or 'EVENT' in l or l.startswith('ERR'): print(' <', l, flush=True)
        orig(l)
    g._link.on_line = rx
    try:
        g.setup_motor(3, 'fit1036', alignment=align, i2c_hz=hz, recalibrate=True)
        print('after', g.positions()[2], flush=True)
    except DriverError as e:
        print('FAILED', e)
    g.command('CLEARSTOP')
    st = g.status(3); print({k: st[k] for k in ('calibrated', 'fault', 'sensor_ok', 'i2c_hz', 'i2c_errors', 'loop_us', 'worst_us')})
