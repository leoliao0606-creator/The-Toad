"""Scripted check of point_gimbal.Controller on the rig: aim at a few az/el
targets, report pointing error from the encoders, then land."""
import math, sys, time
sys.path.insert(0, sys.argv[1])
import numpy as np
from point_gimbal import Controller, Pointer
from pointing_ik import Geometry, forward, direction, angle_between
from stm32h7_driver import GimbalDriver
from motor_profiles import AXIS_PROFILES
D, DEG = math.radians, math.degrees
lift = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
geom = Geometry(rest_deg=(0, lift, 0))
g = GimbalDriver(sys.argv[2])
def setup(gg):
    for axis in (1, 2, 3): gg.setup_motor(axis, AXIS_PROFILES[axis])
ctrl = Controller(g, Pointer(geom, 0.7), setup); ctrl.start()
while ctrl.snapshot()['state'] == 'starting': time.sleep(0.05)
for az, el in [(0, 0), (40, 15), (-40, 30), (90, -20), (-120, 45), (0, 60), (0, 0)]:
    ctrl.aim(D(az), D(el)); t0 = time.time()
    while time.time() - t0 < 4.0:
        s = ctrl.snapshot()
        if s['state'] != 'running': break
        time.sleep(0.1)
    if s['state'] != 'running': print(s['message']); break
    err = DEG(angle_between(forward(geom, s['measured']), direction(D(az), D(el))))
    print(f'aim az {az:+4d} el {el:+3d}: joints cmd {np.degrees(s["set"]).round(1)} meas {np.degrees(s["measured"]).round(1)} '
          f'pointing error {err:.2f} deg, IK residual {DEG(s["residual"]):.2f}, loop {s["rate"]:.0f} Hz', flush=True)
ctrl.quit.set(); ctrl.join(15)
print('final:', ctrl.snapshot()['state'], ctrl.snapshot()['message'])
st = g.status(3); print('axis 3 encoder:', {k: st[k] for k in ('i2c_errors', 'enc_misses', 'enc_rejects', 'enc_gap_max_us', 'worst_us')})
g.estop(); g.close()
