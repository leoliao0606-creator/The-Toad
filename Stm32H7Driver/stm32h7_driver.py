"""USB API for the three-axis Teensy 4.1 gimbal (firmware 18).

GimbalDriver owns the serial session: setup, enable, targets, feedback and
ESTOP. For az/el pointing with smoothing and guards, use gimbal_pointing.
"""
from queue import Empty, Queue
from threading import RLock
from time import monotonic

from motor_profiles import AXIS_PROFILES, SUPPLY_V, setup_kwargs
from usb_control import MotorLink, targets_command


FIRMWARE_VERSION = 18     # oldest firmware this API supports (ZERO axis position)


class DriverError(RuntimeError):
    """The board rejected a command, reported a fault, or stopped replying."""


class GimbalDriver:
    """Own one USB session. The context manager stops the axes on exit."""

    def __init__(self, port):
        self._lines = Queue()
        self._lock = RLock()
        self._link = MotorLink(port, on_line=self._receive)
        try:
            self._wait('OK ESTOP', allow_stop=True, startup=True)
        except BaseException:
            self.close()
            raise

    def _receive(self, line):
        if not line.startswith('DATA '):
            self._lines.put(line)

    def _wait(self, prefix, timeout=3, allow_stop=False, startup=False):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            try:
                line = self._lines.get(timeout=max(0, deadline - monotonic()))
            except Empty:
                break
            if line == prefix or line.startswith(prefix + ' '):
                return line
            if startup and line.startswith('READY '):
                continue
            if allow_stop and line.startswith('EVENT FAULT ') and line.endswith(' ESTOP'):
                continue
            if line.startswith(('ERR ', 'EVENT FAULT ', 'LINK_ERROR ', 'READY ')) or line.endswith(' ABORTED'):
                raise DriverError(line)
        raise DriverError(f'Timed out waiting for {prefix}')

    def command(self, line, expected=None):
        """Send one firmware command and wait for its acknowledgement."""
        with self._lock:
            self._link.send(line)
            try:
                return self._wait(expected or 'OK ' + line.split()[0],
                                  allow_stop=line.strip() == 'ESTOP')
            except BaseException:
                if self._link.failure is None:
                    self._link.send('ESTOP')
                raise

    def setup_axis(self, axis=1, *, supply=SUPPLY_V, pole_pairs=11, volts=6, speed=8,
                   alignment=1, power='FULL', allow_weak=False, mode='POS', enable=False,
                   velocity_pi=(.4, 8), position_p=60, ff_gain=1, brake=0, filter=0.02, i2c_hz=None,
                   recalibrate=False, home=0.0):
        """Configure and calibrate one axis while all axes are disabled.

        home (rad) is what the axis reads where it is now (firmware 18+), e.g.
        pi/2 for a joint that rests at 90 deg.

        Prefer setup_rig() or setup_motor(): the defaults here are a bare
        FIT1036 (11 pole pairs, 6 V, velocity PI 0.4/8, position P 60), not
        the rig's tuned profiles. supply must be the real motor supply (20 V):
        the firmware turns voltages into PWM duty with it, caps included.
        speed (rad/s) caps position moves.
        brake (rad/s^2, 0 = off, firmware 14+) caps the speed setpoint at
        sqrt(2*brake*|error|) so large steps slow down in time to stop.
        filter is the velocity low-pass time constant in seconds.
        """
        if axis not in (1, 2, 3) or mode not in ('POS', 'VEL') or power not in ('FULL', 'HALF'):
            raise ValueError('Choose axis 1..3, mode POS or VEL and power FULL or HALF')
        p, i = velocity_pi
        lines = ['CLEARSTOP', f'ALLOWWEAK {axis} {"ON" if allow_weak else "OFF"}']
        if i2c_hz:
            lines.append(f'I2CHZ {axis} {i2c_hz}')
        # Drop to a cap every supply/power combination accepts before changing them.
        lines += [f'CLEAR {axis}', f'LIMIT {axis} 1 0.5 1', f'CONFIG {axis} {supply} {pole_pairs}',
                  f'POWER {axis} {power}', f'LIMIT {axis} {volts} {speed} {alignment}',
                  f'PID {axis} VEL {p} {i} 0 1000', f'PID {axis} POS {position_p} 0 0 0',
                  f'FILTER {axis} {filter}', f'SENSOR_DT {axis} 0.005', f'FFGAIN {axis} {ff_gain}',
                  f'BRAKE {axis} {brake}', f'MODE {axis} {mode}']
        with self._lock:
            try:
                for line in lines:
                    self.command(line)
                if not recalibrate:
                    self._link.send(f'LOAD_CAL {axis}')
                    try:
                        self._wait(f'OK LOAD_CAL {axis}')
                    except DriverError as exc:
                        if str(exc) != 'ERR NO_SAVED_CAL':
                            raise
                        recalibrate = True
                if recalibrate:
                    self.command(f'CAL {axis}')
                    self._wait(f'EVENT CAL {axis} DONE', timeout=7)
                    self.command(f'SAVE_CAL {axis}')
                self.command(f'ZERO {axis} {float(home):.7g}' if home else f'ZERO {axis}')
                if enable:
                    self.enable(axis)
            except BaseException:
                if self._link.failure is None:
                    self._link.send('ESTOP')
                raise

    def setup_motor(self, axis, profile, **overrides):
        """setup_axis() with a motor_profiles entry, e.g. setup_motor(2, 'gm5208').

        The profile's home_deg (e.g. 90 for the counterweighted first joint)
        becomes what the axis reads where it is now; home=... overrides it.
        """
        return self.setup_axis(axis, **setup_kwargs(profile, **overrides))

    def setup_rig(self, home=None, enable=False):
        """Set up all three axes of the rig with their AXIS_PROFILES, each
        reading its rest angle (motor_profiles.AXIS_HOME_DEG: 0, 90, 45)
        unless home=(rad, rad, rad) says otherwise. Start with the rig at rest.
        Checks the firmware version first."""
        version = self.info().get('version', 0)
        if version < FIRMWARE_VERSION:
            raise DriverError(f'firmware {version} is too old: flash firmware {FIRMWARE_VERSION}+ '
                              '(.\build.ps1 -Board teensy41 -Flash)')
        for axis in (1, 2, 3):
            extra = {} if home is None else {'home': home[axis - 1]}
            self.setup_motor(axis, AXIS_PROFILES[axis], enable=enable, **extra)

    def info(self):
        """The board's INFO fields, e.g. {'version': 18, 'board': 'TEENSY41',
        'continuous_voltage': '10,11.5,6', ...}; version is an int."""
        fields = self.command('INFO', expected='INFO').split()[2:]
        info = dict(f.split('=', 1) for f in fields if '=' in f)
        info['version'] = int(info.get('version', 0))
        return info

    def enable(self, axis):
        return self.command(f'ENABLE {axis}')

    def disable(self, axis):
        return self.command(f'DISABLE {axis}')

    def estop(self):
        """Stop all axes and latch the firmware stop."""
        return self.command('ESTOP')

    def target(self, axis, value, rate=None):
        """Set position in radians or velocity in rad/s, according to axis mode.

        In POS mode, rate (rad/s) is the target's own velocity, e.g. from the
        vision tracker. It feeds the velocity loop and the board extrapolates
        the target for up to 100 ms until the next update.
        """
        suffix = '' if rate is None else ' ' + format(float(rate), '.7g')
        return self.command(f'TARGET {axis} {float(value):.7g}{suffix}')

    def targets(self, axis1, axis2, axis3, rates=None):
        """Set several targets atomically. None leaves that axis untouched,
        so a two-axis gimbal can use targets(pan, tilt, None)."""
        return self.command(targets_command((axis1, axis2, axis3), rates))

    def positions(self):
        """Compact feedback for all axes: position (rad), velocity (rad/s),
        enabled flag and fault name, as three dictionaries."""
        fields = self.command('POS', expected='POS').split()[1:]
        return [dict(position=float(fields[i]), velocity=float(fields[3 + i]),
                     enabled=fields[6][i] == '1', fault=fields[7 + i]) for i in range(3)]

    def status(self, axis):
        line = self.command(f'STATUS {axis}', expected=f'STATUS {axis}')
        return dict(field.split('=', 1) for field in line.split()[2:] if '=' in field)

    def close(self):
        self._link.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
