"""Master-side USB API for the STM32H7 gimbal controller."""
from queue import Empty, Queue
from threading import RLock
from time import monotonic

from usb_control import MotorLink, targets_command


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

    def setup_axis(self, axis=1, *, supply=12, pole_pairs=11, volts=6, speed=8,
                   alignment=1, power='FULL', allow_weak=False, mode='POS', enable=False,
                   velocity_pi=(.4, 8), position_p=60, ff_gain=1, i2c_hz=None,
                   recalibrate=False):
        """Configure and calibrate one axis while all axes are disabled.

        Default gains were bench-tuned on a bare 4015 rotor (firmware 12,
        400 kHz encoder bus). Retune with the camera payload mounted.
        volts=6 is the firmware's continuous ceiling and matches DFRobot's
        FIT1036 example. It needs power='FULL' (full-supply PWM, the SimpleFOC
        default) and a supply of at least ~10.4 V. speed=8 rad/s (~460 deg/s)
        caps position moves; the motor tracked 25 rad/s on 2.4 V.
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
                  f'FILTER {axis} 0.02', f'SENSOR_DT {axis} 0.005', f'FFGAIN {axis} {ff_gain}',
                  f'MODE {axis} {mode}']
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
                self.command(f'ZERO {axis}')
                if enable:
                    self.enable(axis)
            except BaseException:
                if self._link.failure is None:
                    self._link.send('ESTOP')
                raise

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
