"""USB serial link from the Nano live loop to the STM32H7 pan axis (firmware 12).

Uses the teammate's Stm32H7Driver/stm32h7_driver.py and usb_control.py, which
the Nano bundle copies beside this file (pyserial required).

observe: configure the axis, load its saved electrical calibration and zero it,
    all without motion, then latch ESTOP again and only poll POS. ENABLE is
    refused by the board while ESTOP is latched, so nothing can move.
serial: the same no-motion checks, then the teammate's setup_axis (which finds
    the saved calibration), ENABLE at start(), a POS poller and a sender thread
    that writes only the newest planned TARGET line. The vision loop never waits
    for an acknowledgement. Board errors or an unexpected axis state stop
    sending and send ESTOP; close() sends ESTOP; if this process dies the PING
    heartbeat stops and the board's 1 s command timeout disables the axis.

Neither mode runs CAL, which moves the rotor: a saved calibration is required.
"""
from collections import deque
import glob
import json
import math
from pathlib import Path
import threading
import time

NAN = float('nan')
FIRMWARE_MODES = ('POS', 'VEL')


class LinkError(RuntimeError):
    """The board could not be prepared safely."""


def find_port(port='auto'):
    """Explicit path, or the ST-LINK virtual COM port of the Nucleo."""
    if port != 'auto':
        if not Path(port).exists():
            raise LinkError('Serial port does not exist: ' + port)
        return port
    for pattern in ('/dev/serial/by-id/*STLINK*', '/dev/serial/by-id/*STMicro*', '/dev/serial/by-id/*ST-LINK*'):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    found = sorted(glob.glob('/dev/ttyACM*'))
    if len(found) == 1:
        return found[0]
    raise LinkError('No unique STM32 serial port; pass --gimbal-port (found: {})'.format(found or 'none'))


class PositionHistory(object):
    """Timestamped pan samples; linear interpolation, short extrapolation."""

    def __init__(self, max_samples=900, max_extrapolate_s=.1, max_gap_s=.25):
        self.samples = deque(maxlen=max_samples)
        self.max_extrapolate_s, self.max_gap_s = max_extrapolate_s, max_gap_s
        self.lock = threading.Lock()

    def add(self, time_s, position, rate):
        with self.lock:
            if self.samples and time_s <= self.samples[-1][0]:
                return
            self.samples.append((float(time_s), float(position), float(rate)))

    def at(self, time_s):
        """(position, rate) at a host time, or NaNs outside trustworthy coverage."""
        with self.lock:
            samples = list(self.samples)
        if not samples or time_s < samples[0][0]:
            return NAN, NAN
        last = samples[-1]
        if time_s >= last[0]:
            age = time_s - last[0]
            if age > self.max_extrapolate_s:
                return NAN, NAN
            return last[1] + last[2] * age, last[2]
        low, high = 0, len(samples) - 1
        while high - low > 1:
            middle = (low + high) // 2
            if samples[middle][0] <= time_s:
                low = middle
            else:
                high = middle
        (t0, p0, r0), (t1, p1, r1) = samples[low], samples[high]
        if t1 - t0 > self.max_gap_s:
            return NAN, NAN
        weight = (time_s - t0) / (t1 - t0)
        return p0 + weight * (p1 - p0), r0 + weight * (r1 - r0)

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None


class MotorFeedback(object):
    """Poll POS on a thread; each sample is stamped at its request/reply midpoint."""
    source = 'stm32_pos_poll'

    def __init__(self, driver, axis, rate_hz=30., expected_enabled=False, allowed_faults=('ESTOP',),
                 on_failure=None, log_path=None, clock=time.monotonic):
        if not 1 <= rate_hz <= 50:
            raise ValueError('POS polling must be 1-50 Hz')
        self.driver, self.axis, self.period = driver, axis, 1. / rate_hz
        self.expected_enabled, self.allowed_faults = expected_enabled, tuple(allowed_faults)
        self.on_failure, self.clock = on_failure, clock
        self.history = PositionHistory()
        self.failure = None
        self.state = {'enabled': None, 'fault': None, 'poll_ms': None}
        self.polls = 0
        self.stop = threading.Event()
        self.log = Path(log_path).open('x') if log_path else None
        self.thread = threading.Thread(target=self._run, name='pan-feedback', daemon=True)

    def start(self):
        self.thread.start()

    def _fail(self, message):
        self.failure = message
        if self.on_failure is not None:
            try:
                self.on_failure(message)
            except Exception:
                pass

    def _run(self):
        next_poll = self.clock()
        while not self.stop.is_set():
            started = self.clock()
            try:
                sample = self.driver.positions()[self.axis - 1]
            except Exception as error:
                self._fail('POS failed: ' + str(error))
                return
            finished = self.clock()
            stamp = (started + finished) / 2.
            self.polls += 1
            self.state = {'enabled': sample['enabled'], 'fault': sample['fault'], 'poll_ms': (finished - started) * 1000.}
            if self.log is not None:
                self.log.write(json.dumps({'t': stamp, 'position_rad': sample['position'], 'rate_rad_s': sample['velocity'],
                                           'enabled': sample['enabled'], 'fault': sample['fault']}) + '\n')
            if sample['enabled'] != self.expected_enabled or sample['fault'] not in self.allowed_faults:
                self._fail('Unexpected axis {} state: enabled={} fault={}'.format(self.axis, sample['enabled'], sample['fault']))
                return
            if not (math.isfinite(sample['position']) and math.isfinite(sample['velocity'])):
                self._fail('Nonfinite POS sample')
                return
            self.history.add(stamp, sample['position'], sample['velocity'])
            next_poll = max(next_poll + self.period, self.clock())
            self.stop.wait(max(0., next_poll - self.clock()))

    def at(self, time_s):
        if self.failure is not None:
            return NAN, NAN
        return self.history.at(time_s)

    def snapshot(self, now_s=None):
        latest = self.history.latest()
        now_s = self.clock() if now_s is None else now_s
        return {'source': self.source, 'position_rad': latest[1] if latest else None,
                'rate_rad_s': latest[2] if latest else None,
                'age_s': None if latest is None else now_s - latest[0],
                'enabled': self.state['enabled'], 'fault': self.state['fault'],
                'poll_ms': self.state['poll_ms'], 'polls': self.polls, 'failure': self.failure}

    def close(self):
        self.stop.set()
        if self.thread.is_alive():
            self.thread.join(timeout=1.)
        if self.log is not None:
            self.log.close()


class CommandSender(object):
    """Send only the newest submitted line; older pending lines are replaced."""

    def __init__(self, driver, on_failure=None, clock=time.monotonic):
        self.driver, self.on_failure, self.clock = driver, on_failure, clock
        self.condition = threading.Condition()
        self.pending = None
        self.closed = False
        self.failure = None
        self.counts = {'submitted': 0, 'replaced': 0, 'acked': 0}
        self.last = {'line': None, 'ack_ms': None, 'acked_monotonic_s': None}
        self.thread = threading.Thread(target=self._run, name='pan-sender', daemon=True)

    def start(self):
        self.thread.start()

    def submit(self, line):
        with self.condition:
            if self.failure is not None or self.closed:
                return False
            if self.pending is not None:
                self.counts['replaced'] += 1
            self.pending = line
            self.counts['submitted'] += 1
            self.condition.notify()
            return True

    def _run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.pending is not None or self.closed)
                if self.closed:
                    return
                line, self.pending = self.pending, None
            started = self.clock()
            try:
                self.driver.command(line)  # waits for OK TARGET; sends ESTOP itself on error
            except Exception as error:
                with self.condition:
                    self.failure = '{} -> {}'.format(line, error)
                if self.on_failure is not None:
                    try:
                        self.on_failure(self.failure)
                    except Exception:
                        pass
                return
            finished = self.clock()
            with self.condition:
                self.counts['acked'] += 1
                self.last = {'line': line, 'ack_ms': (finished - started) * 1000., 'acked_monotonic_s': finished}

    def snapshot(self):
        with self.condition:
            result = dict(self.counts)
            result.update(self.last)
            result.update(failure=self.failure, pending=self.pending is not None)
            return result

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify()
        if self.thread.is_alive():
            self.thread.join(timeout=4.)


TUNED_GAINS = {'velocity_pi': (.4, 1.), 'position_p': 20.}  # 2026-11-05 step test, camera mounted, 3 V


def connect(driver_factory, port, attempts=2, pause_s=.5, sleep=time.sleep):
    """Open the driver; retry once when the very first reply is an ERR line.

    A freshly enumerated ST-LINK port has answered the first ESTOP with
    ERR INVALID_CHARACTER (stale bytes on the line); the next session works.
    """
    for attempt in range(attempts):
        try:
            return driver_factory(port)
        except Exception as error:
            if attempt + 1 == attempts or 'ERR ' not in str(error):
                raise
            sleep(pause_s)


def prepare_without_motion(driver, axis, supply_v, pole_pairs, allow_weak):
    """Configure, load the saved calibration and zero; then latch ESTOP. No ENABLE, no CAL."""
    for line in ('CLEARSTOP', 'ALLOWWEAK {} {}'.format(axis, 'ON' if allow_weak else 'OFF'),
                 'CLEAR {}'.format(axis), 'CONFIG {} {:g} {}'.format(axis, supply_v, pole_pairs)):
        driver.command(line)
    try:
        driver.command('LOAD_CAL {}'.format(axis), expected='OK LOAD_CAL {}'.format(axis))
    except Exception as error:
        if 'NO_SAVED_CAL' in str(error):
            raise LinkError('Axis {} has no saved electrical calibration. Run the driver setup once with '
                            'recalibrate=True and the rotor free (it moves the motor), then retry.'.format(axis))
        raise
    driver.command('ZERO {}'.format(axis))
    driver.estop()


class Link(object):
    """Owns one GimbalDriver session plus the feedback poller and optional sender."""

    def __init__(self, driver, axis, mode, port, firmware_mode=None, rate_hz=30., log_path=None, gains=None):
        self.driver, self.axis, self.mode, self.port, self.firmware_mode = driver, axis, mode, port, firmware_mode
        self.gains = gains
        serial = mode == 'serial'
        self.feedback = MotorFeedback(driver, axis, rate_hz, expected_enabled=serial,
                                      allowed_faults=('NONE',) if serial else ('ESTOP',),
                                      on_failure=self._emergency_stop if serial else None, log_path=log_path)
        self.sender = CommandSender(driver, on_failure=self._emergency_stop) if serial else None
        self.started = False
        self.stopped_reason = None

    @property
    def metadata(self):
        return {'mode': self.mode, 'port': self.port, 'axis': self.axis, 'firmware_mode': self.firmware_mode,
                'poll_hz': 1. / self.feedback.period, 'saved_calibration_required': True,
                'motion_possible': self.mode == 'serial',
                'gains': None if self.gains is None else {'velocity_pi': list(self.gains['velocity_pi']),
                                                          'position_p': self.gains['position_p']}}

    def _emergency_stop(self, reason):
        self.stopped_reason = reason
        if self.sender is not None:
            with self.sender.condition:
                if self.sender.failure is None:
                    self.sender.failure = 'stopped: ' + reason
        try:
            self.driver.estop()
        except Exception:
            pass

    def start(self):
        if self.started:
            return
        if self.mode == 'serial':
            self.driver.enable(self.axis)
            self.sender.start()
        self.feedback.start()
        self.started = True

    def close(self):
        if self.sender is not None:
            self.sender.close()
        self.feedback.close()
        self.driver.close()  # MotorLink.close sends ESTOP


def open_link(mode, port, axis=1, firmware_mode='POS', supply_v=12., pole_pairs=11, allow_weak=False,
              rate_hz=30., log_path=None, driver_factory=None, gains=None, speed_rad_s=8.):
    """Open and prepare the board; the axis is enabled only by Link.start() in serial mode.

    gains: {'velocity_pi': (p, i), 'position_p': p}; defaults to TUNED_GAINS.
    """
    if mode not in ('observe', 'serial'):
        raise ValueError('Link mode must be observe or serial')
    if firmware_mode not in FIRMWARE_MODES:
        raise ValueError('Firmware mode must be POS or VEL')
    gains = dict(TUNED_GAINS if gains is None else gains)
    if driver_factory is None:
        from stm32h7_driver import GimbalDriver as driver_factory
    driver = connect(driver_factory, port)  # MotorLink sends ESTOP and waits for OK ESTOP
    try:
        prepare_without_motion(driver, axis, supply_v, pole_pairs, allow_weak)
        if mode == 'serial':
            driver.setup_axis(axis, supply=supply_v, pole_pairs=pole_pairs, allow_weak=allow_weak,
                              mode=firmware_mode, enable=False, recalibrate=False, speed=speed_rad_s,
                              velocity_pi=tuple(gains['velocity_pi']), position_p=gains['position_p'])
        return Link(driver, axis, mode, port, firmware_mode if mode == 'serial' else None, rate_hz, log_path,
                    gains if mode == 'serial' else None)
    except BaseException:
        driver.close()
        raise
