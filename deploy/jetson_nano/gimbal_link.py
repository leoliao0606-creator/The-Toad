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
        return self._at(samples, time_s)

    def positions_at(self, times):
        """Positions at several host times from one copy of the samples (NaN outside coverage).

        Times in ascending order share one bisection and walk forward (the lead detector asks for 57)."""
        with self.lock:
            samples = list(self.samples)
        if not samples or any(b < a for a, b in zip(times, times[1:])):
            return [self._at(samples, t)[0] for t in times]
        result, index, last = [], None, samples[-1][0]
        for t in times:
            if t < samples[0][0] or t >= last:
                result.append(self._at(samples, t)[0])
                continue
            if index is None:  # first sample later than t, by bisection
                low, high = 0, len(samples) - 1
                while high - low > 1:
                    middle = (low + high) // 2
                    if samples[middle][0] <= t:
                        low = middle
                    else:
                        high = middle
                index = high
            while samples[index][0] <= t:
                index += 1
            (t0, p0, _), (t1, p1, _) = samples[index - 1], samples[index]
            result.append(NAN if t1 - t0 > self.max_gap_s else p0 + (t - t0) / (t1 - t0) * (p1 - p0))
        return result

    def _at(self, samples, time_s):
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

    def positions_at(self, times):
        if self.failure is not None:
            return [NAN] * len(times)
        return self.history.positions_at(times)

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


def _target_line(axis, value, rate):
    """Same text as gimbal_bridge.format_target (and the teammate driver's TARGET)."""
    return 'TARGET {} {} {}'.format(axis, format(float(value), '.7g'), format(float(rate), '.7g'))


class CommandSender(object):
    """Send only the newest submitted line; older pending lines are replaced.

    A line may carry a ramp (gimbal_bridge setpoint_mode ramp): {'axis', 'angle', 'rate', 't0', 't1',
    'follow_rate', 'until', 'limit', 'period'} in host monotonic seconds/radians: 'rate' from t0 to
    t1, then 'follow_rate' (gimbal_bridge.ramp_angle). Until a newer line arrives the sender re-sends
    the current set point and segment rate every period, because the board extrapolates one TARGET
    for at most 100 ms; at 'until' it sends the end point with rate 0 once, so a stalled vision loop
    leaves the pan holding instead of moving on.

    The ramp may instead be a trajectory object (gimbal_bridge.SmoothSetpoint, setpoint_mode smooth) with
    'period' and line(now) -> (line, idle): the sender then samples it at every send, on its own schedule
    every period. A new submission of the same trajectory before the next send is due does not send early
    (frames arrive about as often as the refresh, and the link carries about 100 lines/s with the POS
    poll); the next send carries that submission's hand-over time. When the trajectory reports idle (it
    has arrived and its target no longer moves), its last line has rate 0 and refreshing stops until the
    next submission.

    log_path: one JSON line per line the board acknowledged, for pipeline_latency.py: 'submitted'
    (host monotonic s the planner handed it over; None for a ramp refresh), 'write' (sent), 'ack'
    (board's OK received), 'line', 'refresh'. Lines replaced before they were sent are not logged.
    """

    def __init__(self, driver, on_failure=None, clock=time.monotonic, log_path=None):
        self.driver, self.on_failure, self.clock = driver, on_failure, clock
        self.log = Path(log_path).open('x') if log_path else None
        self.condition = threading.Condition()
        self.pending = None
        self.closed = False
        self.failure = None
        self.counts = {'submitted': 0, 'replaced': 0, 'acked': 0, 'refreshed': 0}
        self.last = {'line': None, 'ack_ms': None, 'acked_monotonic_s': None}
        self.thread = threading.Thread(target=self._run, name='pan-sender', daemon=True)

    def start(self):
        self.thread.start()

    def submit(self, line, ramp=None):
        with self.condition:
            if self.failure is not None or self.closed:
                return False
            if self.pending is not None:
                self.counts['replaced'] += 1
            self.pending = (line, ramp, self.clock())
            self.counts['submitted'] += 1
            self.condition.notify()
            return True

    @staticmethod
    def _ramp_angle(ramp, time_s):
        t = min(time_s, ramp['until'])
        t1 = ramp.get('t1', ramp['until'])
        angle = ramp['angle'] + ramp['rate'] * (min(t, t1) - ramp['t0']) + ramp.get('follow_rate', 0.) * max(0., t - t1)
        return max(-ramp['limit'], min(ramp['limit'], angle))

    @staticmethod
    def _ramp_rate(ramp, time_s):
        return ramp['rate'] if time_s < ramp.get('t1', ramp['until']) else ramp.get('follow_rate', 0.)

    def _trajectory_line(self, trajectory, now, submitted):
        line, idle = trajectory.line(now)
        active = None if idle else {'trajectory': trajectory, 'next': now + trajectory.period}
        return line, submitted is None, active, submitted

    def _next_line(self, active):
        """(line, refreshed, active, submitted_s) to send now, or (None, False, active, None) when nothing is due."""
        if self.pending is not None:
            (line, ramp, submitted), self.pending = self.pending, None
            if ramp is not None and hasattr(ramp, 'line'):
                now = self.clock()
                if active is not None and active.get('trajectory') is ramp and now < active['next']:
                    active['submitted'] = submitted  # sent at the next refresh, which is due soon
                    return None, False, active, None
                return self._trajectory_line(ramp, now, submitted)
            if ramp is not None:
                ramp = dict(ramp)
                ramp['next'] = self.clock() + ramp['period']
            return line, False, ramp, submitted
        if active is None:
            return None, False, None, None
        now = self.clock()
        if now < active['next']:
            return None, False, active, None
        if 'trajectory' in active:
            return self._trajectory_line(active['trajectory'], now, active.get('submitted'))
        if now >= active['until']:
            return _target_line(active['axis'], self._ramp_angle(active, active['until']), 0.), True, None, None
        active['next'] = now + active['period']
        return (_target_line(active['axis'], self._ramp_angle(active, now), self._ramp_rate(active, now)), True,
                active, None)

    def _run(self):
        active = None
        while True:
            with self.condition:
                if active is None:
                    self.condition.wait_for(lambda: self.pending is not None or self.closed)
                else:
                    self.condition.wait_for(lambda: self.pending is not None or self.closed,
                                            timeout=max(0., active['next'] - self.clock()))
                if self.closed:
                    return
                line, refreshed, active, submitted = self._next_line(active)
            if line is None:
                continue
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
                self.counts['refreshed'] += refreshed
                self.last = {'line': line, 'ack_ms': (finished - started) * 1000., 'acked_monotonic_s': finished}
            if self.log is not None:
                self.log.write(json.dumps({'submitted': submitted, 'write': started, 'ack': finished, 'line': line,
                                           'refresh': refreshed}) + '\n')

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
        if self.log is not None and not self.thread.is_alive():
            self.log.close()


# 2026-11-11 step tests, camera mounted, 3 V, 3 rad/s: velocity P 1.0 settled +/-5 and +/-10 deg steps in about
# 0.2 s with <=0.4 deg overshoot; 0.4 (the 2026-11-05 value) now took up to 1.1 s with up to 3.7 deg overshoot.
TUNED_GAINS = {'velocity_pi': (1., 1.), 'position_p': 20.}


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

    def __init__(self, driver, axis, mode, port, firmware_mode=None, rate_hz=30., log_path=None, gains=None,
                 command_log_path=None):
        self.driver, self.axis, self.mode, self.port, self.firmware_mode = driver, axis, mode, port, firmware_mode
        self.gains = gains
        serial = mode == 'serial'
        self.feedback = MotorFeedback(driver, axis, rate_hz, expected_enabled=serial,
                                      allowed_faults=('NONE',) if serial else ('ESTOP',),
                                      on_failure=self._emergency_stop if serial else None, log_path=log_path)
        self.sender = CommandSender(driver, on_failure=self._emergency_stop, log_path=command_log_path) if serial else None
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
              rate_hz=30., log_path=None, driver_factory=None, gains=None, speed_rad_s=8., command_log_path=None,
              resume=False):
    """Open and prepare the board; the axis is enabled only by Link.start() in serial mode.

    log_path: POS samples (.motor.jsonl); command_log_path: acknowledged TARGET lines (serial mode only).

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
        info = driver.info() if hasattr(driver, 'info') else {}
        if int(info.get('version', 0) or 0) >= 18 or 'TEENSY' in str(info.get('board', '')):
            # The three-axis Teensy arm (20 V supply, 7 pole pairs, camera looking down) is not this
            # one-axis pan: CONFIG with this link's 12 V / 11 pole pairs would drive the wrong voltage
            # and commutation. Use run_live.sh arm (arm_tracking.py).
            raise LinkError('This board runs the three-axis firmware {} ({}); the pan-only link refuses it. '
                            'Use bash run_live.sh arm.'.format(info.get('version'), info.get('board')))
        if resume:
            # Keep the origin and soft limits from the original run. A rebooted
            # board has lost its configuration and needs a new explicit run.
            state = driver.status(axis)
            required = {'configured': '1', 'calibrated': '1', 'enabled': '0',
                        'fault': 'ESTOP', 'mode': firmware_mode, 'sensor_ok': '1'}
            if mode != 'serial' or any(state.get(key) != value for key, value in required.items()):
                raise LinkError('Cannot resume the prepared axis. Check the board and start a new run.')
            driver.command('CLEARSTOP')
        else:
            prepare_without_motion(driver, axis, supply_v, pole_pairs, allow_weak)
            if mode == 'serial':
                driver.setup_axis(axis, supply=supply_v, pole_pairs=pole_pairs, allow_weak=allow_weak,
                                  mode=firmware_mode, enable=False, recalibrate=False, speed=speed_rad_s,
                                  velocity_pi=tuple(gains['velocity_pi']), position_p=gains['position_p'])
        return Link(driver, axis, mode, port, firmware_mode if mode == 'serial' else None, rate_hz, log_path,
                    gains if mode == 'serial' else None, command_log_path)
    except BaseException:
        driver.close()
        raise
