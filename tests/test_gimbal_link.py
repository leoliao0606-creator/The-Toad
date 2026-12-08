"""Pan serial link against a simulated firmware 12 board: no-motion observe, serial send, stops."""
import functools
import importlib.util
import json
import math
from pathlib import Path
import sys
import threading
import time
import types

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


link_module = _load('gimbal_link_test', DEPLOY / 'gimbal_link.py')
bridge = _load('gimbal_bridge_link_test', DEPLOY / 'gimbal_bridge.py')


class FakeBoard(object):
    """Serial object for usb_control.MotorLink that answers like firmware 12 (one pan axis)."""

    def __init__(self, saved_cal=True):
        self.condition = threading.Condition()
        self.inbox, self.outbox = bytearray(), bytearray()
        self.lines, self.targets = [], []
        self.saved_cal, self.fail_target, self.stuck = saved_cal, False, False
        self.latched = self.enabled = self.configured = self.calibrated = False
        self.fault, self.mode = 'NONE', 'POS'
        self.raw_angle = self.origin = self.velocity = 0.
        self.velocity_since = None
        self.garble_first, self.wobble_after_s, self.last_target_s = False, None, None

    def __call__(self, port, baud, timeout=None, write_timeout=None):
        self.port = port
        return self

    @property
    def in_waiting(self):
        with self.condition:
            return len(self.outbox)

    def write(self, data):
        with self.condition:
            self.inbox.extend(data)
            while b'\n' in self.inbox:
                raw, _, rest = bytes(self.inbox).partition(b'\n')
                self.inbox = bytearray(rest)
                self._handle(raw.decode('ascii').strip())
            self.condition.notify_all()
        return len(data)

    def read(self, size):
        with self.condition:
            if not self.outbox:
                self.condition.wait(.02)
            data = bytes(self.outbox[:size])
            del self.outbox[:size]
            return data

    def close(self):
        pass

    def _reply(self, text):
        self.outbox.extend((text + '\n').encode('ascii'))

    def _integrate(self):
        if self.mode == 'VEL' and self.enabled and self.velocity_since is not None and not self.stuck:
            now = time.monotonic()
            self.raw_angle += self.velocity * (now - self.velocity_since)
            self.velocity_since = now

    def _handle(self, line):
        if not line:
            return
        tokens = line.split()
        command = tokens[0]
        if self.garble_first:  # stale bytes on a freshly enumerated port
            self.garble_first = False
            self._reply('ERR INVALID_CHARACTER')
        if command == 'PING':
            return self._reply('PONG')
        self.lines.append(line)
        if command == 'ESTOP':
            self.latched, self.enabled, self.fault = True, False, 'ESTOP'
            for axis in (1, 2, 3):
                self._reply('EVENT FAULT {} ESTOP'.format(axis))
            self._reply('OK ESTOP')
        elif command == 'CLEARSTOP':
            self.latched = False
            if self.fault == 'ESTOP':
                self.fault = 'NONE'
            self._reply('OK CLEARSTOP')
        elif command == 'CLEAR':
            if self.latched:
                return self._reply('ERR DISABLE_AND_CLEARSTOP_FIRST')
            self.fault = 'NONE'
            self._reply('OK CLEAR 1')
        elif command == 'CONFIG':
            self.configured, self.calibrated = True, False
            self._reply('OK CONFIG 1')
        elif command == 'LOAD_CAL':
            if not self.configured or self.fault != 'NONE':
                return self._reply('ERR DISABLE_CONFIG_CLEAR_FIRST')
            if not self.saved_cal:
                return self._reply('ERR NO_SAVED_CAL')
            self.calibrated = True
            self._reply('OK LOAD_CAL 1')
        elif command == 'ZERO':
            self.origin = self.raw_angle
            self._reply('OK ZERO 1')
        elif command == 'ENABLE':
            if self.latched or not self.calibrated or self.fault != 'NONE':
                return self._reply('ERR DISABLE_CONFIG_CALIBRATE_CLEAR_FIRST')
            self.enabled = True
            self._reply('OK ENABLE 1')
        elif command == 'TARGET':
            if not self.enabled:
                return self._reply('ERR ENABLE_FIRST')
            if self.fail_target:
                return self._reply('ERR TARGET_RANGE')
            self.targets.append(line)
            self.last_target_s = time.monotonic()
            if self.mode == 'POS' and not self.stuck:
                self.raw_angle = self.origin + float(tokens[2])
            elif self.mode == 'VEL':
                self._integrate()
                self.velocity, self.velocity_since = float(tokens[2]), time.monotonic()
            self._reply('OK TARGET 1')
        elif command == 'DISABLE':
            self._integrate()
            self.enabled, self.velocity = False, 0.
            self._reply('OK DISABLE 1')
        elif command == 'POS':
            self._integrate()
            wobble = 0.
            if (self.wobble_after_s is not None and self.last_target_s is not None
                    and time.monotonic() - self.last_target_s > self.wobble_after_s):
                wobble = math.radians(3.) * math.sin(2 * math.pi * 3. * time.monotonic())
            self._reply('POS {:.6f} 0 0 {:.5f} 0 0 {}00 {} NONE NONE'.format(
                self.raw_angle - self.origin + wobble, self.velocity, int(self.enabled), self.fault))
        elif command == 'STATUS':
            self._reply('STATUS 1 configured={} calibrated={} enabled={} mode={} fault={} sensor_ok=1 velpid=0.4,8,0,1000 '
                        'pospid=60,0,0,0 loop_us=140 i2c_errors=0'.format(
                            int(self.configured), int(self.calibrated), int(self.enabled), self.mode, self.fault))
        elif command == 'CAL':
            self._reply('OK CAL 1')
            self._reply('EVENT CAL 1 DONE')
        elif command in ('ALLOWWEAK', 'LIMIT', 'PID', 'FILTER', 'SENSOR_DT', 'FFGAIN', 'MODE', 'I2CHZ', 'SAVE_CAL'):
            if command == 'MODE':
                self.mode = tokens[2]
            self._reply('OK {} {}'.format(command, tokens[1]))
        else:
            self._reply('ERR UNKNOWN_COMMAND_OR_ARGUMENTS')


@pytest.fixture
def board(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / 'Stm32H7Driver'))
    import stm32h7_driver
    import usb_control
    fake = FakeBoard()
    monkeypatch.setattr(stm32h7_driver, 'MotorLink', functools.partial(usb_control.MotorLink, serial_factory=fake))
    fake.factory = stm32h7_driver.GimbalDriver
    return fake


def wait_until(predicate, timeout=3.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.01)
    return False


def test_observe_prepares_without_motion_latches_estop_and_reads_the_pan_angle(board, tmp_path):
    board.raw_angle = .5
    link = link_module.open_link('observe', '/dev/fake', driver_factory=board.factory, rate_hz=50,
                                 log_path=tmp_path / 'motor.jsonl')
    try:
        assert board.lines == ['ESTOP', 'CLEARSTOP', 'ALLOWWEAK 1 OFF', 'CLEAR 1', 'CONFIG 1 12 11',
                               'LOAD_CAL 1', 'ZERO 1', 'ESTOP']
        link.start()
        board.raw_angle = .6  # turned by hand: +0.1 rad from the zeroed start
        assert wait_until(lambda: abs(link.feedback.at(time.monotonic() - .01)[0] - .1) < 1e-6)
        snapshot = link.feedback.snapshot()
        assert snapshot['enabled'] is False and snapshot['fault'] == 'ESTOP' and snapshot['failure'] is None
        assert link.sender is None and link.metadata['motion_possible'] is False
    finally:
        link.close()
    assert not any(line.split()[0] in ('ENABLE', 'CAL', 'TARGET', 'TARGETS') for line in board.lines)
    assert board.lines[-1] == 'ESTOP' and not board.enabled
    samples = [json.loads(line) for line in (tmp_path / 'motor.jsonl').read_text().splitlines()]
    assert samples and samples[-1]['fault'] == 'ESTOP'


def test_missing_saved_calibration_is_refused_without_running_cal(board):
    board.saved_cal = False
    with pytest.raises(link_module.LinkError, match='no saved electrical calibration'):
        link_module.open_link('serial', '/dev/fake', driver_factory=board.factory)
    assert 'CAL 1' not in board.lines and 'ENABLE 1' not in board.lines
    assert board.lines[-1] == 'ESTOP'


def test_target_recovery_keeps_motor_origin_and_waits_for_enable(board):
    original = link_module.open_link('serial', '/dev/fake', driver_factory=board.factory)
    original.close()
    board.raw_angle = .6
    previous_commands = len(board.lines)
    resumed = link_module.open_link('serial', '/dev/fake', driver_factory=board.factory, resume=True)
    try:
        assert not board.enabled
        assert board.lines[previous_commands:] == ['ESTOP', 'STATUS 1', 'CLEARSTOP']
        resumed.start()
        assert wait_until(lambda: resumed.feedback.snapshot()['position_rad'] == pytest.approx(.6))
    finally:
        resumed.close()


def test_target_recovery_does_not_reconfigure_a_reset_board(board):
    with pytest.raises(link_module.LinkError, match='Cannot resume'):
        link_module.open_link('serial', '/dev/fake', driver_factory=board.factory, resume=True)
    assert board.lines == ['ESTOP', 'STATUS 1', 'ESTOP']


def test_serial_enables_at_start_and_sends_only_the_newest_line(board):
    link = link_module.open_link('serial', '/dev/fake', firmware_mode='VEL', driver_factory=board.factory, rate_hz=50)
    try:
        assert 'MODE 1 VEL' in board.lines and 'CAL 1' not in board.lines and not board.enabled
        link.start()
        assert board.enabled and board.mode == 'VEL'
        lines = ['TARGET 1 {:.3f}'.format(.01 * i) for i in range(30)]
        assert all(link.sender.submit(line) for line in lines)
        assert wait_until(lambda: board.targets and board.targets[-1] == lines[-1])
        assert wait_until(lambda: not link.sender.snapshot()['pending'])
        counts = link.sender.snapshot()
        assert counts['acked'] + counts['replaced'] == counts['submitted'] == 30
        assert counts['acked'] == len(board.targets) and counts['failure'] is None
        assert link.feedback.snapshot()['enabled'] is True
    finally:
        link.close()
    assert board.lines[-1] == 'ESTOP' and not board.enabled


class RecordingDriver(object):
    def __init__(self):
        self.sent = []

    def command(self, line):
        self.sent.append((time.monotonic(), line))


def test_sender_refreshes_a_ramp_between_frames_then_holds_its_end_point_once():
    driver = RecordingDriver()
    sender = link_module.CommandSender(driver)
    sender.start()
    try:
        t0 = time.monotonic()
        ramp = {'axis': 1, 'angle': .1, 'rate': .5, 't0': t0, 'until': t0 + .12, 'limit': 1.5, 'period': .02}
        assert sender.submit('TARGET 1 0.1 0.5', ramp)
        assert wait_until(lambda: driver.sent and driver.sent[-1][1].endswith(' 0'))
        time.sleep(.1)  # nothing more after the end point
    finally:
        sender.close()
    lines = [line for _, line in driver.sent]
    assert lines[0] == 'TARGET 1 0.1 0.5'
    refresh = lines[1:]
    angles = [float(line.split()[2]) for line in refresh]
    assert len(refresh) >= 3 and all(b >= a for a, b in zip(angles, angles[1:]))
    assert all(line.split()[3] == '0.5' for line in refresh[:-1])
    assert refresh[-1] == link_module._target_line(1, .1 + .5 * .12, 0.)
    assert sender.snapshot()['refreshed'] == len(refresh)
    assert link_module._target_line(1, .123456789, -.5) == bridge.format_target(1, .123456789, -.5)


def test_sender_logs_each_acknowledged_line_with_its_hand_over_write_and_ok_times(tmp_path):
    driver = RecordingDriver()
    log = tmp_path / 'run.jsonl.commands.jsonl'
    sender = link_module.CommandSender(driver, log_path=str(log))
    sender.start()
    try:
        t0 = time.monotonic()
        sender.submit('TARGET 1 0.1 0.5', {'axis': 1, 'angle': .1, 'rate': .5, 't0': t0, 'until': t0 + .08,
                                           'limit': 1.5, 'period': .02})
        assert wait_until(lambda: driver.sent and driver.sent[-1][1].endswith(' 0'))
    finally:
        sender.close()
    entries = [json.loads(line) for line in log.read_text().splitlines()]
    assert [e['line'] for e in entries] == [line for _, line in driver.sent]
    first, refreshes = entries[0], entries[1:]
    assert not first['refresh'] and t0 <= first['submitted'] <= first['write'] <= first['ack']
    assert refreshes and all(e['refresh'] and e['submitted'] is None and e['write'] <= e['ack'] for e in refreshes)


def test_two_segment_ramp_switches_to_the_follow_rate_and_matches_the_planner_formula():
    driver = RecordingDriver()
    sender = link_module.CommandSender(driver)
    sender.start()
    try:
        t0 = time.monotonic()
        ramp = {'axis': 1, 'angle': 0., 'rate': 1., 't0': t0, 't1': t0 + .06, 'follow_rate': .2,
                'until': t0 + .16, 'limit': 1.5, 'period': .015}
        sender.submit('TARGET 1 0 1', ramp)
        assert wait_until(lambda: driver.sent and driver.sent[-1][1].endswith(' 0'))
    finally:
        sender.close()
    rates = [(t - t0, line.split()[3]) for t, line in driver.sent[1:-1]]
    assert any(r == '1' for dt, r in rates if dt < .05) and any(r == '0.2' for dt, r in rates if dt > .07)
    assert driver.sent[-1][1] == link_module._target_line(1, .06 + .1 * .2, 0.)
    for when in (t0 - 1., t0 + .03, t0 + .1, t0 + 1.):
        assert link_module.CommandSender._ramp_angle(ramp, when) == pytest.approx(bridge.ramp_angle(ramp, when))


def test_a_new_line_replaces_the_ramp_and_a_plain_line_stops_refreshing():
    driver = RecordingDriver()
    sender = link_module.CommandSender(driver)
    sender.start()
    try:
        t0 = time.monotonic()
        sender.submit('TARGET 1 0 1', {'axis': 1, 'angle': 0., 'rate': 1., 't0': t0, 'until': t0 + 5.,
                                       'limit': 1.5, 'period': .02})
        assert wait_until(lambda: len(driver.sent) >= 3)
        sender.submit('TARGET 1 0.2 0')
        assert wait_until(lambda: driver.sent[-1][1] == 'TARGET 1 0.2 0')
        count = len(driver.sent)
        time.sleep(.1)
        assert len(driver.sent) == count
    finally:
        sender.close()


def test_ramp_limit_clamps_refreshed_angles():
    driver = RecordingDriver()
    sender = link_module.CommandSender(driver)
    sender.start()
    try:
        t0 = time.monotonic()
        sender.submit('TARGET 1 0.29 2', {'axis': 1, 'angle': .29, 'rate': 2., 't0': t0, 'until': t0 + .2,
                                          'limit': .3, 'period': .02})
        assert wait_until(lambda: driver.sent and driver.sent[-1][1].endswith(' 0'))
    finally:
        sender.close()
    assert max(float(line.split()[2]) for _, line in driver.sent) <= .3


def test_board_error_stops_sending_and_latches_estop(board):
    link = link_module.open_link('serial', '/dev/fake', driver_factory=board.factory, rate_hz=50)
    try:
        link.start()
        board.fail_target = True
        link.sender.submit('TARGET 1 0.1 0')
        assert wait_until(lambda: link.sender.snapshot()['failure'] is not None)
        assert 'TARGET_RANGE' in link.sender.snapshot()['failure']
        assert link.sender.submit('TARGET 1 0.2 0') is False
        assert wait_until(lambda: board.latched and not board.enabled)
    finally:
        link.close()


def test_unexpected_axis_state_stops_serial_and_hides_feedback(board):
    link = link_module.open_link('serial', '/dev/fake', driver_factory=board.factory, rate_hz=50)
    try:
        link.start()
        assert wait_until(lambda: link.feedback.snapshot()['polls'] > 0)
        board.fault, board.enabled = 'SENSOR', False
        assert wait_until(lambda: link.feedback.failure is not None)
        assert 'SENSOR' in link.feedback.failure
        assert all(math.isnan(v) for v in link.feedback.at(time.monotonic()))
        assert link.sender.submit('TARGET 1 0.1 0') is False
        assert board.latched
    finally:
        link.close()


def test_position_history_interpolates_and_refuses_stale_or_gappy_samples():
    history = link_module.PositionHistory(max_extrapolate_s=.1, max_gap_s=.25)
    assert all(math.isnan(v) for v in history.at(1.))
    history.add(1., 0., 1.)
    history.add(1.1, .1, 1.)
    history.add(1.6, .2, 0.)
    assert history.at(1.05) == pytest.approx((.05, 1.))
    assert all(math.isnan(v) for v in history.at(1.3))  # 0.5 s gap between samples
    assert history.at(1.65) == pytest.approx((.2, 0.))
    assert all(math.isnan(v) for v in history.at(1.8))  # beyond 100 ms extrapolation
    assert all(math.isnan(v) for v in history.at(.9))


@pytest.mark.parametrize('true_sign,scale', [(1, 1.), (-1, 1.), (-1, .8)])
def test_sign_check_recovers_the_sign_and_calibration_scale_from_a_hand_rotation(true_sign, scale):
    check = bridge.SignCheck()
    target = .3
    for index in range(60):
        motor = .2 * math.sin(index / 6.)
        bearing = scale * true_sign * (target - motor)
        check.update(100. + .1 * index, bearing, motor)
    result = check.result()
    assert result['suggested_sign'] == true_sign
    assert result['slope'] == pytest.approx(true_sign * scale, rel=1e-6) and result['fit_r2'] == pytest.approx(1.)


def test_sign_check_ignores_still_motor_and_gaps():
    check = bridge.SignCheck()
    for index in range(20):
        check.update(100. + .1 * index, .01 * index, 0.)
    check.interrupt()
    assert check.result() == {'pairs': 0, 'slope': None, 'fit_r2': None, 'suggested_sign': None}


def test_planner_reads_motor_feedback_at_the_estimated_exposure_time():
    class Feedback(object):
        source = 'recording'
        def __init__(self):
            self.queries = []
        def at(self, t):
            self.queries.append(t)
            return .2, 0.
        def snapshot(self, now_s=None):
            return {'source': self.source}
    feedback = Feedback()
    pan = bridge.PanBridge(bridge.PanConfig(capture_lead_s=.3), feedback=feedback, mode='observe',
                           sign_check=bridge.SignCheck())
    row = {'sequence': 1, 'timestamp_ms': 5., 'capture_monotonic_s': 100., 'fresh': True,
           'angular_motion': {'status': 'available', 'timestamp_ms': 5., 'bearing_yaw_rad_filtered': .1,
                              'yaw_rate_rad_s': 0.}}
    decision = pan.update(row, 100.1)
    assert feedback.queries[0] == pytest.approx(99.7) and feedback.queries[1] == pytest.approx(100.1)
    assert decision['position']['angle_rad'] == pytest.approx(.3)
    assert decision['input']['horizon_s'] == pytest.approx(.4)
    assert decision['mode'] == 'observe' and decision['submitted'] is False and 'sign_check' in decision


def test_bridge_rejects_inconsistent_modes():
    config = bridge.PanConfig()
    with pytest.raises(ValueError):
        bridge.PanBridge(config, mode='serial', feedback=bridge.FixedFeedback())
    with pytest.raises(ValueError):
        bridge.PanBridge(config, mode='observe')
    with pytest.raises(ValueError):
        bridge.PanBridge(config, mode='teleport')


def test_find_port_prefers_an_explicit_existing_path(tmp_path):
    device = tmp_path / 'ttyACM9'
    device.write_text('')
    assert link_module.find_port(str(device)) == str(device)
    with pytest.raises(link_module.LinkError):
        link_module.find_port(str(tmp_path / 'missing'))


def _realtime_fakes(monkeypatch, tmp_path, frames=8):
    realtime = _load('nano_realtime_link_test', DEPLOY / 'realtime.py')
    import cv2

    class Capture:
        def __init__(self, *args):
            self.count, self.lock = 0, threading.Lock()
        def isOpened(self):
            return True
        def read(self):
            time.sleep(.03)
            with self.lock:
                self.count += 1
                return (True, np.zeros((4, 4, 3), np.uint8)) if self.count <= frames else (False, None)
        def get(self, prop):
            return 0.
        def release(self):
            pass

    class Processor:
        class engine:
            input_shape = (1, 3, 4, 4)
        def __init__(self, *args, **kwargs):
            pass
        def warmup(self):
            pass
        def process(self, frame, timestamp_ms):
            angular = {'status': 'available', 'reason': 'observed_filtered_motion', 'timestamp_ms': timestamp_ms,
                       'bearing_yaw_rad_filtered': .05, 'yaw_rate_rad_s': .1}
            return {'timestamp_ms': timestamp_ms, 'angular_motion': angular, 'motion': {},
                    'timings_ms': {'total': 1.}}, frame
        def close(self):
            pass

    (tmp_path / 'fake.engine').write_bytes(b'engine')
    (tmp_path / 'tracker.json').write_text('{}')
    monkeypatch.setattr(realtime, 'Processor', Processor)
    monkeypatch.setattr(cv2, 'VideoCapture', Capture)
    return realtime, cv2


def test_serial_cli_requires_an_explicit_sign(monkeypatch, tmp_path):
    realtime, cv2 = _realtime_fakes(monkeypatch, tmp_path)
    monkeypatch.setattr(sys, 'argv', ['realtime.py', '--engine', str(tmp_path / 'fake.engine'), '--pipeline', 'x',
                                      '--port', '0', '--records', str(tmp_path / 'r.jsonl'), '--gimbal', 'serial'])
    with pytest.raises(SystemExit):
        realtime.main()


def test_live_loop_observe_reads_the_board_and_never_enables(board, monkeypatch, tmp_path):
    realtime, cv2 = _realtime_fakes(monkeypatch, tmp_path)
    original = realtime.load_sibling

    def load_sibling(name):
        module = original(name)
        if name == 'gimbal_link':
            open_link = module.open_link
            return types.SimpleNamespace(find_port=lambda port: '/dev/fake',
                                         open_link=lambda *a, **k: open_link(*a, driver_factory=board.factory, **k))
        return module

    monkeypatch.setattr(realtime, 'load_sibling', load_sibling)
    records = tmp_path / 'live.jsonl'
    monkeypatch.setattr(sys, 'argv', ['realtime.py', '--engine', str(tmp_path / 'fake.engine'),
        '--tracker-config', str(tmp_path / 'tracker.json'), '--pipeline', 'x', '--port', '0',
        '--records', str(records), '--gimbal', 'observe'])
    previous = cv2.getNumThreads()
    try:
        realtime.main()
    finally:
        cv2.setNumThreads(previous)
    lines = [json.loads(line) for line in records.read_text().splitlines()]
    metadata, frames, summary = lines[0], lines[1:-1], lines[-1]
    assert metadata['gimbal']['mode'] == 'observe' and metadata['gimbal']['link']['motion_possible'] is False
    assert frames and all(f['gimbal']['submitted'] is False for f in frames)
    assert any(f['gimbal']['motor']['fault'] == 'ESTOP' for f in frames)
    assert summary['gimbal']['sent_commands'] == 0 and 'sign_check' in summary['gimbal']
    assert not any(line.split()[0] in ('ENABLE', 'CAL', 'TARGET') for line in board.lines)
    assert board.lines[-1] == 'ESTOP'
    assert Path(str(records) + '.motor.jsonl').read_text()


def _smoke(monkeypatch):
    monkeypatch.syspath_prepend(str(DEPLOY))
    return _load('pan_smoke_test_test', DEPLOY / 'pan_smoke_test.py')


def test_smoke_read_only_never_enables_and_reports_the_hand_rotation(board, monkeypatch, tmp_path):
    smoke = _smoke(monkeypatch)
    steps = iter([.0, .05, .1, .15, .2] + [.2] * 100)
    clock = {'now': 0.}

    def sleep(seconds):  # a hand rotation while the script waits between reads
        clock['now'] += seconds
        board.raw_angle = next(steps)

    port = tmp_path / 'ttyACM0'
    port.write_text('')
    report = smoke.main(['--port', str(port), '--read-seconds', '1', '--report', str(tmp_path / 'r.json')],
                        driver_factory=board.factory, clock=lambda: clock['now'], sleep=sleep)
    assert report['samples'] == 5
    assert report['outcome'] == 'read_only_ok' and report['pan_deg_max'] > report['pan_deg_min']
    assert not any(line.split()[0] in ('ENABLE', 'CAL', 'TARGET') for line in board.lines)
    assert board.lines[-1] == 'ESTOP'
    assert json.loads((tmp_path / 'r.json').read_text())['outcome'] == 'read_only_ok'


def test_smoke_move_steps_and_velocity_pulse_pass_then_estop(board, monkeypatch, tmp_path):
    smoke = _smoke(monkeypatch)
    port = tmp_path / 'ttyACM0'
    port.write_text('')
    report = smoke.main(['--port', str(port), '--yes-move', '--velocity', '--vel-seconds', '.2', '--hold-s', '.2'],
                        driver_factory=board.factory)
    assert report['outcome'] == 'pass', report
    assert all(step['hold']['ok'] and step['hold']['max_abs_error_deg'] < .01 for step in report['steps'])
    assert any(l.startswith('PID 1 VEL 1.0 1.0 ') for l in board.lines)  # tuned camera-mounted defaults (2026-11-11)
    assert any(l.startswith('PID 1 POS 20.0 ') for l in board.lines)
    assert [round(s['target_deg']) for s in report['steps']] == [5, 0, -5, 0]
    assert 'LIMIT 1 2 2.0 1' in board.lines or any(l.startswith('LIMIT 1 2') for l in board.lines)
    assert 'MODE 1 VEL' in board.lines and 'CAL 1' not in board.lines
    for pulse in report['velocity']:
        assert pulse['measured_deg_s'] == pytest.approx(pulse['command_deg_s'], rel=.2)
    assert board.lines[-1] == 'ESTOP' and not board.enabled


def test_smoke_stuck_motor_fails_and_estops(board, monkeypatch, tmp_path):
    smoke = _smoke(monkeypatch)
    port = tmp_path / 'ttyACM0'
    port.write_text('')
    board.stuck = True
    report = smoke.main(['--port', str(port), '--yes-move', '--settle-s', '.3'], driver_factory=board.factory)
    assert report['outcome'] == 'fail' and 'not reached' in report['error']
    assert board.lines[-1] == 'ESTOP' and not board.enabled


def test_smoke_rejects_unsafe_settings(monkeypatch):
    smoke = _smoke(monkeypatch)
    for argv in (['--step-deg', '30'], ['--volts', '5'], ['--vel-rad-s', '3']):
        with pytest.raises(SystemExit):
            smoke.main(argv)


def test_smoke_hold_check_catches_oscillation_that_starts_after_the_step(board, monkeypatch, tmp_path):
    smoke = _smoke(monkeypatch)
    port = tmp_path / 'ttyACM0'
    port.write_text('')
    board.wobble_after_s = .15  # reached within ~60 ms, then rings at 3 Hz +/-3 deg
    report = smoke.main(['--port', str(port), '--yes-move', '--hold-s', '.6'], driver_factory=board.factory)
    assert report['outcome'] == 'fail' and 'oscillated' in report['error']
    assert report['steps'][0]['reached'] and not report['steps'][0]['hold']['ok']
    assert board.lines[-1] == 'ESTOP' and not board.enabled


def test_first_contact_err_is_retried_once(board):
    board.garble_first = True
    link = link_module.open_link('observe', '/dev/fake', driver_factory=board.factory)
    try:
        assert board.lines.count('ESTOP') >= 2  # failed session closed with ESTOP, new one opened
    finally:
        link.close()


def test_serial_link_sends_the_tuned_gains_and_records_them(board):
    link = link_module.open_link('serial', '/dev/fake', driver_factory=board.factory,
                                 gains={'velocity_pi': (.3, .5), 'position_p': 15.})
    try:
        assert 'PID 1 VEL 0.3 0.5 0 1000' in board.lines and 'PID 1 POS 15.0 0 0 0' in board.lines
        assert link.metadata['gains'] == {'velocity_pi': [.3, .5], 'position_p': 15.}
    finally:
        link.close()


def test_position_history_looks_up_many_times_like_single_lookups():
    history = link_module.PositionHistory()
    for index in range(20):
        history.add(100. + index * .02, .1 * index, .5)
    times = [99.9, 100.005, 100.13, 100.38, 100.45, 100.52]
    many = history.positions_at(times)
    for t, value in zip(times, many):
        single = history.at(t)[0]
        assert (math.isnan(value) and math.isnan(single)) or value == pytest.approx(single)
