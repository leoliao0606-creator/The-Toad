"""Pan dry-run planning: both paths, smoothing, hold/stop cases and command text."""
import ast
import importlib.util
import json
import math
from pathlib import Path
import re
import sys
import threading
import time

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bridge = _load('gimbal_bridge_test', DEPLOY / 'gimbal_bridge.py')


def row(bearing=.1, rate=.2, capture=100., status='available', fresh=True, timestamp=5000., sequence=7):
    return {'sequence': sequence, 'timestamp_ms': timestamp, 'capture_monotonic_s': capture, 'fresh': fresh,
            'angular_motion': {'status': status, 'reason': 'observed_filtered_motion' if status == 'available' else 'warming_up',
                               'timestamp_ms': timestamp, 'bearing_yaw_rad_filtered': bearing,
                               'yaw_rate_rad_s': rate, 'calibration_quality': 'photo_estimate'}}


def planner(**kwargs):
    feedback = kwargs.pop('feedback', None)
    return bridge.PanBridge(bridge.PanConfig(**kwargs), feedback=feedback)


@pytest.mark.parametrize('sign', [1, -1])
def test_both_paths_use_motor_angle_bearing_and_predicted_rate(sign):
    feedback = bridge.FixedFeedback(position_rad=.3, velocity_rad_s=.1)
    decision = planner(sign=sign, capture_lead_s=.05, velocity_gain=2., feedback=feedback).update(row(), 100.15)
    horizon, rate = .2, .1 + sign * .2
    target_now = .3 + sign * .1 + rate * horizon
    assert decision['usable'] and decision['input']['horizon_s'] == pytest.approx(horizon)
    assert decision['target']['predicted_angle_rad'] == pytest.approx(target_now)
    position, velocity = decision['position'], decision['velocity']
    assert position['angle_rad'] == pytest.approx(target_now) and position['rate_rad_s'] == pytest.approx(rate)
    assert position['command'] == bridge.format_target(1, position['angle_rad'], position['rate_rad_s'])
    assert velocity['error_rad'] == pytest.approx(target_now - .3)
    assert velocity['rate_rad_s'] == pytest.approx(rate + 2. * (target_now - .3))
    assert velocity['command'] == bridge.format_target(1, velocity['rate_rad_s'])
    assert decision['command'] == position['command'] and decision['sent'] is False


def test_active_path_selects_the_command_a_serial_mode_would_send():
    decision = planner(path='velocity').update(row(), 100.1)
    assert decision['active_path'] == 'velocity' and decision['command'] == decision['velocity']['command']
    assert bridge.PanConfig(path='velocity').as_dict()['firmware_mode_required'] == 'VEL'


@pytest.mark.parametrize('frame,now,reason', [
    (row(status='unavailable'), 100.1, 'warming_up'),
    (row(fresh=False), 100.1, 'stale_frame'),
    (row(bearing=float('nan')), 100.1, 'invalid_numbers'),
    (row(), 99.9, 'clock_order'),
    (row(), 100.6, 'prediction_horizon_exceeded'),
])
def test_unusable_frames_hold_both_paths_when_nothing_is_moving(frame, now, reason):
    decision = planner().update(frame, now)
    assert not decision['usable'] and decision['reason'] == reason and decision['command'] is None
    assert decision['position'] == {'action': 'hold', 'reason': reason, 'command': None}
    assert decision['velocity']['action'] == 'hold'


def test_angular_estimate_from_another_frame_is_rejected():
    frame = row()
    frame['angular_motion']['timestamp_ms'] = 4900.
    assert planner().update(frame, 100.1)['reason'] == 'angular_timestamp_mismatch'


def test_velocity_keeps_rate_briefly_then_sends_zero_once():
    pan = planner(path='velocity', velocity_hold_s=.1)
    assert pan.update(row(capture=100.), 100.1)['velocity']['rate_rad_s'] != 0
    kept = pan.update(row(status='unavailable', capture=100.05), 100.15)
    assert kept['velocity'] == {'action': 'hold', 'reason': 'keep_last_velocity', 'command': None}
    stopped = pan.update(row(status='unavailable', capture=100.15), 100.25)
    assert stopped['velocity']['reason'] == 'stop' and stopped['velocity']['cause'] == 'warming_up'
    assert stopped['command'] == 'TARGET 1 0'
    again = pan.update(row(status='unavailable', capture=100.25), 100.35)
    assert again['velocity']['action'] == 'hold' and again['command'] is None
    assert pan.summary()['paths']['velocity']['reasons']['stop'] == 1


def test_tick_stops_velocity_when_frames_stop_and_position_needs_nothing():
    pan = planner(path='velocity')
    assert pan.tick(100.) is None
    pan.update(row(), 100.1)
    assert pan.tick(100.15) is None  # still inside velocity_hold_s
    stop = pan.tick(100.25)
    assert stop['velocity']['command'] == 'TARGET 1 0' and stop['velocity']['cause'] == 'no_new_frames'
    assert stop['position']['action'] == 'hold'
    assert pan.tick(100.5) is None


def test_deadband_ignores_small_bearing_but_keeps_rate():
    decision = planner(deadband_rad=.01).update(row(bearing=.005, rate=.2), 100.1)
    assert decision['input']['deadband'] and decision['position']['angle_rad'] == pytest.approx(.2 * .1)


def test_position_limits_are_clamped_and_recorded():
    config = dict(max_rate_rad_s=1., max_step_rad=.2, limit_rad=.5)
    fast = planner(max_rate_rad_s=1.).update(row(bearing=0., rate=3.), 100.1)['position']
    assert fast['rate_rad_s'] == 1. and fast['clamped'] == ['rate']
    assert fast['angle_rad'] == pytest.approx(.3)  # the prediction keeps the observed rate
    far = planner(**config).update(row(bearing=.4, rate=0.), 100.1)['position']
    assert far['angle_rad'] == pytest.approx(.2) and far['clamped'] == ['step']
    edge = planner(feedback=bridge.FixedFeedback(.45), **config).update(row(bearing=.15, rate=.5), 100.1)['position']
    assert edge['angle_rad'] == .5 and 'soft_limit' in edge['clamped'] and edge['rate_rad_s'] == 0.


def test_velocity_limits_never_push_past_the_soft_limit():
    config = dict(max_rate_rad_s=1., limit_rad=.5, velocity_gain=2.)
    fast = planner(**config).update(row(bearing=.3, rate=.8), 100.1)['velocity']
    assert fast['rate_rad_s'] == 1. and fast['clamped'] == ['rate']
    beyond = planner(feedback=bridge.FixedFeedback(.5), **config).update(row(bearing=.2, rate=.3), 100.1)['velocity']
    assert beyond['rate_rad_s'] == 0. and beyond['clamped'] == ['soft_limit']
    inward = planner(feedback=bridge.FixedFeedback(.5), **config).update(row(bearing=-.2, rate=-.1), 100.1)['velocity']
    assert inward['rate_rad_s'] < 0


def test_smoother_passes_through_when_disabled_and_has_no_lag_at_constant_speed():
    off = bridge.TargetSmoother(0.)
    assert off.update(1., .3, .2) == (.3, .2, 1.)
    smooth = bridge.TargetSmoother(.15)
    for index in range(30):
        t = 100. + .1 * index
        angle, rate, alpha = smooth.update(t, .2 * (t - 100.), .2)
    assert angle == pytest.approx(.2 * (t - 100.)) and rate == pytest.approx(.2)
    assert alpha == pytest.approx(1 - math.exp(-.1 / .15))


def test_smoother_reduces_jitter_and_restarts_after_a_gap():
    smooth = bridge.TargetSmoother(.3, reset_s=.5)
    noise = [.02 if i % 2 else -.02 for i in range(40)]
    output = [smooth.update(100. + .1 * i, n, 0.)[0] for i, n in enumerate(noise)]
    assert max(abs(v) for v in output[20:]) < .02
    assert smooth.update(110., .4, .1) == (.4, .1, 1.)


def test_unusable_frame_resets_smoothing_state():
    pan = planner(smooth_tau_s=.3)
    pan.update(row(bearing=.1, capture=100.), 100.1)
    pan.update(row(status='unavailable', capture=100.1), 100.2)
    fresh = pan.update(row(bearing=.3, rate=0., capture=100.2), 100.3)
    assert fresh['target']['smoothing_alpha'] == 1. and fresh['target']['smooth_angle_rad'] == pytest.approx(.3)


@pytest.mark.parametrize('kwargs', [dict(axis=4), dict(sign=0), dict(sign=True), dict(path='torque'),
                                    dict(capture_lead_s=-1), dict(max_rate_rad_s=9.), dict(limit_rad=float('inf')),
                                    dict(velocity_gain=0.), dict(smooth_tau_s=3.), dict(velocity_hold_s=.8)])
def test_invalid_configuration_is_rejected(kwargs):
    with pytest.raises(ValueError):
        bridge.PanConfig(**kwargs)


def test_command_text_matches_teammate_driver_and_firmware_line_rules(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / 'Stm32H7Driver'))
    import stm32h7_driver
    import usb_control
    driver = stm32h7_driver.GimbalDriver.__new__(stm32h7_driver.GimbalDriver)
    driver.command = lambda line, expected=None: line
    for value, rate in ((.04102906, -4.0371e-05), (-1.4835298, 6.), (0., 0.)):
        line = bridge.format_target(1, value, rate)
        assert line == driver.target(1, value, rate=rate)
        usb_control.encode_command(line)
    assert bridge.format_target(1, -.371788) == driver.target(1, -.371788)


def test_echo_shows_both_paths_and_marks_the_active_one(capsys):
    pan = planner(path='velocity')
    pan.echo = bridge.echo_decision
    pan.update(row(), 100.1)
    line = capsys.readouterr().out
    assert '*VEL TARGET 1 ' in line and '| POS TARGET 1 ' not in line and 'POS TARGET 1 ' in line


def test_replay_writes_every_decision_per_path_and_refuses_to_overwrite(tmp_path, capsys):
    records = tmp_path / 'live.jsonl'
    frames = [dict(row(capture=100. + .1 * i, timestamp=100. * i, sequence=i), host_frame_age_ms=140.) for i in range(4)]
    frames[2]['angular_motion']['status'] = 'unavailable'
    records.write_text('\n'.join(json.dumps(r) for r in [{'type': 'metadata'}] + frames + [{'type': 'summary'}]) + '\n')
    output = tmp_path / 'decisions.jsonl'
    summary = bridge.main(['--replay', str(records), '--output', str(output), '--pan-path', 'velocity',
                           '--pan-smooth-ms', '100'])
    assert summary['frames'] == 4 and summary['usable_frames'] == 3
    assert summary['paths']['position']['planned'] == 3
    assert summary['paths']['velocity']['planned'] == 4  # three tracking lines and one stop
    assert summary['horizon_ms_median'] == pytest.approx(140.)
    assert len(output.read_text().splitlines()) == 4
    capsys.readouterr()
    with pytest.raises(SystemExit):
        bridge.main(['--replay', str(records), '--output', str(output)])


def test_nano_files_keep_python36_syntax():
    for name in ('gimbal_bridge.py', 'realtime.py', 'replay_preview.py'):
        ast.parse((DEPLOY / name).read_text(), feature_version=(3, 6))


def test_live_page_keeps_existing_check_ids_and_adds_the_pan_chain():
    page = (DEPLOY / 'live_preview.html').read_text()
    ids = set(re.findall(r'id="([^"]+)"', page))
    assert {'frame', 'mode', 'model', 'status', 'seq', 'dropped', 'age', 'rate', 'cost', 'score',
            'raw-score', 'speed', 'yaw', 'notice'} <= ids
    assert {'pos-command', 'vel-command', 'angle-chart', 'rate-chart', 'bar', 'banner'} <= ids


def test_replay_preview_rebases_time_and_recomputes_the_planner(monkeypatch):
    monkeypatch.syspath_prepend(str(DEPLOY))
    replay_preview = _load('replay_preview_test', DEPLOY / 'replay_preview.py')
    rows = [dict(row(capture=50. + .1 * i, timestamp=100. * i, sequence=i), host_frame_age_ms=150.,
                 selected=None, source_size=[64, 36], motion={'status': 'observed'},
                 gimbal={'stale': 'from the Nano'}) for i in range(3)]

    class Preview:
        published = []
        def publish(self, image, frame):
            self.published.append(frame)

    clock = {'now': 1000.}
    def sleep(seconds):
        clock['now'] += seconds
    pan = bridge.PanBridge(bridge.PanConfig(path='velocity'))
    count = replay_preview.replay(rows, pan, Preview(), replay_preview.FrameSource(None, 64), 500.,
                                  clock=lambda: clock['now'], sleep=sleep)
    assert count == 3
    first, last = Preview.published[0], Preview.published[-1]
    assert first['replay'] and first['fresh'] and first['host_frame_age_ms'] == pytest.approx(150.)
    assert last['capture_monotonic_s'] == pytest.approx(1000.2 - .15)
    assert last['gimbal']['active_path'] == 'velocity' and last['gimbal']['command'].startswith('TARGET 1 ')


def test_live_loop_records_dry_run_decisions_without_serial(monkeypatch, tmp_path):
    realtime = _load('nano_realtime_gimbal_test', DEPLOY / 'realtime.py')
    import cv2

    class Capture:
        def __init__(self, *args):
            self.count, self.lock = 0, threading.Lock()
        def isOpened(self):
            return True
        def read(self):
            time.sleep(.01)
            with self.lock:
                self.count += 1
                return (True, np.zeros((4, 4, 3), np.uint8)) if self.count <= 6 else (False, None)
        def get(self, prop):
            return 0.
        def release(self):
            pass

    class Processor:
        class engine:
            input_shape = (1, 3, 4, 4)
        def __init__(self, *args, **kwargs):
            self.calls = 0
        def warmup(self):
            pass
        def process(self, frame, timestamp_ms):
            self.calls += 1
            angular = {'status': 'available' if self.calls > 1 else 'unavailable', 'reason': 'warming_up',
                       'timestamp_ms': timestamp_ms, 'bearing_yaw_rad_filtered': .05, 'yaw_rate_rad_s': .1}
            return {'timestamp_ms': timestamp_ms, 'angular_motion': angular, 'motion': {},
                    'timings_ms': {'total': 1.}}, frame
        def close(self):
            pass

    engine = tmp_path / 'fake.engine'
    engine.write_bytes(b'engine')
    tracker = tmp_path / 'tracker.json'
    tracker.write_text('{}')
    records = tmp_path / 'live.jsonl'
    previous = cv2.getNumThreads()
    monkeypatch.setattr(realtime, 'Processor', Processor)
    monkeypatch.setattr(cv2, 'VideoCapture', Capture)
    monkeypatch.setattr(sys, 'argv', ['realtime.py', '--engine', str(engine), '--tracker-config', str(tracker),
        '--pipeline', 'fake', '--port', '0', '--records', str(records), '--gimbal', 'dry-run', '--pan-sign', '-1',
        '--pan-path', 'velocity', '--pan-smooth-ms', '100'])
    try:
        realtime.main()
    finally:
        cv2.setNumThreads(previous)
    lines = [json.loads(line) for line in records.read_text().splitlines()]
    metadata, frames, summary = lines[0], lines[1:-1], lines[-1]
    config = metadata['gimbal']['config']
    assert metadata['gimbal']['mode'] == 'dry_run' and metadata['gimbal']['serial_opened'] is False
    assert config['sign'] == -1 and config['path'] == 'velocity' and config['smooth_tau_s'] == pytest.approx(.1)
    assert frames and all(f['gimbal']['sent'] is False for f in frames)
    planned = [f['gimbal'] for f in frames if f['gimbal']['usable']]
    assert planned and all(p['command'].startswith('TARGET 1 -') for p in planned)
    assert all(p['position']['command'].startswith('TARGET 1 -') for p in planned)
    assert summary['gimbal']['sent_commands'] == 0 and summary['gimbal']['active_path'] == 'velocity'


def test_rate_mode_none_ignores_the_camera_rate_for_prediction_and_feed_forward():
    feedback = bridge.FixedFeedback(position_rad=.3)
    decision = planner(rate_mode='none', capture_lead_s=.25, feedback=feedback).update(row(bearing=.1, rate=1.5), 100.13)
    assert decision['target']['predicted_angle_rad'] == pytest.approx(.4)  # motor + bearing, no rate * horizon
    assert decision['target']['smooth_rate_rad_s'] == pytest.approx(1.5) and decision['target']['used_rate_rad_s'] == 0.
    assert decision['position']['rate_rad_s'] == 0. and decision['position']['angle_rad'] == pytest.approx(.4)
    assert decision['velocity']['feed_forward_rad_s'] == 0.


def test_correction_gain_moves_part_of_the_way_toward_the_target():
    feedback = bridge.FixedFeedback(position_rad=.2)
    decision = planner(rate_mode='none', correction_gain=.5, feedback=feedback).update(row(bearing=.1, rate=0.), 100.1)
    assert decision['position']['angle_rad'] == pytest.approx(.25)


@pytest.mark.parametrize('kwargs', [dict(rate_mode='half'), dict(correction_gain=0.), dict(correction_gain=1.5)])
def test_rate_mode_and_correction_gain_are_validated(kwargs):
    with pytest.raises(ValueError):
        bridge.PanConfig(**kwargs)
