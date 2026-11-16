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


def test_echo_shows_the_ball_the_error_and_the_active_command(capsys):
    pan = planner(path='velocity', feedback=bridge.FixedFeedback(position_rad=.05))
    pan.echo = bridge.echo_decision
    frame = row(bearing=math.radians(2.))
    frame.update(selected={'confidence': .62}, selection_threshold=.5,
                 detector_diagnostics={'model_observations': [{'confidence': .62}, {'confidence': .2}]})
    pan.update(frame, 100.1)
    line = capsys.readouterr().out
    assert '*VEL TARGET 1 ' in line and 'POS TARGET' not in line
    assert 'ball conf 0.62 off-centre +2.00deg' in line and 'motor +2.86deg' in line and 'error ' in line
    lost = row(status='unavailable')
    lost.update(selection_threshold=.5, detector_diagnostics={'model_observations': [{'confidence': .31}]})
    pan.update(lost, 100.2)
    line = capsys.readouterr().out
    assert 'NO TARGET warming_up (best 0.31 < 0.50)' in line and 'motor +2.86deg' in line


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
    for name in ('gimbal_bridge.py', 'realtime.py', 'replay_preview.py', 'pan_metrics.py', 'pipeline_latency.py', 'pan_figure.py',
                 'pan_smoothness.py', 'pan_sim.py', 'gain_sweep.py',
                 'gimbal_link.py'):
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


def test_base_kalman_tracks_constant_speed_and_extrapolates_with_a_decaying_rate():
    kf = bridge.BaseKalman(tau_s=.12, sigma_rad=math.radians(.2), accel=10.)
    for index in range(60):
        t = 100. + index / 60.
        angle, rate, info = kf.update(t, .5 * (t - 100.))
    assert info['reset'] is None and 0 < info['gain'] < 1
    assert angle == pytest.approx(.5 * (t - 100.), abs=1e-4) and rate == pytest.approx(.5, abs=1e-3)
    predicted, rate_then = kf.predict(.4)
    decay = math.exp(-.4 / .12)
    assert predicted == pytest.approx(angle + rate * .12 * (1 - decay))
    assert rate_then == pytest.approx(rate * decay)
    assert kf.predict(.4, max_rate=.1)[1] == pytest.approx(.1 * decay)  # rate clipped before extrapolating


def test_base_kalman_restarts_after_a_gap_and_rejects_a_jump_instead_of_turning_it_into_rate():
    kf = bridge.BaseKalman(reset_s=.5)
    assert kf.update(100., .1)[2]['reset'] == 'start'
    for index in range(1, 30):
        kf.update(100. + index / 60., .1)
    jumped = kf.update(100.5, .1 + math.radians(20.))  # target switch or outlier
    assert jumped[2]['reset'] == 'innovation_gate' and jumped[1] == 0. and jumped[0] == pytest.approx(.1 + math.radians(20.))
    later = kf.update(101.2, .2)
    assert later[2]['reset'] == 'gap' and later[:2] == (.2, 0.)


def _decelerating(kf, frames=24):
    """1 rad/s at 24 Hz for 21 frames, then half a step and hold: a hand-held ball braking hard."""
    infos = []
    for index in range(frames):
        t = 100. + index / 24.
        infos.append(kf.update(t, (index if index <= 20 else 20.5) / 24.))
    return infos


def test_base_kalman_stop_cut_drops_the_rate_on_a_measurement_behind_the_motion():
    plain = _decelerating(bridge.BaseKalman(sigma_rad=math.radians(.2)))
    cut = _decelerating(bridge.BaseKalman(sigma_rad=math.radians(.2), stop_sigma=3., stop_keep=.3))
    assert not any(info[2]['stop_cut'] for info in plain)
    assert not any(info[2]['stop_cut'] for info in cut[:21])  # steady motion never trips it
    assert cut[21][2]['stop_cut'] and cut[21][2]['innovation_rad'] < -math.radians(.6)
    assert plain[21][1] > math.radians(10.)  # the plain filter still carries a forward rate
    assert cut[21][1] == pytest.approx(.3 * plain[21][1])
    assert cut[21][0] == pytest.approx(plain[21][0])  # only the rate is cut, not the angle


def test_base_kalman_stop_cut_waits_for_the_filter_when_the_rate_is_already_small():
    kf = bridge.BaseKalman(sigma_rad=math.radians(.2), stop_sigma=3.)
    for index in range(21):
        kf.update(100. + index / 24., .5 * index / 24.)
    angle, rate, info = kf.update(100. + 21 / 24., .5 * 20 / 24.)  # dead stop: the update alone drops the rate
    assert not info['stop_cut'] and abs(rate) < math.radians(10.)


def test_base_kalman_stop_cut_ignores_a_measurement_ahead_of_the_motion():
    kf = bridge.BaseKalman(sigma_rad=math.radians(.2), stop_sigma=3.)
    for index in range(20):
        kf.update(100. + index / 24., .5 * index / 24.)
    angle, rate, info = kf.update(100. + 20 / 24., .5 * 20 / 24. + math.radians(1.))  # jumps forward, same sign
    assert not info['stop_cut'] and rate > .5


def test_kalman_rate_mode_predicts_from_the_base_frame_angle_and_ignores_the_camera_rate():
    feedback = bridge.FixedFeedback(position_rad=.3)
    pan = planner(rate_mode='kalman', capture_lead_s=.25, feedback=feedback, max_step_rad=math.radians(40.))
    first = pan.update(row(bearing=.1, rate=1.5, capture=100.), 100.02)
    assert first['target']['kalman']['reset'] == 'start'
    assert first['target']['predicted_angle_rad'] == pytest.approx(.4) and first['position']['rate_rad_s'] == 0.
    # The target moves at 0.5 rad/s while the camera-relative rate claims 1.5 rad/s.
    for index in range(1, 60):
        capture = 100. + index / 60.
        decision = pan.update(row(bearing=.1 + .5 * (capture - 100.), rate=1.5, capture=capture), capture + .02)
        if index == 30:  # an unusable frame holds but keeps the filter state
            held = pan.update(row(status='unavailable', capture=capture + .005), capture + .025)
            assert held['position']['action'] == 'hold'
    target = decision['target']
    assert target['kalman']['reset'] is None and target['smooth_rate_rad_s'] == pytest.approx(.5, abs=.01)
    horizon = decision['input']['horizon_s']
    assert horizon == pytest.approx(.27)
    decay = math.exp(-horizon / .12)
    assert target['predicted_angle_rad'] == pytest.approx(target['smooth_angle_rad'] + target['smooth_rate_rad_s'] * .12 * (1 - decay))
    assert target['used_rate_rad_s'] == pytest.approx(target['smooth_rate_rad_s'] * decay)
    assert decision['position']['rate_rad_s'] == pytest.approx(target['used_rate_rad_s'])
    assert pan.config.as_dict()['kalman_tau_s'] == pytest.approx(.12)


def test_kalman_current_feed_forward_sends_the_filtered_rate_clipped_to_the_rate_limit():
    feedback = bridge.FixedFeedback(position_rad=0.)
    results = {}
    for mode in ('decayed', 'current'):
        pan = planner(rate_mode='kalman', kalman_feed_forward=mode, capture_lead_s=.13, feedback=feedback,
                      max_step_rad=math.radians(40.), max_rate_rad_s=1.)
        for index in range(60):
            capture = 100. + index / 8.
            decision = pan.update(row(bearing=.4 * (capture - 100.) - 2., rate=0., capture=capture), capture + .11)
        results[mode] = decision
    current, decayed = results['current'], results['decayed']
    assert current['target']['smooth_rate_rad_s'] == pytest.approx(.4, abs=.01)
    assert current['position']['rate_rad_s'] == pytest.approx(current['target']['smooth_rate_rad_s'])
    assert decayed['position']['rate_rad_s'] == pytest.approx(.4 * math.exp(-.24 / .12), abs=.01)
    # identical predicted angle; only the rate sent with it differs
    assert current['target']['predicted_angle_rad'] == pytest.approx(decayed['target']['predicted_angle_rad'])
    fast = planner(rate_mode='kalman', kalman_feed_forward='current', feedback=feedback, max_rate_rad_s=.2,
                   max_step_rad=math.radians(40.))
    for index in range(60):
        capture = 100. + index / 8.
        decision = fast.update(row(bearing=.4 * (capture - 100.) - 2., rate=0., capture=capture), capture + .11)
    assert decision['position']['rate_rad_s'] == pytest.approx(.2)


def test_ramp_set_point_continues_from_where_the_last_ramp_is_without_jumping():
    feedback = bridge.FixedFeedback(position_rad=0.)
    pan = planner(rate_mode='none', setpoint_mode='ramp', correction_gain=1., feedback=feedback)
    first = pan.update(row(bearing=.1, capture=100.), 100.12)['position']
    assert first['angle_rad'] == 0. and first['rate_rad_s'] == pytest.approx(.1 / .12)
    assert first['ramp']['until'] == pytest.approx(100.12 + .25) and first['ramp']['period'] == pytest.approx(.04)
    second = pan.update(row(bearing=.1, capture=100.12), 100.24)['position']
    assert second['angle_rad'] == pytest.approx(.1)  # exactly where the first ramp had the set point
    assert second['rate_rad_s'] == pytest.approx(0.)  # target reached: no further ramp
    # A missed frame holds the command; the ramp ends at 'until' and the next ramp starts from its end point.
    pan.update(row(status='unavailable', capture=100.24), 100.36)
    late = pan.update(row(bearing=.3, capture=100.6), 100.8)['position']
    assert late['angle_rad'] == pytest.approx(.1)
    assert pan.ramp_setpoint(101.5) == pytest.approx(late['ramp']['goal_rad'])


def test_ramp_restarts_from_the_motor_when_the_motor_did_not_follow():
    class Feedback(bridge.FixedFeedback):
        pass
    feedback = Feedback(position_rad=0.)
    pan = planner(rate_mode='none', setpoint_mode='ramp', correction_gain=1., feedback=feedback,
                  max_step_rad=math.radians(5.))
    pan.update(row(bearing=math.radians(4.), capture=100.), 100.12)
    feedback.position_rad = math.radians(-20.)  # stalled far from the set point
    decision = pan.update(row(bearing=0., capture=100.12), 100.24)['position']
    assert decision['angle_rad'] == pytest.approx(math.radians(-20.)) and 'restart' in decision['clamped']


def test_driver_capture_time_dates_the_exposure_from_the_buffer_timestamp_and_never_falls_back():
    feedback = bridge.FixedFeedback(position_rad=0.)
    pan = planner(rate_mode='none', capture_time='driver', capture_lead_s=.08, feedback=feedback)
    frame = row(bearing=.1, capture=100.)
    frame['capture_driver_monotonic_s'] = 99.95
    decision = pan.update(frame, 100.1)
    assert decision['usable'] and decision['input']['exposure_estimate_s'] == pytest.approx(99.87)
    assert decision['input']['horizon_s'] == pytest.approx(100.1 - 99.87)
    missing = pan.update(row(bearing=.1, capture=100.2), 100.3)
    assert missing['reason'] == 'driver_timestamp_missing' and missing['position']['action'] == 'hold'
    host = planner(rate_mode='none', capture_lead_s=.08, feedback=feedback).update(frame, 100.1)
    assert host['input']['exposure_estimate_s'] == pytest.approx(99.92)
    with pytest.raises(ValueError):
        bridge.PanConfig(capture_time='exposure')


@pytest.mark.parametrize('offset_deg, expected_deg', [(.8, 0.), (-.8, 0.), (3., 1.5), (-3., -1.5)])
def test_correction_deadband_is_a_continuous_soft_zone_on_the_ramp_goal(offset_deg, expected_deg):
    feedback = bridge.FixedFeedback(position_rad=0.)
    pan = planner(rate_mode='none', setpoint_mode='ramp', correction_gain=1., feedback=feedback,
                  correction_deadband_rad=math.radians(1.5))
    first = pan.update(row(bearing=0., capture=100.), 100.12)['position']
    assert first['ramp']['goal_rad'] == pytest.approx(0.)
    decision = pan.update(row(bearing=math.radians(offset_deg), capture=100.12), 100.24)['position']
    assert decision['angle_rad'] == pytest.approx(0.)                      # no jump at the frame change
    assert decision['ramp']['goal_rad'] == pytest.approx(math.radians(expected_deg))
    for bad in (-.1, math.radians(6.)):
        with pytest.raises(ValueError):
            bridge.PanConfig(correction_deadband_rad=bad)


def test_still_window_holds_the_mean_of_a_resting_target_and_releases_on_motion():
    feedback = bridge.FixedFeedback(position_rad=0.)
    pan = planner(rate_mode='none', setpoint_mode='ramp', correction_gain=1., feedback=feedback,
                  still_window_s=.3, still_band_rad=math.radians(2.))
    jitter = [math.radians(.5) * (1 if i % 2 else -1) for i in range(12)]
    for i, j in enumerate(jitter):
        capture = 100. + i / 20.
        decision = pan.update(row(bearing=.1 + j, capture=capture), capture + .05)
    assert decision['target']['still'] is True
    assert decision['target']['next_frame_angle_rad'] == pytest.approx(.1, abs=math.radians(.1))
    assert decision['position']['ramp']['follow_rate'] == 0.
    moved = pan.update(row(bearing=.1 + math.radians(5.), capture=100.6), 100.65)
    assert moved['target']['still'] is False
    assert moved['target']['next_frame_angle_rad'] == pytest.approx(.1 + math.radians(5.))
    off = planner(rate_mode='none', setpoint_mode='ramp', feedback=feedback)
    assert off.update(row(bearing=.1), 100.1)['target']['still'] is False
    for bad in (dict(still_window_s=-1.), dict(still_window_s=3.), dict(still_band_rad=0.), dict(still_band_rad=1.)):
        with pytest.raises(ValueError):
            bridge.PanConfig(**bad)


@pytest.mark.parametrize('kwargs', [dict(setpoint_mode='smooth'), dict(ramp_hold_s=.01), dict(ramp_hold_s=1.),
                                    dict(ramp_refresh_s=.001), dict(ramp_refresh_s=.5)])
def test_ramp_settings_are_validated(kwargs):
    with pytest.raises(ValueError):
        bridge.PanConfig(**kwargs)


@pytest.mark.parametrize('sign', [1, -1])
def test_bearing_scale_multiplies_the_bearing_before_planning(sign):
    feedback = bridge.FixedFeedback(position_rad=.3)
    decision = planner(rate_mode='none', sign=sign, bearing_scale=.5, feedback=feedback).update(row(bearing=.2), 100.1)
    assert decision['target']['raw_angle_rad'] == pytest.approx(.3 + sign * .1)
    assert decision['input']['bearing_rad'] == pytest.approx(.2)  # the record keeps the calibrated bearing
    assert bridge.PanConfig(bearing_scale=.89).as_dict()['bearing_scale'] == pytest.approx(.89)
    for bad in (.3, 2.5, float('nan')):
        with pytest.raises(ValueError):
            bridge.PanConfig(bearing_scale=bad)


@pytest.mark.parametrize('speed, expected', [(.05, 0.), (-.05, 0.), (.4, .3), (-.4, -.3)])
def test_kalman_feed_forward_deadband_is_a_soft_threshold_and_keeps_the_angle_prediction(speed, expected):
    feedback = bridge.FixedFeedback(position_rad=0.)
    decisions = {}
    for band in (0., .1):
        pan = planner(rate_mode='kalman', kalman_feed_forward='current', kalman_ff_deadband_rad_s=band,
                      capture_lead_s=.13, feedback=feedback, max_step_rad=math.radians(40.))
        for index in range(60):
            capture = 100. + index / 8.
            decision = pan.update(row(bearing=speed * (capture - 100.) - 1.5 * speed, rate=0., capture=capture), capture + .11)
        decisions[band] = decision
    assert decisions[.1]['position']['rate_rad_s'] == pytest.approx(expected, abs=.01)
    assert decisions[.1]['target']['predicted_angle_rad'] == pytest.approx(decisions[0.]['target']['predicted_angle_rad'])


@pytest.mark.parametrize('kwargs', [dict(kalman_tau_s=0.), dict(kalman_tau_s=3.), dict(kalman_sigma_rad=-1.),
                                    dict(kalman_ff_deadband_rad_s=-.1), dict(kalman_ff_deadband_rad_s=3.),
                                    dict(kalman_sigma_rad=math.radians(6.)), dict(kalman_accel=float('nan')),
                                    dict(kalman_feed_forward='full'), dict(kalman_stop_sigma=-1.),
                                    dict(kalman_stop_sigma=11.), dict(kalman_stop_keep=1.),
                                    dict(kalman_stop_keep=-.1)])
def test_kalman_settings_are_validated(kwargs):
    with pytest.raises(ValueError):
        bridge.PanConfig(**kwargs)


def test_kalman_options_parse_from_the_shared_pan_arguments():
    import argparse
    parser = argparse.ArgumentParser()
    bridge.add_pan_arguments(parser)
    config = bridge.config_from_args(parser.parse_args(['--pan-rate-mode', 'kalman', '--pan-kalman-tau-ms', '80',
                                                        '--pan-kalman-sigma-deg', '0.5', '--pan-kalman-accel', '3']))
    assert config.rate_mode == 'kalman' and config.kalman_tau_s == pytest.approx(.08)
    assert config.kalman_sigma_rad == pytest.approx(math.radians(.5)) and config.kalman_accel == pytest.approx(3.)
    assert config.kalman_stop_sigma == 0.
    stop = bridge.config_from_args(parser.parse_args(['--pan-rate-mode', 'kalman', '--pan-kalman-stop-sigma', '2',
                                                      '--pan-kalman-stop-keep', '0.5']))
    assert stop.kalman_stop_sigma == 2. and stop.kalman_stop_keep == .5
    assert bridge.PanBridge(stop).kalman.stop_sigma == 2.
    assert stop.as_dict()['kalman_stop_sigma'] == 2.


def test_base_kalman_min_updates_withholds_the_rate_until_the_filter_has_settled():
    kf = bridge.BaseKalman(min_updates=3)
    kf.update(100., 0.)
    for index in range(1, 3):
        angle, rate, info = kf.update(100. + index / 24., .5 * index / 24.)
        assert info['updates'] == index and not kf.rate_trusted
        assert kf.predict(.2) == (angle, 0.)  # no extrapolation from an unsettled rate
    angle, rate, info = kf.update(100. + 3 / 24., .5 * 3 / 24.)
    assert kf.rate_trusted and kf.predict(.2)[0] > angle
    jumped = kf.update(100. + 4 / 24., 1.)  # innovation gate: the count starts again
    assert jumped[2]['reset'] == 'innovation_gate' and not kf.rate_trusted
    assert bridge.BaseKalman().rate_trusted  # 0 keeps the previous behaviour


def test_kalman_min_updates_keeps_a_restarted_filter_from_coasting_the_set_point():
    feedback = bridge.FixedFeedback(position_rad=0.)
    follows = {}
    for minimum in (0, 5):
        pan = planner(rate_mode='kalman', kalman_feed_forward='current', setpoint_mode='ramp', capture_lead_s=.1,
                      kalman_min_updates=minimum, feedback=feedback, max_step_rad=math.radians(40.))
        follows[minimum] = []
        for index in range(8):
            capture = 100. + index / 24.
            decision = pan.update(row(bearing=.5 * index / 24., rate=0., capture=capture), capture + .05)
            follows[minimum].append(decision['position']['ramp']['follow_rate'])
            assert decision['target']['kalman']['rate_trusted'] == (index >= minimum)
    assert follows[0][2] > .1                                       # the plain filter coasts on frame 3
    assert follows[5][:5] == [0.] * 5 and follows[5][5] == pytest.approx(follows[0][5])
    with pytest.raises(ValueError):
        bridge.PanConfig(kalman_min_updates=51)
    with pytest.raises(ValueError):
        bridge.PanConfig(kalman_min_updates=2.5)


@pytest.mark.parametrize('offset_deg, expected_deg', [(.8, .08), (-.8, -.08), (3., 1.65), (-3., -1.65)])
def test_correction_deadband_gain_still_closes_a_steady_offset_inside_the_zone(offset_deg, expected_deg):
    feedback = bridge.FixedFeedback(position_rad=0.)
    pan = planner(rate_mode='none', setpoint_mode='ramp', correction_gain=1., feedback=feedback,
                  correction_deadband_rad=math.radians(1.5), correction_deadband_gain=.1)
    pan.update(row(bearing=0., capture=100.), 100.12)
    decision = pan.update(row(bearing=math.radians(offset_deg), capture=100.12), 100.24)['position']
    assert decision['ramp']['goal_rad'] == pytest.approx(math.radians(expected_deg))
    assert pan.config.as_dict()['correction_deadband_gain'] == pytest.approx(.1)
    with pytest.raises(ValueError):
        bridge.PanConfig(correction_gain=.5, correction_deadband_gain=.6)


def test_ramp_hold_on_loss_stops_the_set_point_where_it_is_and_tells_the_board_once():
    class Sender(object):
        def __init__(self):
            self.lines = []

        def submit(self, line, ramp=None):
            self.lines.append((line, ramp))
            return True

        def snapshot(self):
            return {}
    feedback = bridge.FixedFeedback(position_rad=0.)
    plain = planner(rate_mode='none', setpoint_mode='ramp', correction_gain=1., feedback=feedback)
    plain.update(row(bearing=.1, capture=100.), 100.12)
    assert plain.update(row(status='unavailable', capture=100.1), 100.18)['position']['action'] == 'hold'
    assert plain.ramp_setpoint(101.) == pytest.approx(.1)            # the ramp still runs on to its goal
    sender = Sender()
    pan = bridge.PanBridge(bridge.PanConfig(rate_mode='none', setpoint_mode='ramp', correction_gain=1.,
                                            ramp_hold_on_loss=True, sign_explicit=True),
                           feedback=feedback, mode='serial', sender=sender)
    pan.update(row(bearing=.1, capture=100.), 100.12)
    lost = pan.update(row(status='unavailable', capture=100.1), 100.18)['position']
    assert lost['reason'] == 'hold_on_loss' and lost['cause'] == 'warming_up'
    assert lost['angle_rad'] == pytest.approx(.05) and lost['rate_rad_s'] == 0.
    assert sender.lines[-1] == (bridge.format_target(1, .05, 0.), None)  # no ramp: the sender stops refreshing
    assert pan.ramp_setpoint(101.) == pytest.approx(.05)
    again = pan.update(row(status='unavailable', capture=100.15), 100.22)['position']
    assert again['action'] == 'hold' and len(sender.lines) == 2
    resumed = pan.update(row(bearing=.1, capture=100.2), 100.3)['position']
    assert resumed['angle_rad'] == pytest.approx(.05)                  # the next ramp starts from the hold point


def test_new_pan_options_parse_from_the_shared_arguments():
    import argparse
    parser = argparse.ArgumentParser()
    bridge.add_pan_arguments(parser)
    default = bridge.config_from_args(parser.parse_args([]))
    assert (default.kalman_min_updates, default.correction_deadband_gain, default.ramp_hold_on_loss) == (0, 0., False)
    config = bridge.config_from_args(parser.parse_args(['--pan-rate-mode', 'kalman', '--pan-setpoint-mode', 'ramp',
                                                        '--pan-kalman-min-updates', '5', '--pan-correction-deadband-gain',
                                                        '0.05', '--pan-ramp-hold-on-loss']))
    assert (config.kalman_min_updates, config.correction_deadband_gain, config.ramp_hold_on_loss) == (5, .05, True)
    assert bridge.PanBridge(config).kalman.min_updates == 5
    data = config.as_dict()
    assert data['kalman_min_updates'] == 5 and data['ramp_hold_on_loss'] is True


def _motor(t):
    """A camera that keeps moving with some fast components, like the real pan's per-frame corrections.

    The second-difference roughness only sees camera motion that changes within a few frames; slow
    sweeps alone leave the lead undetermined (the estimator then keeps the fallback)."""
    return (.15 * math.sin(2.1 * t) + .03 * math.sin(9.7 * t + 1.) + .012 * math.sin(23. * t + 2.)
            + .006 * math.sin(41. * t + .5))


def _ball(t):
    return .1 * math.sin(.4 * t)


def _feed(estimator, seconds=40., lead=.11, fps=24., noise=math.radians(.15), seed=3):
    rng = np.random.RandomState(seed)
    for index in range(int(seconds * fps)):
        exposure = 100. + index / fps
        bearing = _ball(exposure) - _motor(exposure) + rng.normal(0., noise)
        reference = exposure + lead
        estimator.add(reference, bearing, [_motor(t) for t in estimator.query_times(reference)])


def test_lead_estimator_finds_the_capture_lead_from_camera_motion_and_moves_toward_it():
    kf = bridge.LeadEstimator(.085)
    _feed(kf, seconds=10.)
    assert not kf.detected and kf.lead_s == .085          # not enough evidence yet: the fallback is used
    _feed(kf, seconds=40.)
    assert kf.clear and kf.estimate_s == pytest.approx(.11, abs=.006) and kf.sharpness > 1.15
    assert kf.lead_s == pytest.approx(.11, abs=.006)       # stepped over from 85 ms, at most 10 ms per estimate
    snapshot = kf.snapshot(True)
    assert snapshot['source'] == 'detected' and snapshot['used_ms'] == pytest.approx(110., abs=6.)
    assert kf.snapshot(False)['used_ms'] == 85. and kf.snapshot(False)['source'] == 'configured'


def test_lead_estimator_keeps_the_fallback_when_the_camera_does_not_move():
    kf = bridge.LeadEstimator(.085)
    rng = np.random.RandomState(1)
    for index in range(1500):
        reference = 100. + index / 24.
        kf.add(reference, rng.normal(0., math.radians(.15)), [0.] * len(kf.leads))
    assert not kf.clear and not kf.detected and kf.lead_s == .085
    kf.add(200., 0., [float('nan')] * len(kf.leads))      # a motor gap breaks the frame triplet
    assert len(kf.recent) == 0


class _MovingFeedback(object):
    source = 'synthetic'

    def at(self, t):
        return _motor(t), (_motor(t + 1e-4) - _motor(t - 1e-4)) / 2e-4

    def positions_at(self, times):
        return [_motor(t) for t in times]

    def snapshot(self, now_s=None):
        return {'source': self.source}


@pytest.mark.parametrize('mode, expect_used', [('on', 110.), ('report', 85.)])
def test_planner_uses_the_detected_lead_only_when_detection_is_on(mode, expect_used):
    pan = planner(rate_mode='kalman', setpoint_mode='ramp', capture_lead_s=.085, lead_detect=mode,
                  feedback=_MovingFeedback(), max_horizon_s=.5, max_step_rad=math.radians(40.))
    rng = np.random.RandomState(5)
    for index in range(int(45 * 24)):
        exposure = 100. + index / 24.
        reference = exposure + .11
        bearing = _ball(exposure) - _motor(exposure) + rng.normal(0., math.radians(.15))
        decision = pan.update(row(bearing=bearing, capture=reference, timestamp=float(index), sequence=index),
                              reference + .06)
    lead = decision['lead']
    assert lead['detect'] == mode and lead['estimate_ms'] == pytest.approx(110., abs=6.)
    assert lead['used_ms'] == pytest.approx(expect_used, abs=6.)
    assert decision['input']['capture_lead_s'] * 1000. == pytest.approx(lead['used_ms'])
    assert pan.summary()['lead']['used_ms'] == pytest.approx(lead['used_ms'])
    off = planner(capture_lead_s=.085, feedback=_MovingFeedback())
    assert off.lead is None and off.update(row(), 100.1)['lead'] == {'used_ms': 85., 'source': 'configured', 'detect': 'off'}
    with pytest.raises(ValueError):
        bridge.PanConfig(lead_detect='auto')


def test_dry_run_has_no_motor_history_so_the_lead_is_never_detected():
    pan = planner(lead_detect='on', capture_lead_s=.13)
    assert pan.lead is None and pan.update(row(), 100.2)['lead']['used_ms'] == 130.


def test_ctrl_c_still_writes_the_summary_and_the_tracking_report(monkeypatch, tmp_path, capsys):
    realtime = _load('nano_realtime_ctrl_c_test', DEPLOY / 'realtime.py')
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
                return True, np.full((4, 4, 3), self.count % 250, np.uint8)  # changing pixels: not frozen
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
            if self.calls == 12:
                raise KeyboardInterrupt
            angular = {'status': 'available' if self.calls > 1 else 'unavailable', 'reason': 'warming_up',
                       'timestamp_ms': timestamp_ms, 'bearing_yaw_rad_filtered': math.radians(1.), 'yaw_rate_rad_s': 0.}
            return {'timestamp_ms': timestamp_ms, 'angular_motion': angular, 'motion': {}, 'selection_threshold': .5,
                    'selected': {'confidence': .7}, 'detector_diagnostics': {'model_observations': [{'confidence': .7}]},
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
        '--pipeline', 'fake', '--port', '0', '--records', str(records), '--gimbal', 'dry-run', '--pan-sign', '1',
        '--status-interval-s', '0.02', '--gimbal-print'])
    try:
        realtime.main()
    finally:
        cv2.setNumThreads(previous)
    out = capsys.readouterr().out
    assert 'Stopping (Ctrl+C)...' in out
    assert '] ball found 100% conf 0.70' in out and 'off-centre +1.0deg' in out                   # status line
    assert '[pan dry-run] #' in out and 'ball conf 0.70 off-centre +1.00deg' in out          # per-frame line
    summary = json.loads(records.read_text().splitlines()[-1])
    assert summary['type'] == 'summary' and summary['interrupted'] is True and summary['processed'] == 11
    report = json.loads(Path(str(records) + '.metrics.json').read_text())
    assert report['detection']['found_pct'] > 50 and report['centring']['median_deg'] == pytest.approx(1.)
    assert '=== Tracking report: live.jsonl ===' in out and 'ON TARGET' in out


def test_detected_lead_stays_within_the_trust_region_around_the_configured_lead():
    kf = bridge.LeadEstimator(.02, max_offset_s=.05)
    _feed(kf, seconds=50.)
    assert kf.estimate_s == pytest.approx(.11, abs=.006)   # reported as measured
    assert kf.lead_s == pytest.approx(.07)                  # used: at most 50 ms from the configured 20 ms
