"""Smooth set-point generator (gimbal_bridge.SmoothSetpoint, setpoint_mode smooth) and its serial refresh."""
import ast
import importlib.util
import json
import math
from pathlib import Path
import random
import threading
import time

import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bridge = _load('gimbal_bridge_smooth_test', DEPLOY / 'gimbal_bridge.py')
link = _load('gimbal_link_smooth_test', DEPLOY / 'gimbal_link.py')
RAD = math.radians(1.)
DEG = math.degrees(1.)


def generator(response=.18, lead=1., play=0., relax=0., max_rate=90., limit=85.):
    gen = bridge.SmoothSetpoint(1, response, lead, play * RAD, relax, max_rate * RAD, limit * RAD, 120 * RAD, .02)
    gen.restart(0., 0.)
    return gen


def run(gen, reference, seconds=3., dt=.005, update_every=.02):
    """Drive gen with reference(t) (deg; refreshed every update_every as a still reference) and sample it."""
    out, next_update, t = [], 0., 0.
    while t <= seconds:
        if t >= next_update:
            gen.set_reference(t, reference(t) * RAD, 0., t + 10.)
            next_update += update_every
        angle, rate, accel = gen.sample(t)
        out.append((t, angle * DEG, rate * DEG, accel * DEG))
        t += dt
    return out


def peaks(values, floor=1e-3):
    v = [abs(x) for x in values]
    return sum(1 for i in range(1, len(v) - 1) if v[i] > v[i - 1] and v[i] >= v[i + 1] and v[i] > floor)


def test_smooth_files_keep_python36_syntax():
    for name in ('gimbal_bridge.py', 'gimbal_link.py', 'pan_smoothness.py', 'pan_sim.py', 'gain_sweep.py', 'pan_metrics.py'):
        ast.parse((DEPLOY / name).read_text(), feature_version=(3, 6))


@pytest.mark.parametrize('lead', [0., .5, 1.])
@pytest.mark.parametrize('step', [2., 12., 40.])
def test_a_step_gives_one_velocity_hump_no_overshoot_and_bounded_acceleration(lead, step):
    out = run(generator(lead=lead), lambda t: step if t >= .1 else 0.)
    angles, rates, accels = [o[1] for o in out], [o[2] for o in out], [o[3] for o in out]
    assert max(angles) <= step + 1e-6 and angles[-1] == pytest.approx(step, abs=.05)
    assert all(b >= a - 1e-9 for a, b in zip(angles, angles[1:]))  # monotone: never back
    assert peaks(rates) == 1 and min(rates) >= -1e-6
    assert max(rates) <= 90. + 1e-6
    w = (3. - lead) / .18
    assert max(abs(a) for a in accels) <= 90. * w * .37 + 1.  # only the reference speed is limited
    # velocity is continuous: no jump between 5 ms samples bigger than the acceleration bound allows
    assert max(abs(b - a) for a, b in zip(rates, rates[1:])) <= 90. * w * .37 * .005 + .5


@pytest.mark.parametrize('lead', [0., 1.])
def test_the_mean_delay_behind_a_moving_reference_is_the_response_time(lead):
    speed = 20.
    # refreshed every 2 ms, so the staircase of still references is close to the ramp itself
    out = run(generator(response=.15, lead=lead), lambda t: speed * t, seconds=2., update_every=.002)
    t, angle, rate, _ = out[-1]
    assert rate == pytest.approx(speed, rel=.01)
    assert (speed * t - angle) / speed == pytest.approx(.15, abs=.01)


def test_a_bell_shaped_reference_speed_keeps_one_hump_and_a_monotone_path():
    def reference(t):  # minimum-jerk move of 15 deg in 0.5 s, the reference refreshed every frame
        x = min(1., max(0., (t - .2) / .5))
        return 15. * (10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5)
    out = run(generator(), reference)
    assert peaks([o[2] for o in out]) == 1
    assert all(b[1] >= a[1] - 1e-9 for a, b in zip(out, out[1:]))


def test_the_speed_limit_turns_a_big_jump_into_a_ramp():
    out = run(generator(max_rate=30.), lambda t: 30., seconds=2.5)
    assert max(o[2] for o in out) == pytest.approx(30., abs=1.)
    assert peaks([o[2] for o in out]) == 1  # a plateau, still one hump


def test_play_absorbs_small_reversals_and_relax_centres_slowly():
    gen = generator(play=.5, relax=1.)
    wiggle = lambda t: 5. + .4 * math.sin(2 * math.pi * 3. * t) if t > .5 else 5.  # noqa: E731
    out = run(gen, lambda t: 5. if t < .2 else wiggle(t), seconds=4.)
    late = [o for o in out if o[0] > 1.5]
    rates = [o[2] for o in late]
    assert max(abs(r) for r in rates) < 1.  # creeping, never chasing the 3 Hz wiggle
    assert late[-1][1] == pytest.approx(5., abs=.25)
    still = run(generator(play=.5, relax=0.), lambda t: 5.)
    assert still[-1][1] == pytest.approx(4.5, abs=.01)  # without relax it stops one play short


def test_a_reversal_bigger_than_twice_the_play_still_follows():
    out = run(generator(play=.5), lambda t: 10. if t < 1. else 7., seconds=2.5)
    assert out[-1][1] == pytest.approx(7.5, abs=.05)


def test_freeze_eases_to_a_stop_where_the_reference_was():
    gen = generator()
    gen.set_reference(0., 0., 30. * RAD, 10.)  # a moving reference
    rates = []
    t = 0.
    while t < 1.:
        if abs(t - .3) < 1e-9:
            gen.freeze(.3)
        rates.append(gen.sample(t)[1] * DEG)
        t = round(t + .005, 6)
    frozen = gen.reference_at(.3)
    assert gen.reference_at(.9) == frozen
    after = rates[60:]
    assert all(r >= -1e-6 for r in after)  # it slows down without going back
    assert gen.sample(2.)[0] == pytest.approx(frozen, abs=1e-3)


def test_reference_keeps_the_rate_for_the_steady_time_then_slows_and_holds_after_hold_until():
    gen = generator()  # steady 50 ms, decay 120 ms
    gen.set_reference(10., .1, 1., 10.3)
    assert gen.reference_at(10.) == pytest.approx(.1)
    assert gen.reference_at(10.04) == pytest.approx(.14)  # a late frame: still at full speed
    assert gen.reference_at(10.2) == pytest.approx(.1 + .05 + .12 * (1 - math.exp(-.15 / .12)))
    assert gen.reference_at(11.) == gen.reference_at(10.3)
    assert gen.reference_at(11.) - .1 < 1. * (.05 + .12)  # a stalled vision loop moves it a bounded distance


def test_idle_once_arrived_and_the_line_then_carries_rate_zero():
    gen = generator()
    gen.set_reference(0., 2. * RAD, 0., .1)
    line, idle = gen.line(.05)
    assert not idle and float(line.split()[3]) > 0
    line, idle = gen.line(5.)
    assert idle and line.split()[3] == '0'
    assert float(line.split()[2]) == pytest.approx(2. * RAD, abs=1e-4)


def test_soft_limit_clamps_the_set_point():
    out = run(generator(limit=10.), lambda t: 30., seconds=2.)
    assert max(o[1] for o in out) <= 10. + 1e-6


def test_concurrent_sampling_is_safe():
    gen = generator()
    errors = []

    def sender():
        try:
            for i in range(2000):
                gen.line(i * .001)
        except Exception as error:  # pragma: no cover - the failure is the assertion below
            errors.append(error)
    thread = threading.Thread(target=sender)
    thread.start()
    for i in range(500):
        gen.set_reference(i * .004, (i % 50) * RAD * .1, 0., i * .004 + .25)
        gen.sample(i * .004)
    thread.join()
    assert not errors


# --- planner integration -------------------------------------------------------------------------------

def row(bearing, capture, sequence=1, status='available'):
    return {'sequence': sequence, 'timestamp_ms': sequence * 10., 'capture_monotonic_s': capture, 'fresh': True,
            'angular_motion': {'status': status, 'reason': 'observed_filtered_motion' if status == 'available' else 'no',
                               'timestamp_ms': sequence * 10., 'bearing_yaw_rad_filtered': bearing,
                               'yaw_rate_rad_s': 0., 'calibration_quality': 'photo_estimate'}}


def smooth_config(**kw):
    base = dict(setpoint_mode='smooth', rate_mode='kalman', capture_lead_s=.085, smooth_play_rad=0., smooth_relax_s=0.)
    base.update(kw)
    return bridge.PanConfig(**base)


def test_smooth_mode_records_its_state_and_ignores_the_bearing_deadband():
    planner = bridge.PanBridge(smooth_config(deadband_rad=math.radians(1.)))
    first = planner.update(row(math.radians(.5), 100.), 100.05)
    position = first['position']
    assert position['action'] == 'send' and position['command'].startswith('TARGET 1 ')
    assert position['smooth']['reference_rad'] == pytest.approx(math.radians(.5), abs=1e-6)  # not deadbanded
    assert position['response_s'] == pytest.approx(.17)
    later = planner.update(row(math.radians(.5), 100.5, 2), 100.55)
    assert 0 < later['position']['angle_rad'] < math.radians(.5)  # on its way, not jumped
    assert later['position']['rate_rad_s'] > 0


def test_smooth_mode_needs_kalman_and_the_position_path():
    with pytest.raises(ValueError):
        bridge.PanConfig(setpoint_mode='smooth', rate_mode='full')
    with pytest.raises(ValueError):
        bridge.PanConfig(setpoint_mode='smooth', rate_mode='kalman', path='velocity')


@pytest.mark.parametrize('kw', [dict(smooth_response_s=.01), dict(smooth_response_s=2.), dict(smooth_lead=1.5),
                                dict(smooth_play_rad=math.radians(5.)), dict(smooth_relax_s=.05),
                                dict(smooth_max_rate_rad_s=0.), dict(smooth_rate_fade=-1), dict(smooth_rate_fade=1.5),
                                dict(smooth_predict=1.2), dict(smooth_refresh_s=.2), dict(smooth_loss_coast_s=1.),
                                dict(smooth_steady_s=.5),
                                dict(smooth_schedule=(.01,))])
def test_smooth_settings_are_validated(kw):
    with pytest.raises(ValueError):
        smooth_config(**kw)


def test_response_schedule_needs_smooth_mode():
    with pytest.raises(ValueError):
        bridge.PanConfig(setpoint_mode='ramp', rate_mode='kalman', smooth_schedule=(.15,))


def test_the_smooth_speed_limit_never_exceeds_the_rate_limit():
    config = smooth_config(max_rate_rad_s=math.radians(60.))
    assert config.smooth_max_rate_rad_s == pytest.approx(math.radians(60.))


def test_rate_trust_is_zero_until_min_updates_then_fades_in_linearly():
    planner = bridge.PanBridge(smooth_config(kalman_min_updates=3, smooth_rate_fade=4))
    trust = []
    for k in range(10):
        planner.kalman.updates = k
        trust.append(planner.rate_trust())
    assert trust == pytest.approx([0., 0., 0., .25, .5, .75, 1., 1., 1., 1.])
    planner = bridge.PanBridge(smooth_config(smooth_rate_fade=0))
    assert planner.rate_trust() == 1.


def test_a_lost_target_coasts_briefly_then_eases_to_a_stop():
    planner = bridge.PanBridge(smooth_config(ramp_hold_on_loss=True, smooth_loss_coast_s=.1))
    t = 100.
    for k in range(30):  # the ball moves at 20 deg/s
        planner.update(row(math.radians(20. * k * .02), t, k), t + .05)
        t += .02
    lost = planner.update(row(0., t, 99, status='unavailable'), t + .05)
    assert lost['position']['reason'] == 'hold_on_loss' and lost['position']['action'] == 'send'
    assert planner.smooth.frozen_s == pytest.approx(t - .02 + .05 + .1)  # last usable frame + coast
    rates = [planner.smooth.sample(t + .05 + .01 * i)[1] for i in range(200)]
    assert rates[-1] == pytest.approx(0., abs=1e-3) and min(rates) >= -1e-6


def test_a_stale_frame_does_not_freeze():
    planner = bridge.PanBridge(smooth_config(ramp_hold_on_loss=True))
    planner.update(row(.01, 100.), 100.05)
    stale = dict(row(.01, 100.02, 2), fresh=False)
    decision = planner.update(stale, 100.07)
    assert decision['position']['reason'] == 'coast' and planner.smooth.frozen_s is None


def test_smooth_restarts_from_the_motor_when_the_motor_did_not_follow():
    feedback = bridge.FixedFeedback(position_rad=math.radians(30.))
    planner = bridge.PanBridge(smooth_config(max_step_rad=math.radians(10.)), feedback=feedback)
    first = planner.update(row(0., 100.), 100.05)
    assert first['position']['angle_rad'] == pytest.approx(math.radians(30.))  # starts where the motor is
    planner.smooth.restart(100.05, 0.)  # pretend the set point ran away from the motor
    second = planner.update(row(0., 100.02, 2), 100.07)
    assert 'restart' in second['position']['clamped']
    assert second['position']['angle_rad'] == pytest.approx(math.radians(30.), abs=1e-3)


def test_response_schedule_steps_and_is_recorded(capsys):
    planner = bridge.PanBridge(smooth_config(smooth_schedule=(.2, .12), gain_step_s=10.))
    a = planner.update(row(0., 100.), 100.05)
    b = planner.update(row(0., 111., 2), 111.05)
    assert (a['position']['sweep_value'], a['position']['gain_step']) == (.2, 0)
    assert (b['position']['sweep_value'], b['position']['gain_step']) == (.12, 1)
    assert planner.smooth.response_s == .12
    assert 'smooth response 120 ms' in capsys.readouterr().out


def test_smooth_arguments_parse_and_reach_the_metadata():
    import argparse
    parser = argparse.ArgumentParser()
    bridge.add_pan_arguments(parser)
    args = parser.parse_args(['--pan-rate-mode', 'kalman', '--pan-setpoint-mode', 'smooth', '--pan-smooth-response-ms', '120',
                              '--pan-smooth-lead', '0.5', '--pan-smooth-play-deg', '0.3', '--pan-smooth-relax-ms', '0',
                              '--pan-smooth-max-rate-deg-s', '60', '--pan-smooth-rate-fade', '4', '--pan-smooth-predict', '0.5',
                              '--pan-smooth-refresh-ms', '25', '--pan-smooth-loss-coast-ms', '50', '--pan-smooth-steady-ms', '30',
                              '--pan-smooth-response-schedule', '200,150'])
    c = bridge.config_from_args(args)
    assert (c.smooth_response_s, c.smooth_lead, c.smooth_relax_s, c.smooth_rate_fade, c.smooth_predict) == (.12, .5, 0., 4, .5)
    assert c.smooth_play_rad == pytest.approx(math.radians(.3)) and c.smooth_max_rate_rad_s == pytest.approx(math.radians(60))
    assert c.smooth_refresh_s == pytest.approx(.025) and c.smooth_loss_coast_s == pytest.approx(.05)
    assert c.smooth_steady_s == pytest.approx(.03)
    assert c.smooth_schedule == pytest.approx((.2, .15))
    meta = c.as_dict()
    assert meta['setpoint_mode'] == 'smooth' and meta['smooth_schedule'] == pytest.approx([.2, .15])
    json.dumps(meta)


# --- serial sender ---------------------------------------------------------------------------------------

class RecordingDriver(object):
    def __init__(self):
        self.sent = []

    def command(self, line):
        self.sent.append((time.monotonic(), line))


def wait_until(predicate, timeout=3.):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(.005)
    return False


def test_sender_samples_the_generator_every_period_and_frames_do_not_send_early(tmp_path):
    driver = RecordingDriver()
    log = tmp_path / 'run.jsonl.commands.jsonl'
    sender = link.CommandSender(driver, log_path=str(log))
    gen = bridge.SmoothSetpoint(1, .18, 1., 0., 0., math.radians(90.), math.radians(85.), math.radians(120.), .02)
    t0 = time.monotonic()
    gen.restart(t0, 0.)
    gen.set_reference(t0, math.radians(5.), 0., t0 + 10.)
    sender.start()
    try:
        assert sender.submit('TARGET 1 0 0', gen)
        stop = time.monotonic() + .3
        while time.monotonic() < stop:  # frames every 5 ms: far more often than the 20 ms refresh
            sender.submit('TARGET 1 0 0', gen)
            time.sleep(.005)
    finally:
        sender.close()
    times = [t for t, _ in driver.sent]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert len(driver.sent) <= .3 / .02 + 4  # about one line per refresh, not one per frame
    assert min(gaps) >= .015
    angles = [float(line.split()[2]) for _, line in driver.sent]
    assert all(b >= a for a, b in zip(angles, angles[1:])) and angles[-1] > angles[0]
    entries = [json.loads(line) for line in log.read_text().splitlines()]
    assert entries[0]['submitted'] is not None and not entries[0]['refresh']
    assert any(e['submitted'] is not None for e in entries[1:])  # later frames ride on the next refresh


def test_sender_stops_refreshing_an_idle_generator_and_wakes_on_the_next_frame():
    driver = RecordingDriver()
    sender = link.CommandSender(driver)
    gen = bridge.SmoothSetpoint(1, .05, 1., 0., 0., math.radians(90.), math.radians(85.), math.radians(120.), .01)
    t0 = time.monotonic()
    gen.restart(t0, 0.)
    gen.set_reference(t0, math.radians(1.), 0., t0 + .05)
    sender.start()
    try:
        sender.submit('TARGET 1 0 0', gen)
        assert wait_until(lambda: driver.sent and driver.sent[-1][1].endswith(' 0') and len(driver.sent) > 3)
        count = len(driver.sent)
        time.sleep(.1)
        assert len(driver.sent) == count  # idle: nothing more
        gen.set_reference(time.monotonic(), math.radians(3.), 0., time.monotonic() + 1.)
        sender.submit('TARGET 1 0 0', gen)
        assert wait_until(lambda: len(driver.sent) > count + 2)
    finally:
        sender.close()


def test_noisy_frames_through_the_planner_still_give_one_hump():
    """Open loop: a ball doing one min-jerk move, measured with noise at irregular frame times, sampled as the
    sender would every 10 ms."""
    sm = _load('pan_smoothness_smooth_test', DEPLOY / 'pan_smoothness.py')
    config = smooth_config(kalman_sigma_rad=math.radians(.4), kalman_accel=5., smooth_play_rad=math.radians(.5),
                           smooth_relax_s=1.)
    planner = bridge.PanBridge(config)

    def ball(t):
        x = min(1., max(0., (t - 1.) / .6))
        return 15. * (10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5)
    rng = random.Random(4)
    frames, t, k = [], .2, 0
    while t < 4.:  # exposure t, read 85 ms later, planned 40 ms after that
        frames.append((t + .125, row(math.radians(ball(t) + rng.gauss(0., .1)), t + .085, k)))
        k += 1
        t += rng.choice((1 / 60., 2 / 60.))
    i, rates, times = 0, [], []
    for step in range(400):
        now = .3 + .01 * step
        while i < len(frames) and frames[i][0] <= now:
            planner.update(frames[i][1], frames[i][0])
            i += 1
        if planner.smooth.active:
            times.append(now)
            rates.append(planner.smooth.sample(now)[1] * DEG)
    result = sm.analyse(times, rates)
    assert result['moves'] == 1 and result['unimodal_pct'] == 100.


def test_live_loop_records_smooth_decisions_and_reports_without_errors(monkeypatch, tmp_path, capsys):
    """realtime.py end to end in dry-run with setpoint_mode smooth: every row and the summary serialise."""
    import sys
    import numpy as np
    cv2 = pytest.importorskip('cv2')
    realtime = _load('nano_realtime_smooth_test', DEPLOY / 'realtime.py')

    class Capture:
        def __init__(self, *args):
            self.count, self.lock = 0, threading.Lock()

        def isOpened(self):
            return True

        def read(self):
            time.sleep(.01)
            with self.lock:
                self.count += 1
                return (True, np.zeros((4, 4, 3), np.uint8)) if self.count <= 12 else (False, None)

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
                       'timestamp_ms': timestamp_ms, 'bearing_yaw_rad_filtered': .05 + .01 * self.calls,
                       'yaw_rate_rad_s': .1}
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
        '--pipeline', 'fake', '--port', '0', '--records', str(records), '--gimbal', 'dry-run', '--pan-sign', '1',
        '--pan-rate-mode', 'kalman', '--pan-setpoint-mode', 'smooth', '--pan-smooth-response-ms', '150'])
    try:
        realtime.main()
    finally:
        cv2.setNumThreads(previous)
    lines = [json.loads(line) for line in records.read_text().splitlines()]
    metadata, frames = lines[0], lines[1:-1]
    config = metadata['gimbal']['config']
    assert config['setpoint_mode'] == 'smooth' and config['smooth_response_s'] == pytest.approx(.15)
    planned = [f['gimbal']['position'] for f in frames if f['gimbal']['usable']]
    assert planned and all(p['command'].startswith('TARGET 1 ') and 'smooth' in p for p in planned)
    angles = [p['angle_rad'] for p in planned]
    assert all(b >= a - 1e-9 for a, b in zip(angles, angles[1:]))  # a ball moving one way: no step back
    assert 'Traceback' not in capsys.readouterr().out


def test_a_new_frame_after_a_long_stall_never_drags_the_set_point_backwards():
    """The sender went idle and no frames came for 5 s: the next frame's reference is used only forward."""
    gen = generator()
    gen.set_reference(0., 10. * RAD, 0., .25)
    assert gen.sample(3.)[0] == pytest.approx(10. * RAD, abs=1e-4)  # arrived, then nothing for 5 s
    gen.set_reference(8., 12. * RAD, 40. * RAD, 8.25)  # a moving ball, seen again
    angles = [gen.sample(8. + .005 * i)[0] * DEG for i in range(200)]
    assert min(angles) >= 10. - 1e-6  # no excursion from extrapolating 40 deg/s back over the stall
    assert all(b >= a - 1e-9 for a, b in zip(angles, angles[1:]))
    assert gen.reference_at(7.) == pytest.approx(12. * RAD)  # before its frame a reference stays put


def test_a_long_pause_is_caught_up_quickly():
    gen = generator()
    gen.set_reference(0., 5. * RAD, 0., .25)
    started = time.monotonic()
    angle = gen.sample(3600.)[0]
    assert time.monotonic() - started < .5 and angle == pytest.approx(5. * RAD, abs=1e-6)
