"""Live status line and post-run tracking report of the pan loop (deploy/jetson_nano/pan_metrics.py)."""
import ast
import importlib.util
import json
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


metrics = _load('pan_metrics_test', DEPLOY / 'pan_metrics.py')
bridge = metrics.bridge


def frame(t, offset_deg=None, confidence=.8, best=None, rate_deg_s=0., motor_deg=0., reason=None, fresh=True):
    """A realtime row with a planner decision as pan_metrics reads it."""
    usable = offset_deg is not None
    decision = {'usable': usable, 'reason': 'tracking' if usable else reason or 'no_selected_observation',
                'active_path': 'position', 'motor': {'position_rad': math.radians(motor_deg)},
                'ball': {'confidence': confidence if usable else None,
                         'best_score': confidence if best is None else best, 'threshold': .5},
                'lead': {'used_ms': 85., 'source': 'configured', 'detect': 'on', 'progress': .4},
                'position': {'reason': 'tracking' if usable else 'hold', 'clamped': []}}
    if usable:
        offset = math.radians(offset_deg)
        decision['ball']['offset_rad'] = offset
        decision['input'] = {'capture_monotonic_s': t, 'bearing_rad': offset}
        decision['feedback'] = {'now_position_rad': math.radians(motor_deg), 'capture_position_rad': math.radians(motor_deg)}
        decision['target'] = {'raw_angle_rad': math.radians(motor_deg) + offset,
                              'smooth_angle_rad': math.radians(motor_deg) + offset,
                              'smooth_rate_rad_s': math.radians(rate_deg_s), 'kalman': {'reset': None}}
        decision['position'].update(angle_rad=math.radians(motor_deg))
    return {'sequence': int(t * 100), 'capture_monotonic_s': t, 'fresh': fresh, 'result_rate_hz': 20.,
            'host_frame_age_ms': 40., 'gimbal': decision}


def run(rows, motor=None):
    collected = metrics.RunMetrics(metadata={'command_options': {'pan_capture_lead_ms': 85., 'threshold': .5}},
                                   name='test')
    for r in rows:
        collected.add(metrics.frame_sample(r))
    return collected.summary(motor)


def test_on_target_counts_lost_frames_against_the_run_and_splits_still_and_moving():
    rows = [frame(10. + i / 20., offset_deg=.5) for i in range(40)]                  # 2 s centred, still
    rows += [frame(12. + i / 20., offset_deg=4., rate_deg_s=40.) for i in range(20)]   # 1 s trailing a moving ball
    rows += [frame(13. + i / 20., best=.3) for i in range(20)]                         # 1 s lost (score 0.3 < 0.5)
    summary = run(rows)
    assert summary['on_target_pct'] == pytest.approx(50.)
    assert summary['detection']['found_pct'] == pytest.approx(75.)
    assert summary['detection']['losses'] == 1 and summary['detection']['longest_loss_s'] == pytest.approx(1., abs=.06)
    assert summary['detection']['reasons_pct'] == {'no_selected_observation': pytest.approx(25.)}
    assert summary['still']['median_deg'] == pytest.approx(.5) and summary['moving']['median_deg'] == pytest.approx(4.)
    assert summary['moving']['median_trailing_deg'] == pytest.approx(4.)
    assert summary['moving']['median_lag_ms'] == pytest.approx(100.)                 # 4 deg behind at 40 deg/s
    assert summary['centring']['within_2_pct'] == pytest.approx(40. / 60. * 100.)
    report = metrics.format_report(summary)
    assert 'ON TARGET (ball found and within 2deg of centre): 50% of the time' in report
    assert 'about 100 ms behind' in report and 'no_selected_observation 25%' in report


def test_recentring_times_the_return_and_leaves_out_episodes_cut_short_by_a_lost_ball():
    rows = [frame(10. + i / 20., offset_deg=5. if i < 10 else .4) for i in range(30)]   # back within 1 deg after 0.5 s
    rows += [frame(11.5 + i / 20., offset_deg=6.) for i in range(5)]                    # off again, then lost
    rows += [frame(13.5 + i / 20., offset_deg=.3) for i in range(10)]
    recentring = run(rows)['recentring']
    assert recentring['count'] == 1 and recentring['median_s'] == pytest.approx(.5)
    assert recentring['interrupted_by_loss'] == 1 and recentring['unresolved'] == 0


def test_motor_reversals_use_hysteresis_and_only_count_while_the_ball_is_still():
    assert metrics.count_reversals([0., .1, .2, .1, 0., .1, .2], .15) == 2
    assert metrics.count_reversals([0., .05, 0., .05, 0.], .15) == 0                  # encoder-step jitter is not a reversal
    rows = [frame(10. + i / 20., offset_deg=.2) for i in range(40)]
    motor = [(10. + i / 50., math.radians(.3 if (i // 10) % 2 else 0.)) for i in range(100)]
    steadiness = run(rows, motor)['steadiness']
    # 9 level changes in the 1.95 s still stretch: the first sets the direction, the other 8 reverse it.
    assert steadiness['reversals_per_s'] == pytest.approx(8 / 1.95, rel=.01)
    assert steadiness['spread_deg'] == pytest.approx(.15, abs=.01)


def test_live_status_prints_once_per_interval_with_the_ball_error_and_lead():
    status = metrics.LiveStatus(1.)
    lines = [status.add(metrics.frame_sample(frame(10. + i / 20., offset_deg=1.5, motor_deg=-3.)), 10. + i / 20.)
             for i in range(21)]
    printed = [line for line in lines if line]
    assert len(printed) == 1
    line = printed[0]
    assert line.startswith('[   1.0s] ball found 100% conf 0.80 | off-centre +1.5deg (rms 1.5deg)')
    assert 'motor -3.0deg error +1.5deg' in line and 'lead 85ms configured (detecting 40%)' in line
    assert '20.0 frames/s, age 40ms' in line
    lost = [status.add(metrics.frame_sample(frame(11.05 + i / 20., best=.31, motor_deg=-3.)), 11.05 + i / 20.)
            for i in range(21)]
    assert [line for line in lost if line][0].split('] ')[1].startswith(
        'ball LOST (best 0.31 < 0.50, no_selected_observation) | motor -3.0deg')


def test_lead_text_says_whether_the_detected_lead_is_used():
    assert metrics._lead_text({'used_ms': 104., 'source': 'detected', 'detect': 'on'}) == 'lead 104ms detected'
    assert metrics._lead_text({'used_ms': 85., 'source': 'configured', 'detect': 'report', 'clear': True,
                               'estimate_ms': 104.}) == 'lead 85ms configured (detected 104ms, not applied)'
    assert metrics._lead_text({'used_ms': 85., 'source': 'configured', 'detect': 'off'}) == 'lead 85ms configured'


def test_command_line_reports_one_run_and_compares_several(tmp_path, capsys):
    paths = []
    for name, offset in (('a.jsonl', .5), ('b.jsonl', 3.)):
        path = tmp_path / name
        options = {'pan_capture_lead_ms': 85., 'pan_correction_gain': .5 if offset < 1 else .7}
        lines = [json.dumps({'type': 'metadata', 'command_options': options})]
        lines += [json.dumps(frame(10. + i / 20., offset_deg=offset)) for i in range(40)]
        lines.append('{"truncated')                                                   # a line cut by Ctrl+C
        path.write_text('\n'.join(lines) + '\n')
        paths.append(path)
    single = metrics.main([str(paths[0]), '--save'])
    out = capsys.readouterr().out
    assert '=== Tracking report: a.jsonl ===' in out and 'ON TARGET' in out
    assert json.loads(Path(str(paths[0]) + '.metrics.json').read_text())['on_target_pct'] == pytest.approx(100.)
    assert single[0]['settings']['pan_correction_gain'] == .5
    metrics.main([str(p) for p in paths] + [str(paths[0])])                         # duplicates are dropped
    table = capsys.readouterr().out
    assert table.count('a.jsonl') == 2 and 'Settings that differ:' in table and 'correction_gain=0.7' in table


def test_pan_metrics_keeps_python36_syntax():
    ast.parse((DEPLOY / 'pan_metrics.py').read_text(), feature_version=(3, 6))


def test_tracker_frames_count_as_found_but_not_as_detector_scores():
    rows = []
    for i in range(40):
        row = frame(10. + i / 40., offset_deg=.3, confidence=.9 if i % 10 == 0 else .82)
        if i % 10:                                  # 9 of 10 frames come from the tracker between detections
            row['observation_source'] = 'tracker'
            row['gimbal']['ball'].update(best_score=None)
        else:
            row['observation_source'] = 'detector'
        rows.append(row)
    summary = run(rows)
    detection = summary['detection']
    assert detection['found_pct'] == pytest.approx(100.) and detection['tracker_frames_pct'] == pytest.approx(90.)
    assert detection['median_confidence'] == pytest.approx(.9)      # the copied 0.82 is not counted 36 times
    assert detection['median_best_score'] == pytest.approx(.9)
    assert '90% of frames came from the tracker' in metrics.format_report(summary)


def test_frozen_or_stale_frames_do_not_count_toward_detection_scores():
    rows = [frame(10. + i / 20., offset_deg=.3, confidence=.7) for i in range(20)]
    rows += [frame(11. + i / 20., best=1.4e-5, fresh=False, reason='stale_frame') for i in range(20)]  # frozen card
    detection = run(rows)['detection']
    assert detection['median_best_score'] == pytest.approx(.7) and detection['below_threshold_pct'] == 0.
