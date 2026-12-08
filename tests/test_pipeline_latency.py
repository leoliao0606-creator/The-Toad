"""Stage latencies of a live pan run, exposure to motor (deploy/jetson_nano/pipeline_latency.py)."""
import ast
import importlib.util
import json
import math
from pathlib import Path
import random

import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / 'deploy/jetson_nano'


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


latency = _load('pipeline_latency_test', DEPLOY / 'pipeline_latency.py')
metrics = _load('pan_metrics_latency_test', DEPLOY / 'pan_metrics.py')

LEAD_S, QUEUE_S, DECODE_S, HANDOFF_S, VISION_S = .085, .018, .017, .005, .060
PLAN_S, WAIT_S, ROUND_TRIP_S = .0012, .001, .004
MOTOR_LAG_S = .030


def write_run(path, seconds=30., amplitude_deg=10., command_log=True, rate_hz=25.):
    """A serial run: frames at rate_hz, a set point following a sine, the motor following it MOTOR_LAG_S late."""
    options = {'pan_capture_lead_ms': LEAD_S * 1000., 'pan_capture_time': 'driver', 'pan_path': 'position'}
    rows, commands = [json.dumps({'type': 'metadata', 'command_options': options})], []
    for k in range(int(seconds * rate_hz)):
        driver = 100. + k / rate_hz
        arrived = driver + QUEUE_S + DECODE_S
        done = arrived + HANDOFF_S + VISION_S
        planned = done + PLAN_S
        phase = 2 * math.pi * (planned - 100.) / 2.
        angle, rate = math.radians(amplitude_deg) * math.sin(phase), math.radians(amplitude_deg) * math.pi * math.cos(phase)
        line = 'TARGET 1 {} {}'.format(format(angle, '.7g'), format(rate, '.7g'))
        decision = {'usable': True, 'submitted': True, 'command': line, 'active_path': 'position', 'position': {},
                    'input': {'capture_monotonic_s': driver, 'capture_lead_s': LEAD_S,
                              'horizon_s': planned - driver + LEAD_S},
                    'feedback': {'capture_position_rad': 0., 'now_position_rad': 0.},
                    'target': {'raw_angle_rad': angle, 'smooth_angle_rad': angle, 'smooth_rate_rad_s': rate}}
        write = planned + WAIT_S
        commands.append({'submitted': planned, 'write': write, 'ack': write + ROUND_TRIP_S, 'line': line,
                         'refresh': False})
        decision['link'] = {'line': commands[-2]['line'] if k else None, 'ack_ms': ROUND_TRIP_S * 1000.,
                            'acked_monotonic_s': commands[-2]['ack'] if k else None}
        rows.append(json.dumps({'sequence': k, 'fresh': True, 'capture_monotonic_s': arrived,
                                'capture_driver_monotonic_s': driver, 'capture_decode_ms': DECODE_S * 1000.,
                                'queue_wait_ms': HANDOFF_S * 1000., 'processing_completed_monotonic_s': done,
                                'observation_source': 'detector',
                                'timings_ms': {'preprocess': 3., 'inference_with_copies': 37., 'decode': 4.,
                                               'tracker': 3., 'total': 47.},
                                'gimbal': decision}))
    path.write_text('\n'.join(rows) + '\n')
    if command_log:
        Path(str(path) + '.commands.jsonl').write_text(''.join(json.dumps(c) + '\n' for c in commands))
    board = latency.board_setpoint(commands)
    noise = random.Random(1)
    motor = []
    t = 100.3
    while t < 100. + seconds:
        motor.append({'t': t, 'position_rad': board(t - MOTOR_LAG_S) + noise.gauss(0., math.radians(.05))})
        t += noise.uniform(.012, .028)  # POS polls are not on a fixed grid
    Path(str(path) + '.motor.jsonl').write_text(''.join(json.dumps(m) + '\n' for m in motor))
    return path


def stage(summary, key):
    return next(s for s in summary['stages'] if s['key'] == key)


def test_every_stage_and_the_total_from_a_run_with_a_command_log(tmp_path):
    summary = latency.summarize(write_run(tmp_path / 'run.jsonl'))
    expected = {'camera': LEAD_S, 'queue': QUEUE_S, 'decode': DECODE_S, 'handoff': HANDOFF_S, 'vision': VISION_S,
                'planner': PLAN_S, 'serial': WAIT_S + ROUND_TRIP_S}
    for key, seconds in expected.items():
        assert stage(summary, key)['stats']['p50'] == pytest.approx(seconds * 1000., abs=.01), key
    assert 'configured' in stage(summary, 'camera')['note']
    to_board = sum(expected.values()) * 1000.
    assert summary['to_board']['p50'] == pytest.approx(to_board, abs=.01)
    assert summary['motor']['clear'] and summary['motor_after_board_ms'] == pytest.approx(MOTOR_LAG_S * 1000., abs=2.)
    assert summary['total']['ends_at'] == 'motor'
    assert summary['total']['p50'] == pytest.approx(to_board + MOTOR_LAG_S * 1000., abs=2.)
    assert summary['capture_ms'] == pytest.approx((LEAD_S + QUEUE_S + DECODE_S) * 1000.)
    assert summary['commands'] == {'submitted': 750, 'reached_board': 750, 'estimated': 0, 'source': 'command log'}
    report = latency.format_report(summary)
    assert 'TOTAL exposure -> motor follows: 221 / 22' in report
    assert 'letterbox 3.0, inference 37.0, output decode 4.0, tracker 3.0' in report


def test_a_detected_lead_replaces_the_configured_one():
    lead = {'configured_ms': 85., 'final': {'source': 'configured', 'used_ms': 85.},
            'offline': {'clear': True, 'estimate_ms': 97.}}
    assert latency.choose_lead(lead, {}) == (97., 'detected from this run')
    lead['offline']['clear'] = False
    assert latency.choose_lead(lead, {})[0] == 85.
    assert latency.choose_lead(None, {'pan_capture_lead_ms': 130.})[0] == 130.


def test_without_a_command_log_the_board_ok_comes_from_later_link_snapshots(tmp_path):
    summary = latency.summarize(write_run(tmp_path / 'old.jsonl', command_log=False))
    assert summary['commands']['source'] == 'row link snapshots'
    assert summary['commands']['reached_board'] == 750 and summary['commands']['estimated'] == 1  # the last line
    # snapshots time from the planner (the sender's hand-over is not recorded): planner + serial is the same span
    serial = stage(summary, 'serial')['stats']['p50']
    assert serial == pytest.approx((WAIT_S + ROUND_TRIP_S) * 1000., abs=.01)
    # the host plan's set point starts at the planner, 5 ms before the board's OK: the fit sees 35 ms and the
    # motor stage removes the serial median so the total counts it once
    assert summary['motor']['lag_ms'] == pytest.approx((MOTOR_LAG_S + WAIT_S + ROUND_TRIP_S) * 1000., abs=2.)
    assert summary['motor_after_board_ms'] == pytest.approx(MOTOR_LAG_S * 1000., abs=2.)
    assert summary['total']['p50'] == pytest.approx(summary['to_board']['p50'] + MOTOR_LAG_S * 1000., abs=2.)


def test_a_still_set_point_leaves_the_motor_delay_unmeasured(tmp_path):
    summary = latency.summarize(write_run(tmp_path / 'still.jsonl', amplitude_deg=.3))
    assert not summary['motor']['clear'] and 'move the ball' in summary['motor']['reason']
    assert summary['total']['ends_at'] == 'board' and summary['motor_after_board_ms'] is None
    assert 'TOTAL exposure -> motor follows: not measured' in latency.format_report(summary)


def test_a_run_without_commands_ends_at_the_planner(tmp_path):
    path = write_run(tmp_path / 'observe.jsonl', command_log=False)
    lines = path.read_text().splitlines()
    rows = [json.loads(lines[0])] + [dict(json.loads(l), gimbal=dict(json.loads(l)['gimbal'], submitted=False))
                                     for l in lines[1:]]
    path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    summary = latency.summarize(path)
    assert summary['total']['ends_at'] == 'planner'
    assert summary['total']['p50'] == pytest.approx((LEAD_S + QUEUE_S + DECODE_S + HANDOFF_S + VISION_S + PLAN_S) * 1000.)


def test_command_line_compares_runs_and_pan_metrics_reports_the_latency(tmp_path, capsys):
    paths = [write_run(tmp_path / 'a.jsonl'), write_run(tmp_path / 'b.jsonl', amplitude_deg=.3)]
    latency.main([str(p) for p in paths] + [str(paths[0]) + '.motor.jsonl', '--json', str(tmp_path / 'all.json')])
    table = capsys.readouterr().out
    assert 'a.jsonl' in table and 'b.jsonl' in table and 'ALL (2 runs)' in table
    assert len(json.loads((tmp_path / 'all.json').read_text())) == 2
    summary = metrics.main([str(paths[0])])[0]
    out = capsys.readouterr().out
    assert summary['latency']['total']['ends_at'] == 'motor' and 'TOTAL exposure -> motor follows' in out
    metrics.main([str(p) for p in paths] + [str(paths[0]) + '.commands.jsonl'])  # sidecars are skipped
    compare = capsys.readouterr().out
    assert 'e2e' in compare and '>191' in compare


def test_pan_metrics_report_survives_records_without_timing_fields(tmp_path):
    path = tmp_path / 'bare.jsonl'
    path.write_text(json.dumps({'type': 'metadata', 'command_options': {}}) + '\n' +
                    ''.join(json.dumps({'sequence': i, 'capture_monotonic_s': 10. + i / 20., 'fresh': True}) + '\n'
                            for i in range(20)))
    summary = latency.summarize(path)
    assert summary['total'] is None and latency.format_report(summary).startswith('Latency')


def test_pipeline_latency_keeps_python36_syntax():
    ast.parse((DEPLOY / 'pipeline_latency.py').read_text(), feature_version=(3, 6))


def test_smooth_mode_lines_are_matched_to_the_latest_frame_handed_over_before_them():
    """setpoint_mode smooth sends a freshly sampled line, so the text differs from the frame's command."""
    frames = [{'processing_completed_monotonic_s': t, 'gimbal': {'submitted': True, 'command': 'TARGET 1 {} 0'.format(i)}}
              for i, t in enumerate((10.000, 10.020, 10.035, 10.200))]
    commands = [{'submitted': 10.001, 'write': 10.003, 'ack': 10.010, 'line': 'TARGET 1 0.5 0.1', 'refresh': False},
                {'submitted': 10.036, 'write': 10.041, 'ack': 10.049, 'line': 'TARGET 1 0.6 0.1', 'refresh': False},
                {'submitted': None, 'write': 10.061, 'ack': 10.069, 'line': 'TARGET 1 0.7 0.1', 'refresh': True}]
    matched = latency._match_commands(frames, commands)
    assert matched[0] == (10.001, 10.003, 10.010, 'log')
    assert matched[2] == (10.036, 10.041, 10.049, 'log')  # frame 1 was overtaken by frame 2 before the send
    assert 1 not in matched and 3 not in matched           # frame 3: nothing handed over after it
