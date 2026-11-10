"""realtime.py --backend desktop: laptop processor contract, nano_desktop aliasing and CLI rules."""
import importlib.util
from pathlib import Path
import sys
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


desktop = _load('desktop_processor_test', DEPLOY / 'desktop_processor.py')


class FakeTracker(object):
    resets = 0

    def reset(self):
        FakeTracker.resets += 1


class FakeBackend(object):
    """Reports one ball at a fixed model-frame box, like YOLOBackend.process."""

    def __init__(self, config):
        from toad_vision.types import BackendResult, Detection
        self.config, self.device = config, config['device']
        self.Result, self.Detection = BackendResult, Detection
        self.model = types.SimpleNamespace(predictor=types.SimpleNamespace(trackers=[FakeTracker()]),
                                           predict=lambda *a, **k: None)
        self.metadata = {'backend': 'fake_yolo'}
        self.frames = []

    def process(self, frame, timestamp_ms):
        self.frames.append(frame.shape)
        return self.Result([self.Detection((100., 50., 140., 90.), .8, 'sports ball', 7)])

    def close(self):
        pass


def test_desktop_processor_matches_the_nano_row_contract_in_source_pixels():
    processor = desktop.DesktopProcessor(threshold=.5, backend_factory=FakeBackend)
    assert processor.width == 960 and Path(processor.config['model']).is_absolute()
    frame = np.zeros((1080, 1920, 3), np.uint8)
    row, image = processor.process(frame, 0.)
    assert processor.backend.frames == [(540, 960, 3)] and image.shape == (540, 960, 3)
    selected = row['selected']
    assert selected['bbox'] == pytest.approx([200., 100., 280., 180.])  # model px x2 back to 1920x1080
    assert selected['logical_target_id'] == 'B1' and row['state'] == 'tracking' and row['target_found']
    for key in ('motion', 'angular_motion', 'source_size', 'engine_name', 'selection_threshold', 'tracker_name',
                'optical_flow_roi', 'detector_blur_sigma', 'detector_region', 'detector_diagnostics', 'timings_ms'):
        assert key in row
    assert row['detector_diagnostics']['raw_max_ball_score'] == pytest.approx(.8)
    assert set(row['timings_ms']) >= {'preprocess', 'inference_with_copies', 'decode', 'tracker', 'motion_geometry', 'total'}
    assert row['source_size'] == [1920, 1080] and row['control_eligible'] is False


def test_desktop_processor_resets_tracking_across_long_gaps():
    FakeTracker.resets = 0
    processor = desktop.DesktopProcessor(backend_factory=FakeBackend)
    frame = np.zeros((360, 640, 3), np.uint8)
    for timestamp in (0., 100., 200., 900.):
        processor.process(frame, timestamp)
    assert FakeTracker.resets == 1


def test_nano_desktop_alias_points_at_the_original_modules(monkeypatch):
    for name in list(sys.modules):
        if name == 'nano_desktop' or name.startswith('nano_desktop.'):
            monkeypatch.delitem(sys.modules, name)
    desktop.alias_nano_desktop()
    import toad_vision.geometry
    from nano_desktop.geometry import calibration_from_dict
    assert calibration_from_dict is toad_vision.geometry.calibration_from_dict


def test_desktop_rejects_a_non_ball_configuration(tmp_path):
    config = tmp_path / 'faces.json'
    config.write_text('{"backend": "yunet", "model": "m", "classes": [0]}')
    with pytest.raises(ValueError):
        desktop.DesktopProcessor(config, backend_factory=FakeBackend)


@pytest.mark.parametrize('argv,message', [
    (['--pipeline', 'x', '--records', 'r.jsonl'], 'requires --engine'),
    (['--backend', 'desktop', '--roi', '--pipeline', 'x', '--records', 'r.jsonl'], 'Nano-only'),
])
def test_realtime_backend_argument_rules(monkeypatch, tmp_path, capsys, argv, message):
    realtime = _load('nano_realtime_desktop_cli_test', DEPLOY / 'realtime.py')
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(sys, 'argv', ['realtime.py'] + argv)
    with pytest.raises(SystemExit):
        realtime.main()
    assert message in capsys.readouterr().err


def test_desktop_processor_and_launcher_keep_python_and_shell_valid():
    import ast
    import subprocess
    ast.parse((DEPLOY / 'desktop_processor.py').read_text(), feature_version=(3, 6))
    assert subprocess.run(['bash', '-n', str(ROOT / 'scripts/start_desktop_live.sh')]).returncode == 0
