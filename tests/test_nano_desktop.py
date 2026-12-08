"""Independent checks for desktop preprocessing and legacy shared-code conversion."""
import ast
import importlib.util
from pathlib import Path
import sys
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]


def test_rectangular_tensor_matches_desktop_letterbox(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT/'deploy/jetson_nano'))
    from desktop_backend import prepare_input
    from ultralytics.data.augment import LetterBox
    rng=np.random.default_rng(43)
    model_image=rng.integers(0,256,(540,960,3),dtype=np.uint8)
    tensor,transform=prepare_input(model_image,(544,960))
    expected=LetterBox((960,960),auto=True,stride=32)(image=model_image)
    expected=np.ascontiguousarray(expected[:,:,::-1].transpose(2,0,1)[None],dtype=np.float32)/255.
    np.testing.assert_array_equal(tensor,expected)
    assert transform==(1.,0,2)
    with pytest.raises(ValueError,match='aspect'):
        prepare_input(np.zeros((720,960,3),np.uint8),(544,960))


def test_mechanical_conversion_keeps_dataclass_and_selection_semantics(tmp_path,monkeypatch):
    spec=importlib.util.spec_from_file_location('nano_packager',ROOT/'scripts/prepare_nano_desktop.py')
    packager=importlib.util.module_from_spec(spec); spec.loader.exec_module(packager)
    for name in ('types.py','geometry.py','selection.py','motion.py','motion_overlay.py',
                 'angular_motion.py','photo_calibration.py','viewer_engine.py','viewer.py'):
        ast.parse(packager.convert(name),feature_version=(3,6))
    package=tmp_path/'legacy_selection';package.mkdir();(package/'__init__.py').write_text('')
    (package/'compat.py').write_text('def _round_int(value):\n    return int(round(float(value)))\n')
    for name in ('types.py','selection.py'):(package/name).write_text(packager.convert(name))
    monkeypatch.syspath_prepend(str(tmp_path))
    from legacy_selection.types import Detection
    from legacy_selection.selection import SingleBallSelector
    selector=SingleBallSelector(.5)
    box=(10.,20.,30.,40.)
    first=selector.select([Detection(box,.9,'sports ball',3)])
    assert first.detection.logical_target_id=='B1'
    second=selector.select([Detection(box,.8,'sports ball',9),Detection(box,.8,'sports ball',3)])
    assert second.detection.track_id==3
    assert selector.select([Detection(box,.49,'sports ball',3)]).state=='lost'
    assert selector.select([Detection(box,.9,'sports ball',17)]).detection.logical_target_id=='B1'
    converted=packager.convert('motion_overlay.py')
    assert '_round_int(x + vector[0])' in converted


def test_proxy_render_keeps_original_coordinate_geometry():
    import cv2
    from toad_vision.viewer_engine import render_pair as original
    from toad_vision.selection import is_selected_detection
    from toad_vision.motion_overlay import draw_motion
    spec=importlib.util.spec_from_file_location('proxy_packager',ROOT/'scripts/prepare_nano_desktop.py')
    packager=importlib.util.module_from_spec(spec);spec.loader.exec_module(packager)
    tree=ast.parse(packager.convert('viewer_engine.py'))
    tree.body=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='render_pair']
    namespace={'cv2':cv2,'np':np,'draw_motion':draw_motion,'is_selected_detection':is_selected_detection,
               '_round_int':lambda v:int(round(float(v)))}
    exec(compile(ast.fix_missing_locations(tree),'render-test','exec'),namespace)
    rng=np.random.default_rng(4);proxy=rng.integers(0,256,(90,160,3),dtype=np.uint8)
    full=np.repeat(np.repeat(proxy,4,axis=0),4,axis=1)
    detection={'bbox':[100.,100.,220.,220.],'center_px':[160.,160.],
               'confidence':.9,'label':'sports ball','track_id':1,'identity_id':None}
    row={'detections':[detection],'selected':detection,'motion':None}
    assert namespace['render_pair'](proxy,row,160,source_size=(640,360))==original(full,row,160)
