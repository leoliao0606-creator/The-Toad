"""Native geometry must agree with the browser's cover and hit policy."""
import importlib.util
from pathlib import Path


spec = importlib.util.spec_from_file_location(
    "native_preview", Path(__file__).resolve().parents[1] / "deploy/jetson_nano/native_preview.py")
native_preview = importlib.util.module_from_spec(spec)
spec.loader.exec_module(native_preview)


def test_cover_maps_to_visible_source_with_overlap():
    width, height = 800, 480
    row = {"source_size": (1280, 720), "fresh": True, "touch_candidates": [
        {"bbox": [100, 100, 700, 660]},
        {"bbox": [440, 220, 610, 420]},
    ]}
    scale, left, top = native_preview.viewport(row["source_size"], width, height)
    assert top == 0 and left < 0
    assert native_preview.hit_candidate(row, 500 * scale + left, 300 * scale, width, height) == 1
    assert native_preview.hit_candidate(row, 300 * scale + left, 300 * scale, width, height) == 0
    assert native_preview.hit_candidate(row, 790, 10, width, height) is None


def test_stale_or_reserved_target_cannot_be_hit():
    row = {"source_size": (800, 480), "fresh": True, "touch_candidates": [{"bbox": [30, 30, 70, 70]}]}
    assert native_preview.hit_candidate(row, 50, 50, 800, 480) == 0
    assert native_preview.hit_candidate(dict(row, fresh=False), 50, 50, 800, 480) is None
    assert native_preview.hit_candidate(dict(row, touch_target={"logical_target_id": "T1"}),
                                        50, 50, 800, 480) is None
