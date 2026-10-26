import json
import math

import cv2
import numpy as np
import pytest

from toad_vision.geometry import (
    Calibration,
    assert_frame_geometry,
    load_calibration,
    pixel_to_yaw,
    transform_intrinsics,
)


def calibration(**changes):
    values = dict(
        width=1280,
        height=720,
        K=np.array([[800.0, 0, 640], [0, 810, 360], [0, 0, 1]]),
        distortion=np.zeros(5),
        rms=0.2,
        focal_mm=25.0,
        capture_mode="gh5-video",
        usable_image_count=12,
        per_view_errors=(0.2,) * 12,
    )
    values.update(changes)
    return Calibration(**values)


def test_yaw_center_sign_and_off_axis():
    intrinsics = calibration()
    assert pixel_to_yaw(640, 360, intrinsics) == pytest.approx(0)
    assert pixel_to_yaw(1040, 360, intrinsics) == pytest.approx(math.atan(0.5))
    assert pixel_to_yaw(240, 360, intrinsics) == pytest.approx(-math.atan(0.5))


def test_distortion_is_removed_before_yaw():
    intrinsics = calibration(distortion=np.array([0.08, -0.03, 0.002, -0.001, 0.005]))
    ray = np.array([[[0.4, 0.15, 1.0]]])
    pixels, _ = cv2.projectPoints(ray, np.zeros(3), np.zeros(3), intrinsics.K, intrinsics.distortion)
    u, v = pixels.reshape(2)
    assert pixel_to_yaw(u, v, intrinsics) == pytest.approx(math.atan(0.4), abs=1e-7)


def test_resize_and_crop_preserve_rays():
    original = calibration()
    resized = transform_intrinsics(original, width=640, height=360)
    assert resized.K[0, 0] == 400
    assert pixel_to_yaw(520, 180, resized) == pytest.approx(pixel_to_yaw(1040, 360, original))
    cropped = transform_intrinsics(original, width=400, height=200, crop=(200, 100, 800, 400))
    assert cropped.K[0, 2] == 220
    assert cropped.K[1, 2] == 130
    assert np.array_equal(cropped.distortion, original.distortion)
    assert pixel_to_yaw(300, 130, cropped) == pytest.approx(pixel_to_yaw(800, 360, original))


def test_mode_and_dimensions_must_match():
    intrinsics = calibration()
    assert_frame_geometry(intrinsics, 1280, 720, "gh5-video")
    with pytest.raises(ValueError, match="size"):
        assert_frame_geometry(intrinsics, 640, 360, "gh5-video")
    with pytest.raises(ValueError, match="mode"):
        assert_frame_geometry(intrinsics, 1280, 720, "hdmi-crop")


@pytest.mark.parametrize("changes", [
    {"width": 0}, {"height": -1}, {"focal_mm": float("nan")},
    {"K": np.full((3, 3), float("inf"))}, {"K": np.diag([-1, 1, 1])},
    {"distortion": np.array([0.1, 0.2])}, {"distortion": np.full(5, np.nan)},
    {"rms": -1}, {"capture_mode": ""}, {"usable_image_count": 2},
    {"per_view_errors": (0.2,)},
])
def test_invalid_calibrations_rejected(changes):
    with pytest.raises(ValueError):
        calibration(**changes)


def test_invalid_pixels_and_crop_rejected():
    intrinsics = calibration()
    for u, v in [(float("nan"), 10), (-1, 20), (1280, 20), (1, 720)]:
        with pytest.raises(ValueError):
            pixel_to_yaw(u, v, intrinsics)
    for crop in [(-1, 0, 800, 400), (1000, 0, 800, 400), (0, 0, 0, 100)]:
        with pytest.raises(ValueError):
            transform_intrinsics(intrinsics, width=640, height=360, crop=crop)


def test_load_rejects_unknown_focal_and_capture_mode(tmp_path):
    path = tmp_path / "intrinsics.json"
    path.write_text(json.dumps(calibration().to_dict()))
    assert load_calibration(path, 25.0, "gh5-video").width == 1280
    with pytest.raises(ValueError, match="focal"):
        load_calibration(path, 35.0, "gh5-video")
    with pytest.raises(ValueError, match="mode"):
        load_calibration(path, 25.0, "other")


def test_placeholder_calibration_is_not_loaded(tmp_path):
    data = calibration().to_dict()
    data["K"] = None
    path = tmp_path / "placeholder.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        load_calibration(path, 25.0, "gh5-video")


def test_transformed_calibration_preserves_fit_residual_coordinates(tmp_path):
    original = calibration()
    transformed = transform_intrinsics(original, width=400, height=100, crop=(200, 100, 800, 400))
    artifact = transformed.to_dict()
    assert artifact["width"] == 400 and artifact["height"] == 100
    assert artifact["fit_image_size"] == [1280, 720]
    assert artifact["reprojection_error_units"] == "pixels_in_fit_image_size"
    assert transformed.rms == original.rms
    assert transformed.per_view_errors == original.per_view_errors
    path = tmp_path / "transformed.json"
    path.write_text(json.dumps(artifact))
    loaded = load_calibration(path, 25, "gh5-video")
    assert loaded.fit_image_size == (1280, 720)
    assert loaded.rms == original.rms


def test_original_schema_without_fit_provenance_defaults_to_image_size(tmp_path):
    data = calibration().to_dict()
    data.pop("fit_image_size")
    data.pop("reprojection_error_units")
    path = tmp_path / "older.json"
    path.write_text(json.dumps(data))
    assert load_calibration(path, 25, "gh5-video").fit_image_size == (1280, 720)


def test_unknown_reprojection_error_units_rejected(tmp_path):
    data = calibration().to_dict()
    data["reprojection_error_units"] = "millimeters"
    path = tmp_path / "bad-units.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="units"):
        load_calibration(path, 25, "gh5-video")
