"""Validated pinhole calibration and camera-relative angular error.

Positive yaw points to image right. This convention does not establish a motor
direction: the future actuator adapter must measure its own sign convention.
"""

from dataclasses import dataclass, replace
import json
import math
from pathlib import Path

import cv2
import numpy as np


def _positive_dimension(value: int, name: str) -> None:
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")


@dataclass(frozen=True)
class Calibration:
    """Measured OpenCV pinhole parameters for one focal length and capture mode."""

    width: int
    height: int
    K: np.ndarray
    distortion: np.ndarray
    rms: float
    focal_mm: float
    capture_mode: str
    usable_image_count: int
    per_view_errors: tuple[float, ...]
    fit_image_size: tuple[int, int] | None = None

    def __post_init__(self) -> None:
        _positive_dimension(self.width, "width")
        _positive_dimension(self.height, "height")
        try:
            matrix = np.array(self.K, dtype=np.float64, copy=True)
            distortion = np.array(self.distortion, dtype=np.float64, copy=True).reshape(-1)
        except (TypeError, ValueError) as error:
            raise ValueError("K and distortion must contain measured numeric values") from error
        if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
            raise ValueError("K must be a finite 3 by 3 matrix")
        if matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
            raise ValueError("K must have positive focal lengths")
        if not np.allclose(matrix[2], [0, 0, 1]) or not np.allclose([matrix[0, 1], matrix[1, 0]], 0):
            raise ValueError("K must use the OpenCV zero-skew pinhole convention")
        if distortion.size not in (4, 5, 8, 12, 14) or not np.isfinite(distortion).all():
            raise ValueError("distortion must contain 4, 5, 8, 12, or 14 finite coefficients")
        for name, value, positive in (("rms", self.rms, False), ("focal_mm", self.focal_mm, True)):
            if not isinstance(value, (int, float)) or not math.isfinite(value) or (value <= 0 if positive else value < 0):
                raise ValueError(f"{name} must be finite and {'positive' if positive else 'nonnegative'}")
        if not isinstance(self.capture_mode, str) or not self.capture_mode.strip():
            raise ValueError("capture_mode must be a nonempty geometry identifier")
        if isinstance(self.usable_image_count, bool) or not isinstance(self.usable_image_count, int) or self.usable_image_count < 10:
            raise ValueError("Calibration requires at least 10 usable images")
        errors = np.asarray(self.per_view_errors, dtype=np.float64)
        if errors.shape != (self.usable_image_count,) or not np.isfinite(errors).all() or np.any(errors < 0):
            raise ValueError("per_view_errors must contain one finite nonnegative RMS per usable image")
        fit_size = (self.width, self.height) if self.fit_image_size is None else tuple(self.fit_image_size)
        if len(fit_size) != 2:
            raise ValueError("fit_image_size must contain original fitting width and height")
        _positive_dimension(fit_size[0], "fit image width")
        _positive_dimension(fit_size[1], "fit image height")
        matrix.setflags(write=False)
        distortion.setflags(write=False)
        object.__setattr__(self, "K", matrix)
        object.__setattr__(self, "distortion", distortion)
        object.__setattr__(self, "per_view_errors", tuple(float(value) for value in errors))
        object.__setattr__(self, "fit_image_size", fit_size)

    def to_dict(self) -> dict:
        return {
            "schema_version": 1,
            "distortion_model": "opencv_pinhole",
            "width": self.width,
            "height": self.height,
            "K": self.K.tolist(),
            "distortion": self.distortion.tolist(),
            "rms": self.rms,
            "focal_mm": self.focal_mm,
            "capture_mode": self.capture_mode,
            "usable_image_count": self.usable_image_count,
            "per_view_errors": list(self.per_view_errors),
            "fit_image_size": list(self.fit_image_size),
            "reprojection_error_units": "pixels_in_fit_image_size",
        }


def load_calibration(path: str | Path, focal_mm: float, capture_mode: str) -> Calibration:
    """Load an exact focal/mode match; never interpolate unmeasured zoom states."""
    with Path(path).open(encoding="utf-8") as handle:
        data = json.load(handle)
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise ValueError("Unsupported calibration schema_version")
    if data.get("distortion_model") != "opencv_pinhole":
        raise ValueError("Calibration must use the opencv_pinhole distortion model")
    if data.get("reprojection_error_units", "pixels_in_fit_image_size") != "pixels_in_fit_image_size":
        raise ValueError("Unsupported reprojection error units")
    try:
        required = ("width", "height", "K", "distortion", "rms", "focal_mm", "capture_mode",
                    "usable_image_count", "per_view_errors")
        result = Calibration(**{name: data[name] for name in required}, fit_image_size=data.get("fit_image_size"))
    except KeyError as error:
        raise ValueError(f"Missing calibration field: {error.args[0]}") from error
    if not isinstance(focal_mm, (int, float)) or not math.isfinite(focal_mm) or not math.isclose(result.focal_mm, focal_mm, abs_tol=1e-6, rel_tol=0):
        raise ValueError("Requested focal length does not match measured calibration")
    if result.capture_mode != capture_mode:
        raise ValueError("Requested capture mode does not match measured calibration")
    return result


def assert_frame_geometry(calibration: Calibration, width: int, height: int, capture_mode: str) -> None:
    """Reject implicit resizing, cropping, or changes to the capture pipeline."""
    if (width, height) != (calibration.width, calibration.height):
        raise ValueError("Frame size differs from calibration; apply an explicit verified transform")
    if capture_mode != calibration.capture_mode:
        raise ValueError("Frame capture mode differs from calibration")


def pixel_to_yaw(u: float, v: float, calibration: Calibration) -> float:
    """Convert one distorted source-frame pixel to horizontal ray angle in radians."""
    if not math.isfinite(u) or not math.isfinite(v):
        raise ValueError("Pixel coordinates must be finite")
    if not (0 <= u < calibration.width and 0 <= v < calibration.height):
        raise ValueError("Pixel coordinates must be inside the calibrated image")
    point = np.array([[[u, v]]], dtype=np.float64)
    normalized = cv2.undistortPoints(point, calibration.K, calibration.distortion)
    x = float(normalized[0, 0, 0])
    if not math.isfinite(x):
        raise ValueError("Undistortion produced a nonfinite ray")
    return math.atan2(x, 1.0)


def transform_intrinsics(
    calibration: Calibration,
    *,
    width: int,
    height: int,
    crop: tuple[int, int, int, int] | None = None,
    capture_mode: str | None = None,
) -> Calibration:
    """Apply a known crop (x, y, width, height), then resize, to a measured K.

    Coordinates follow continuous image coordinates: u' = (u - crop_x) * sx.
    This operation does not model stabilization, arbitrary warps, or lens zoom.
    Fit RMS/per-view errors remain in original fitting-image pixels, explicitly
    identified by fit_image_size. Scalar RMS cannot be exactly rescaled under
    anisotropic transforms without the original two-dimensional residuals.
    """
    _positive_dimension(width, "width")
    _positive_dimension(height, "height")
    if crop is None:
        x, y, crop_width, crop_height = 0, 0, calibration.width, calibration.height
    else:
        if len(crop) != 4 or any(isinstance(value, bool) or not isinstance(value, (int, np.integer)) for value in crop):
            raise ValueError("crop must contain four integer coordinates")
        x, y, crop_width, crop_height = crop
        if x < 0 or y < 0 or crop_width <= 0 or crop_height <= 0 or x + crop_width > calibration.width or y + crop_height > calibration.height:
            raise ValueError("crop must have positive size and lie inside the original image")
    sx, sy = width / crop_width, height / crop_height
    transform = np.array([[sx, 0, -x * sx], [0, sy, -y * sy], [0, 0, 1]])
    return replace(calibration, width=width, height=height, K=transform @ calibration.K,
                   capture_mode=calibration.capture_mode if capture_mode is None else capture_mode)
