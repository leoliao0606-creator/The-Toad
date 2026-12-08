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
    """Pinhole parameters with an explicit measured or photo-estimate level."""

    width: int
    height: int
    K: np.ndarray
    distortion: np.ndarray
    rms: float | None
    focal_mm: float
    capture_mode: str
    usable_image_count: int
    per_view_errors: tuple[float, ...]
    fit_image_size: tuple[int, int] | None = None
    validation_level: str = "measured"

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
        if (not isinstance(self.validation_level, str) or self.validation_level not in
                {"measured", "photo_estimate", "interpolated_photo_estimate"}):
            raise ValueError("Unknown calibration validation_level")
        interpolated = self.validation_level == "interpolated_photo_estimate"
        if interpolated and (self.rms is not None or self.usable_image_count != 0):
            raise ValueError("Interpolated geometry has no directly fitted views or measured RMS")
        for name, value, positive in (("rms", self.rms, False), ("focal_mm", self.focal_mm, True)):
            if name == "rms" and interpolated:
                continue
            if not isinstance(value, (int, float)) or not math.isfinite(value) or (value <= 0 if positive else value < 0):
                raise ValueError(f"{name} must be finite and {'positive' if positive else 'nonnegative'}")
        if not isinstance(self.capture_mode, str) or not self.capture_mode.strip():
            raise ValueError("capture_mode must be a nonempty geometry identifier")
        minimum_views = 0 if interpolated else 3 if self.validation_level == "photo_estimate" else 10
        if (isinstance(self.usable_image_count, bool) or not isinstance(self.usable_image_count, int)
                or self.usable_image_count < minimum_views):
            raise ValueError(f"Calibration requires at least {minimum_views} usable images")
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

    @property
    def is_approximate(self):
        return self.validation_level != "measured"

    def to_dict(self) -> dict:
        data = {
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
        if self.validation_level != "measured":
            data["validation_level"] = self.validation_level
        return data


def load_calibration(path: str | Path, focal_mm: float, capture_mode: str) -> Calibration:
    """Load an exact focal/mode match; never interpolate unmeasured zoom states."""
    with Path(path).open(encoding="utf-8") as handle:
        data = json.load(handle)
    return calibration_from_dict(data, focal_mm, capture_mode)


def calibration_from_dict(data: dict, focal_mm: float, capture_mode: str, *,
                          allow_photo_estimate=False) -> Calibration:
    """Validate an uploaded artifact with exactly the same policy as file loading."""
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise ValueError("Unsupported calibration schema_version")
    if data.get("distortion_model") != "opencv_pinhole":
        raise ValueError("Calibration must use the opencv_pinhole distortion model")
    level = data.get("validation_level", "measured")
    if level in ("photo_estimate", "interpolated_photo_estimate") and not allow_photo_estimate:
        raise ValueError("Photo estimates require the explicit approximate-calibration pathway")
    if data.get("reprojection_error_units", "pixels_in_fit_image_size") != "pixels_in_fit_image_size":
        raise ValueError("Unsupported reprojection error units")
    try:
        required = ("width", "height", "K", "distortion", "rms", "focal_mm", "capture_mode",
                    "usable_image_count", "per_view_errors")
        result = Calibration(**{name: data[name] for name in required}, fit_image_size=data.get("fit_image_size"),
                             validation_level=level)
    except KeyError as error:
        raise ValueError(f"Missing calibration field: {error.args[0]}") from error
    except (TypeError, OverflowError) as error:
        raise ValueError("Malformed calibration numeric fields") from error
    if isinstance(focal_mm, bool) or not isinstance(focal_mm, (int, float)) or not math.isfinite(focal_mm) or not math.isclose(result.focal_mm, focal_mm, abs_tol=1e-6, rel_tol=0):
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


def pixel_velocity_to_yaw_rate(u: float, v: float, vx: float, vy: float,
                               calibration: Calibration) -> tuple[float, float]:
    """Map a consistent source-pixel position/velocity to bearing and rad/s.

    Fixed K,d only. Iterative point inversion, forward round-trip validation and
    two spatial stencil sizes reject unstable geometry. All declared OpenCV
    pinhole coefficient-vector lengths use the same library mapping.
    """
    from numbers import Real

    values = (u, v, vx, vy)
    if any(isinstance(x, bool) or not isinstance(x, Real) or not math.isfinite(x) for x in values):
        raise ValueError("Position and velocity must contain finite real numbers")
    if not (0 <= u < calibration.width and 0 <= v < calibration.height):
        raise ValueError("Filtered position must lie inside the calibrated image")
    center = np.array([u, v], dtype=np.float64)
    points = [center]
    stencils = []
    for epsilon in (.5, .25):
        axes = []
        for axis, limit in enumerate((calibration.width, calibration.height)):
            coordinate = center[axis]
            if coordinate - epsilon >= 0 and coordinate + epsilon < limit:
                offsets, weights = [-epsilon, epsilon], [-1/(2*epsilon), 1/(2*epsilon)]
                indices = []
            else:
                direction = 1 if coordinate < limit/2 else -1
                room = limit-coordinate if direction == 1 else coordinate
                step = min(epsilon, room/3)
                if step < 1e-6:
                    raise ValueError("Insufficient room for a stable angular derivative")
                offsets = [direction*step, direction*2*step]
                weights = np.array([-3, 4, -1])/(2*step*direction)
                indices = [0]
            for offset in offsets:
                point = center.copy(); point[axis] += offset
                indices.append(len(points)); points.append(point)
            axes.append((indices, weights))
        stencils.append(axes)
    pixels = np.asarray(points, dtype=np.float64).reshape(-1, 1, 2)
    try:
        normalized = cv2.undistortPointsIter(
            pixels, calibration.K, calibration.distortion, None, None,
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 100, 1e-12)).reshape(-1, 2)
        if not np.isfinite(normalized).all():
            raise ValueError("Undistortion produced nonfinite rays")
        rays = np.column_stack((normalized, np.ones(len(normalized))))
        projected = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), calibration.K,
                                      calibration.distortion)[0].reshape(-1, 2)
    except cv2.error as error:
        raise ValueError("Cannot invert the calibrated distortion mapping") from error
    if not np.isfinite(projected).all() or np.max(np.linalg.norm(projected-pixels.reshape(-1, 2), axis=1)) > 1e-5:
        raise ValueError("Undistortion failed the numerical round-trip check")
    angles = np.arctan2(normalized[:, 0], 1.)
    jacobians = [np.array([np.dot(angles[indices], weights) for indices, weights in axes]) for axes in stencils]
    if not np.isfinite(jacobians).all() or not np.allclose(jacobians[0], jacobians[1], rtol=1e-3, atol=1e-8):
        raise ValueError("Unstable angular derivative")
    with np.errstate(over="ignore", invalid="ignore"):
        rate = float(jacobians[1] @ np.array([vx, vy]))
    if not math.isfinite(rate):
        raise ValueError("Angular velocity is not finite")
    return float(angles[0]), rate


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
