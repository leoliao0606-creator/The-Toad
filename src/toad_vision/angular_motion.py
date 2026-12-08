"""Fixed-calibration camera-relative angular telemetry, never motor commands."""

import math

from .geometry import Calibration, pixel_velocity_to_yaw_rate


METHOD = "fixed_focal_undistortion_jacobian"


def unavailable_angular_motion(timestamp_ms, reason, calibration_id=None):
    return {
        "status": "unavailable", "reason": reason,
        "reference_frame": "camera_relative", "method": METHOD,
        "timestamp_ms": timestamp_ms,
        "bearing_yaw_rad_filtered": None, "yaw_rate_rad_s": None, "yaw_rate_deg_s": None,
        "position_source": "pixel_kalman_posterior", "velocity_source": "pixel_kalman_posterior",
        "calibration_id": calibration_id, "control_eligible": False,
    }


def estimate_angular_motion(timestamp_ms, selected, motion, calibration: Calibration | None,
                            calibration_id=None, *, continuous_zoom=False):
    """Require an actual observation and its same-time posterior pixel state."""
    def missing(reason):
        result = unavailable_angular_motion(timestamp_ms, reason, calibration_id)
        if calibration is not None:
            result.update(calibration_quality=calibration.validation_level,
                          approximate=calibration.is_approximate, zoom_compensated=False)
        return result

    if calibration is None:
        return missing("calibration_unavailable")
    if continuous_zoom:
        return missing("zoom_unvalidated")
    if not selected:
        return missing("prediction_only" if (motion or {}).get("status") == "predicted" else "no_selected_observation")
    if not motion or motion.get("status") != "observed":
        return missing("warming_up" if (motion or {}).get("status") == "warming_up" else "motion_unavailable")
    if (motion.get("track_id") != selected.get("track_id") or
            motion.get("logical_target_id") != selected.get("logical_target_id") or
            motion.get("identity_id") != selected.get("identity_id") or motion.get("label") != selected.get("label")):
        return missing("target_mismatch")
    if motion.get("coordinate_system") != "source_image_pixels":
        return missing("geometry_mismatch")
    if motion.get("estimate_timestamp_ms") != timestamp_ms:
        return missing("stale_motion_state")
    point, velocity = motion.get("filtered_center_px"), motion.get("velocity_px_s")
    if not isinstance(point, (list, tuple)) or not isinstance(velocity, (list, tuple)) or len(point) != 2 or len(velocity) != 2:
        return missing("motion_state_unavailable")
    try:
        if not (0 <= point[0] < calibration.width and 0 <= point[1] < calibration.height):
            return missing("motion_state_outside_frame")
        bearing, rate = pixel_velocity_to_yaw_rate(*point, *velocity, calibration)
    except (ValueError, TypeError, OverflowError):
        return missing("invalid_numeric_geometry")
    degrees = math.degrees(rate)
    if not math.isfinite(degrees):
        return missing("invalid_numeric_geometry")
    result = missing("observed_filtered_motion")
    result.update(status="available", bearing_yaw_rad_filtered=bearing,
                  yaw_rate_rad_s=rate, yaw_rate_deg_s=degrees)
    return result
