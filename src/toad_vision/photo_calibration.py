"""Measured photo fits adapted to video under explicitly unverified assumptions."""

import hashlib
from copy import deepcopy
import json
import math
from pathlib import Path, PureWindowsPath
from numbers import Real
import re

import numpy as np

from .geometry import Calibration, calibration_from_dict, transform_intrinsics


MAPPINGS = {"center_crop", "full_frame_resize"}
INTERPOLATION_PROFILE_ID = "photo_focal_interpolation"


def canonical_sha256(data):
    encoded = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def import_photo_fit(data, *, source_name, source_sha256):
    """Preserve actual fitting geometry, view counts, errors and endpoint values."""
    if not isinstance(data, dict):
        raise ValueError("Photo fit must be an object")
    try:
        width, height = data["image_size"]
        count = data["number_of_views"]
        poses = data["per_image_poses"]
        if count != len(poses) or count != len(data["images"]):
            raise ValueError("Photo fit view count differs from its image/pose records")
        if data["distortion_order"] != ["k1", "k2", "p1", "p2", "k3"]:
            raise ValueError("Unsupported external photo distortion order")
        c = Calibration(width=width, height=height, K=data["camera_matrix"], distortion=data["dist_coeffs"],
                        rms=data["rms_reprojection_error_px"], focal_mm=data["focal_length_exif_mm"],
                        capture_mode="stored_jpeg_photo", usable_image_count=count,
                        per_view_errors=tuple(p["rms_px"] for p in poses), validation_level="photo_estimate")
    except (KeyError, TypeError) as error:
        raise ValueError("Photo fit is missing required measured fields") from error
    if not isinstance(source_sha256, str) or not re.fullmatch(r"[0-9a-f]{64}", source_sha256):
        raise ValueError("Photo source SHA-256 must identify the measured report")
    result = c.to_dict()
    result["photo_provenance"] = {
        "source_name": source_name, "source_sha256": source_sha256,
        "source_model": data.get("model"), "square_size_mm": data.get("square_size_mm_assumed"),
        "status": "measured_still_fit_not_validated_video_calibration",
    }
    return result


def discover_photo_profiles(root, *, profile_dir=None):
    profiles = []
    folder = Path(profile_dir) if profile_dir is not None else Path(root) / "calibrations/photo_estimates"
    for path in sorted(folder.glob("*.json")):
        data = json.loads(path.read_text(encoding="utf-8"))
        c = calibration_from_dict(data, data.get("focal_mm"), data.get("capture_mode"), allow_photo_estimate=True)
        if c.validation_level != "photo_estimate":
            raise ValueError("Photo profile must declare photo_estimate validation_level")
        provenance = data.get("photo_provenance", {})
        if not re.fullmatch(r"[0-9a-f]{64}", str(provenance.get("source_sha256", ""))):
            raise ValueError("Photo profile lacks measured source-report provenance")
        profiles.append({"id": path.stem, "name": f"{c.focal_mm:g} mm photo fit ({c.usable_image_count} views)",
                         "focal_mm": c.focal_mm, "usable_image_count": c.usable_image_count,
                         "validation_level": "photo_estimate", "_data": data,
                         "_artifact_sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
    if len(profiles) >= 2:
        ordered = sorted(profiles, key=lambda p: p["focal_mm"])
        lower, upper = ordered[0], ordered[-1]
        if lower["focal_mm"] == upper["focal_mm"]:
            raise ValueError("Photo interpolation needs distinct focal endpoints")
        profiles.append({"id": INTERPOLATION_PROFILE_ID,
                         "name": f"Interpolate photo endpoints ({lower['focal_mm']:g}–{upper['focal_mm']:g} mm)",
                         "focal_interval_mm": [lower["focal_mm"], upper["focal_mm"]],
                         "validation_level": "interpolated_photo_estimate",
                         "_endpoints": [lower["_data"], upper["_data"]],
                         "_endpoint_artifact_sha256": [lower["_artifact_sha256"], upper["_artifact_sha256"]]})
    return profiles


def interpolate_photo_fits(lower_data, upper_data, focal_mm):
    """Linear K/d hypothesis, with zero measured views and unknown RMS at interior focal states."""
    if isinstance(focal_mm, bool) or not isinstance(focal_mm, Real) or not math.isfinite(focal_mm):
        raise ValueError("A finite focal metadata snapshot is required for interpolation")
    endpoints = [calibration_from_dict(d, d.get("focal_mm"), d.get("capture_mode"), allow_photo_estimate=True)
                 for d in (lower_data, upper_data)]
    lo, hi = endpoints
    if lo.validation_level != "photo_estimate" or hi.validation_level != "photo_estimate":
        raise ValueError("Interpolation endpoints must be measured photo fits")
    if lo.focal_mm >= hi.focal_mm or not lo.focal_mm <= focal_mm <= hi.focal_mm:
        raise ValueError("Focal length is outside measured photo endpoints; extrapolation is disabled")
    if ((lo.width,lo.height,lo.fit_image_size) != (hi.width,hi.height,hi.fit_image_size)
            or lo.distortion.shape != hi.distortion.shape):
        raise ValueError("Photo endpoints must share image geometry and distortion convention")
    if focal_mm == lo.focal_mm:
        return deepcopy(lower_data)
    if focal_mm == hi.focal_mm:
        return deepcopy(upper_data)
    weight = float((focal_mm-lo.focal_mm)/(hi.focal_mm-lo.focal_mm))
    c = Calibration(width=lo.width, height=lo.height, K=(1-weight)*lo.K+weight*hi.K,
                    distortion=(1-weight)*lo.distortion+weight*hi.distortion, rms=None,
                    focal_mm=float(focal_mm), capture_mode="unvalidated_photo_endpoint_interpolation",
                    usable_image_count=0, per_view_errors=(), fit_image_size=lo.fit_image_size,
                    validation_level="interpolated_photo_estimate")
    data = c.to_dict()
    data["photo_provenance"] = {
        "status": "unvalidated_linear_endpoint_interpolation", "method": "linear_K_and_distortion_in_focal_mm",
        "weights": [1-weight,weight], "directly_measured_views_at_this_focal": 0,
        "endpoints": [{"focal_mm":e.focal_mm, "usable_image_count":e.usable_image_count,
                       "fit_rms_px":e.rms, "source_report":d.get("photo_provenance", {})}
                      for e,d in zip(endpoints,(lower_data,upper_data))],
    }
    return data


def bindings_from_inventory(inventory, profiles, *, camera_model="DC-GH5M2", lens="LEICA DG 12-60/F2.8-4.0"):
    """Register known source hashes with a matching endpoint or explicit interpolation hypothesis."""
    direct = [p for p in profiles if "focal_mm" in p]
    interpolator = next((p for p in profiles if p["id"] == INTERPOLATION_PROFILE_ID), None)
    bindings = []
    for clip in inventory.get("clips", []):
        focal = clip.get("focal_mm")
        if (clip.get("camera_model") != camera_model or clip.get("lens_metadata") != lens
                or clip.get("continuous_zoom") is True or isinstance(focal, bool)
                or not isinstance(focal, Real) or not math.isfinite(focal)
                or not re.fullmatch(r"[0-9a-f]{64}", str(clip.get("sha256", "")))):
            continue
        profile = next((p for p in direct if math.isclose(p["focal_mm"], focal, abs_tol=1e-6, rel_tol=0)), None)
        if profile is None and interpolator is not None:
            lo,hi = interpolator["focal_interval_mm"]
            if lo <= focal <= hi:
                profile = interpolator
        if profile is not None:
            bindings.append({"video_name":PureWindowsPath(clip["file"]).name, "source_sha256":clip["sha256"],
                             "profile_id":profile["id"], "mapping":"center_crop"})
    return {"schema_version":1, "bindings":bindings}


def adapt_photo_estimate(data, *, width, height, mapping="center_crop"):
    """Return video geometry and provenance without claiming the mapping is known."""
    if not isinstance(mapping, str) or mapping not in MAPPINGS:
        raise ValueError("Unknown photo-to-video mapping assumption")
    if type(width) is not int or type(height) is not int or width <= 0 or height <= 0:
        raise ValueError("Video dimensions must be positive integers")
    source = calibration_from_dict(data, data.get("focal_mm"), data.get("capture_mode"), allow_photo_estimate=True)
    if not source.is_approximate:
        raise ValueError("Only explicit photo-estimate profiles can use this adapter")
    interpolated = source.validation_level == "interpolated_photo_estimate"
    crop = (0, 0, source.width, source.height)
    if mapping == "center_crop":
        common = math.gcd(width, height)
        aspect_width, aspect_height = width // common, height // common
        scale = min(source.width // aspect_width, source.height // aspect_height)
        if scale <= 0:
            raise ValueError("No valid integer center crop for the requested video aspect")
        crop_width, crop_height = aspect_width * scale, aspect_height * scale
        crop = ((source.width-crop_width)//2, (source.height-crop_height)//2, crop_width, crop_height)
    mode = f"photo_estimate_{mapping}_{width}x{height}"
    result = transform_intrinsics(source, width=width, height=height, crop=crop, capture_mode=mode)
    info = {
        "approximate": True, "validation_level": source.validation_level, "interpolated": interpolated,
        "focal_mm": source.focal_mm,
        "capture_mode": mode, "capture_match": "unverified_photo_to_video_assumption",
        "mapping": mapping, "assumed_crop": list(crop), "source_image_size": [source.width, source.height],
        "video_image_size": [width, height], "usable_image_count": source.usable_image_count,
        "fit_rms_px": source.rms, "fit_image_size": list(source.fit_image_size),
        "effective_K": result.K.tolist(), "distortion": result.distortion.tolist(),
        "photo_provenance": data.get("photo_provenance", {}), "zoom_compensated": False,
        "focal_basis": "file_snapshot_assumed_constant_with_endpoint_interpolation" if interpolated else "fixed_photo_endpoint_assumed",
        "assumptions": ["Focal length is assumed constant at the selected metadata snapshot or endpoint.",
                        f"Photo-to-video mapping uses unverified {mapping} and continuous pixel coordinates.",
                        "Focus, stabilization and camera processing differences are not compensated."],
    }
    if interpolated:
        info["endpoint_view_counts"] = [e["usable_image_count"] for e in data["photo_provenance"]["endpoints"]]
        info["assumptions"].append("Interior K and distortion use an unvalidated linear interpolation of photo endpoints.")
    info["sha256"] = canonical_sha256({"photo_profile": data, "adaptation": info})
    info["hash_scope"] = "canonical_photo_profile_and_video_adaptation"
    return result, info


def load_photo_bindings(root):
    path = Path(root) / "data/viewer_photo_bindings.json"
    if not path.is_file():
        return []
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema_version") != 1 or not isinstance(data.get("bindings"), list):
        raise ValueError("Unsupported viewer photo-binding configuration")
    for binding in data["bindings"]:
        if (not isinstance(binding, dict) or not isinstance(binding.get("video_name"), str)
                or not isinstance(binding.get("profile_id"), str)
                or not re.fullmatch(r"[0-9a-f]{64}", str(binding.get("source_sha256", "")))
                or not isinstance(binding.get("mapping"), str) or binding["mapping"] not in MAPPINGS):
            raise ValueError("Photo binding must identify a source hash, profile and mapping")
    return data["bindings"]
