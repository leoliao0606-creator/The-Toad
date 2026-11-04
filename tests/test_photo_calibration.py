"""Approximate photo adaptation preserves evidence and cannot become measured calibration."""

import json
import math

import numpy as np
import pytest

from toad_vision.angular_motion import estimate_angular_motion
from toad_vision.geometry import Calibration, calibration_from_dict, load_calibration, pixel_velocity_to_yaw_rate
from toad_vision.photo_calibration import (adapt_photo_estimate, canonical_sha256, discover_photo_profiles,
                                         import_photo_fit, load_photo_bindings, interpolate_photo_fits,
                                         bindings_from_inventory, INTERPOLATION_PROFILE_ID)


def photo_data():
    c = Calibration(width=5184, height=3888, K=np.array([[18000.,0,2300],[0,18100.,1870],[0,0,1]]),
                    distortion=np.array([.028,0,0,0,0]), rms=3., focal_mm=60., capture_mode="stored_jpeg_photo",
                    usable_image_count=5, per_view_errors=(3.,)*5, validation_level="photo_estimate")
    data = c.to_dict()
    data["photo_provenance"] = {"source_name":"synthetic_fixture", "source_sha256":"a"*64}
    return data


def external_fit():
    d = photo_data()
    return {"image_size":[d["width"],d["height"]], "number_of_views":5,
            "images":[f"view{i}" for i in range(5)], "per_image_poses":[{"rms_px":3.} for _ in range(5)],
            "camera_matrix":d["K"], "dist_coeffs":d["distortion"], "distortion_order":["k1","k2","p1","p2","k3"],
            "rms_reprojection_error_px":3., "focal_length_exif_mm":60., "model":"radial1", "square_size_mm_assumed":24.}


def photo_endpoints():
    hi = photo_data()
    lo = json.loads(json.dumps(hi))
    lo.update(focal_mm=12., usable_image_count=8, per_view_errors=[1.]*8, rms=1.)
    lo["K"] = [[3000.,0,2592],[0,3100.,1944],[0,0,1]]
    lo["distortion"] = [-.04,0,0,0,0]
    lo["photo_provenance"]["source_sha256"] = "b"*64
    return lo,hi


def test_interpolation_records_zero_direct_views_and_unknown_fit_error(tmp_path):
    lo,hi = photo_endpoints()
    data = interpolate_photo_fits(lo,hi,27.)
    weight = 15/48
    np.testing.assert_allclose(data["K"], (1-weight)*np.array(lo["K"])+weight*np.array(hi["K"]))
    np.testing.assert_allclose(data["distortion"], (1-weight)*np.array(lo["distortion"])+weight*np.array(hi["distortion"]))
    assert data["usable_image_count"] == 0 and data["per_view_errors"] == [] and data["rms"] is None
    assert data["validation_level"] == "interpolated_photo_estimate"
    assert [e["usable_image_count"] for e in data["photo_provenance"]["endpoints"]] == [8,5]
    c,info = adapt_photo_estimate(data,width=3840,height=2160)
    assert c.is_approximate and info["interpolated"] and info["endpoint_view_counts"] == [8,5]
    assert c.rms is None and c.usable_image_count == 0
    path = tmp_path / "interpolated.json"
    path.write_text(json.dumps(data,allow_nan=False))
    with pytest.raises(ValueError,match="explicit approximate"):
        load_calibration(path,27.,data["capture_mode"])
    forged = {**data, "usable_image_count":5, "per_view_errors":[1.]*5, "rms":1.}
    with pytest.raises(ValueError,match="no directly fitted"):
        calibration_from_dict(forged,27.,data["capture_mode"],allow_photo_estimate=True)


@pytest.mark.parametrize("focal", [None,True,"27",float("nan"),float("inf"),11.9,60.1])
def test_interpolation_never_extrapolates_or_accepts_missing_focal(focal):
    with pytest.raises(ValueError):
        interpolate_photo_fits(*photo_endpoints(),focal)


def test_interpolation_preserves_exact_endpoints_and_rejects_mismatched_geometry():
    lo,hi = photo_endpoints()
    assert interpolate_photo_fits(lo,hi,12.) == lo
    assert interpolate_photo_fits(lo,hi,60.) == hi
    hi["width"] = 5000
    with pytest.raises(ValueError,match="share image geometry"):
        interpolate_photo_fits(lo,hi,27.)


def test_interpolated_angular_rate_is_approximate_and_has_no_control_output():
    c,_ = adapt_photo_estimate(interpolate_photo_fits(*photo_endpoints(),27.),width=3840,height=2160)
    selected = {"track_id":7,"identity_id":None,"label":"sports ball"}
    motion = {**selected,"status":"observed","coordinate_system":"source_image_pixels",
              "estimate_timestamp_ms":100.,"filtered_center_px":[1900.,1000.],"velocity_px_s":[100.,0.]}
    result = estimate_angular_motion(100.,selected,motion,c)
    assert result["status"] == "available" and result["approximate"] is True
    assert result["calibration_quality"] == "interpolated_photo_estimate"
    assert result["control_eligible"] is False and result["zoom_compensated"] is False
    assert estimate_angular_motion(100.,None,motion,c)["yaw_rate_rad_s"] is None


def test_binding_generation_covers_matching_endpoints_and_intermediate_focals(tmp_path):
    folder = tmp_path / "calibrations/photo_estimates"
    folder.mkdir(parents=True)
    for name,data in zip(("photo_12mm","photo_60mm"),photo_endpoints()):
        (folder / f"{name}.json").write_text(json.dumps(data))
    profiles = discover_photo_profiles(tmp_path)
    assert profiles[-1]["id"] == INTERPOLATION_PROFILE_ID
    clip = {"camera_model":"DC-GH5M2","lens_metadata":"LEICA DG 12-60/F2.8-4.0",
            "file":"../source.mp4","sha256":"a"*64,"continuous_zoom":None}
    clips = [{**clip,"focal_mm":f,"file":f"../clip{f}.mp4"} for f in (12.,27.,60.,70.)]
    clips += [{**clip,"focal_mm":27.,"camera_model":"other"},
              {**clip,"focal_mm":27.,"continuous_zoom":True},{**clip,"focal_mm":None}]
    result = bindings_from_inventory({"clips":clips},profiles)
    assert [b["profile_id"] for b in result["bindings"]] == ["photo_12mm",INTERPOLATION_PROFILE_ID,"photo_60mm"]


def test_import_can_discover_an_explicit_custom_profile_directory(tmp_path):
    folder = tmp_path / "custom_export"
    folder.mkdir()
    (folder / "photo_60mm.json").write_text(json.dumps(photo_data()))
    assert discover_photo_profiles(tmp_path) == []
    assert discover_photo_profiles(tmp_path,profile_dir=folder)[0]["focal_mm"] == 60.


def test_photo_import_preserves_measured_values_and_actual_counts():
    raw = external_fit()
    data = import_photo_fit(raw, source_name="synthetic", source_sha256="a"*64)
    assert data["K"] == raw["camera_matrix"] and data["distortion"] == raw["dist_coeffs"]
    assert data["usable_image_count"] == 5 and data["per_view_errors"] == [3.]*5
    assert data["validation_level"] == "photo_estimate"
    assert data["photo_provenance"]["source_sha256"] == "a"*64
    raw["number_of_views"] = 8
    with pytest.raises(ValueError, match="count"):
        import_photo_fit(raw, source_name="synthetic", source_sha256="a"*64)


def test_estimates_require_explicit_loader_path_and_strict_minimum_is_unchanged(tmp_path):
    data = photo_data()
    path = tmp_path / "photo.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="explicit approximate"):
        load_calibration(path, 60, "stored_jpeg_photo")
    accepted = calibration_from_dict(data, 60, "stored_jpeg_photo", allow_photo_estimate=True)
    assert accepted.usable_image_count == 5 and accepted.validation_level == "photo_estimate"
    data.pop("validation_level")
    with pytest.raises(ValueError, match="10 usable"):
        calibration_from_dict(data, 60, "stored_jpeg_photo", allow_photo_estimate=True)


def test_center_crop_geometry_and_original_residual_units_are_preserved():
    data = photo_data()
    c, info = adapt_photo_estimate(data, width=3840, height=2160)
    assert info["assumed_crop"] == [0,486,5184,2916]
    scale = 3840/5184
    expected = np.array([[scale,0,0],[0,scale,-486*scale],[0,0,1]]) @ np.array(data["K"])
    np.testing.assert_allclose(c.K, expected)
    assert c.validation_level == "photo_estimate" and info["approximate"] is True
    assert c.usable_image_count == 5 and c.per_view_errors == (3.,)*5 and c.rms == 3.
    assert c.fit_image_size == (5184,3888)
    assert info["zoom_compensated"] is False
    assert c.to_dict()["reprojection_error_units"] == "pixels_in_fit_image_size"


def test_photo_adaptation_preserves_ray_rate_under_the_declared_transform():
    data = photo_data()
    original = calibration_from_dict(data, 60, "stored_jpeg_photo", allow_photo_estimate=True)
    c, _ = adapt_photo_estimate(data, width=3840, height=2160)
    scale = 3840/5184
    u, v, vx, vy = 2500.,2100.,120.,40.
    before = pixel_velocity_to_yaw_rate(u,v,vx,vy,original)
    after = pixel_velocity_to_yaw_rate(u*scale,(v-486)*scale,vx*scale,vy*scale,c)
    assert after == pytest.approx(before, abs=1e-8)


def test_alternative_resize_stays_approximate_and_has_a_distinct_fingerprint():
    a, ia = adapt_photo_estimate(photo_data(), width=3840, height=2160)
    b, ib = adapt_photo_estimate(photo_data(), width=3840, height=2160, mapping="full_frame_resize")
    assert ib["assumed_crop"] == [0,0,5184,3888]
    assert b.K[1,1] != a.K[1,1] and ib["sha256"] != ia["sha256"]
    assert b.validation_level == "photo_estimate"


@pytest.mark.parametrize("mapping", ["unknown", None, [], True])
def test_invalid_mapping_rejected(mapping):
    with pytest.raises(ValueError, match="mapping"):
        adapt_photo_estimate(photo_data(), width=3840, height=2160, mapping=mapping)


def test_approximate_angular_telemetry_is_labeled_and_never_control_eligible():
    c, info = adapt_photo_estimate(photo_data(), width=3840, height=2160)
    selected = {"track_id":7, "identity_id":None, "label":"sports ball"}
    motion = {**selected, "status":"observed", "coordinate_system":"source_image_pixels",
              "estimate_timestamp_ms":100., "filtered_center_px":[1920.,1080.], "velocity_px_s":[100.,0.]}
    result = estimate_angular_motion(100.,selected,motion,c,info["sha256"])
    assert result["status"] == "available" and math.isfinite(result["yaw_rate_deg_s"])
    assert result["approximate"] is True and result["calibration_quality"] == "photo_estimate"
    assert result["control_eligible"] is False and result["zoom_compensated"] is False
    lost = estimate_angular_motion(100.,None,motion,c)
    assert lost["yaw_rate_rad_s"] is None and lost["approximate"] is True
    assert estimate_angular_motion(100.,selected,motion,c,continuous_zoom=True)["reason"] == "zoom_unvalidated"


def test_profile_discovery_and_binding_validation_are_optional_and_local(tmp_path):
    assert discover_photo_profiles(tmp_path) == [] and load_photo_bindings(tmp_path) == []
    folder = tmp_path / "calibrations/photo_estimates"
    folder.mkdir(parents=True)
    (folder / "photo_60mm.json").write_text(json.dumps(photo_data()))
    profiles = discover_photo_profiles(tmp_path)
    assert profiles[0]["id"] == "photo_60mm" and profiles[0]["usable_image_count"] == 5
    (tmp_path / "data").mkdir()
    (tmp_path / "data/viewer_photo_bindings.json").write_text(json.dumps({"schema_version":1,
        "bindings":[{"video_name":"source.avi", "source_sha256":"bad", "profile_id":"photo_60mm", "mapping":"center_crop"}]}))
    with pytest.raises(ValueError, match="source hash"):
        load_photo_bindings(tmp_path)
    assert canonical_sha256({"a":1,"b":2}) == canonical_sha256({"b":2,"a":1})
