"""Behavioral viewer tests use generated footage, not benchmark claims."""

import base64
import csv
from http.server import ThreadingHTTPServer
import json
import threading
import urllib.error
import urllib.request

import cv2
import numpy as np
import pytest

from toad_vision.types import BackendResult, Detection
from toad_vision.viewer_engine import ComparisonEngine, discover_catalog, render_pair
from toad_vision.viewer import make_handler
from toad_vision.geometry import Calibration


@pytest.fixture
def project(tmp_path):
    video = tmp_path / "source.avi"
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"MJPG"), 10, (100, 60))
    assert writer.isOpened()
    for value in (20, 60, 100, 140, 180):
        writer.write(np.full((60, 100, 3), value, np.uint8))
    writer.release()
    (tmp_path / "data").mkdir()
    (tmp_path / "data/inventory.json").write_text(json.dumps({"clips": [{
        "file": "../source.avi", "width": 100, "height": 60, "avg_frame_rate": "10/1",
        "frame_count": 5, "focal_mm": 25,
    }]}))
    (tmp_path / "configs").mkdir()
    (tmp_path / "configs/yunet.json").write_text(json.dumps({"backend": "yunet", "width": 50}))
    folder = tmp_path / "results/face_point_selection_demo"
    folder.mkdir(parents=True)
    source = {"path": str(video), "width": 100, "height": 60, "nominal_fps": 10,
              "declared_frame_count": 5, "bytes": video.stat().st_size}
    (folder / "run.json").write_text(json.dumps({"status": "complete", "source_video": str(video), "source": source, "config": {"backend": "yunet"}}))
    (folder / "summary.json").write_text(json.dumps({"status": "complete", "source": source}))
    rows = []
    for index in range(3):
        detection = {"bbox": [10, 10, 30, 30], "center_px": [20, 20], "confidence": .9, "label": "face", "track_id": 1}
        rows.append({"frame_id": index, "timestamp_ms": index * 100., "state": "tracking",
                     "detections": [detection], "selected": detection, "yaw_error_rad": None,
                     "calibration_status": "unavailable", "processing_latency_ms": 8.})
    (folder / "frames.jsonl").write_text("\n".join(json.dumps(row) for row in rows) + "\n")
    with (folder / "timings.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=["frame_id", "backend_ms", "processing_ms"])
        writer.writeheader()
        writer.writerows({"frame_id": i, "backend_ms": 2., "processing_ms": 8.} for i in range(3))
    return tmp_path


@pytest.fixture
def engine(project):
    player = ComparisonEngine(project, auto_load=False, display_width=100)
    yield player
    player.close()


def load_recorded(engine):
    return engine.control({"action": "load", "mode": "recorded", "run_id": "face_point_selection_demo"})


class MovingBallBackend:
    """Three observed positions followed by a controlled detection gap."""

    def __init__(self):
        self.index = 0

    def process(self, image, timestamp_ms):
        index = self.index
        self.index += 1
        x = 10 + 2 * index
        return BackendResult([Detection((x - 2, 10, x + 2, 14), .9, "sports ball", 7)] if index < 3 else [])

    def close(self):
        pass


def apply_test_calibration(player, **changes):
    """Known synthetic intrinsics for generated footage, not a measured camera."""
    c = Calibration(width=100, height=60, K=np.array([[100.,0,50],[0,100.,30],[0,0,1]]),
                    distortion=np.zeros(5), rms=.1, focal_mm=25., capture_mode="synthetic_fixture",
                    usable_image_count=12, per_view_errors=(.1,)*12)
    command = {"action":"set_calibration", "video_id":player.snapshot()["session"]["video_id"],
               "calibration":c.to_dict(), "focal_mm":25., "capture_mode":"synthetic_fixture",
               "capture_match_confirmed":True, "name":"synthetic-fixture.json"}
    command.update(changes)
    return player.control(command)


def write_test_photo_profile(project, *, auto_bind=False, wrong_hash=False):
    from toad_vision.benchmark import sha256_file
    c = Calibration(width=1280, height=960, K=np.array([[500.,0,640],[0,510.,480],[0,0,1]]),
                    distortion=np.zeros(5), rms=1., focal_mm=25., capture_mode="stored_jpeg_photo",
                    usable_image_count=5, per_view_errors=(1.,)*5, validation_level="photo_estimate")
    data = c.to_dict()
    data["photo_provenance"] = {"source_name":"synthetic_fixture", "source_sha256":"a"*64}
    folder = project / "calibrations/photo_estimates"
    folder.mkdir(parents=True)
    (folder / "photo_25mm.json").write_text(json.dumps(data))
    if auto_bind:
        (project / "data/viewer_photo_bindings.json").write_text(json.dumps({"schema_version":1,"bindings":[{
            "video_name":"source.avi", "source_sha256":"0"*64 if wrong_hash else sha256_file(project / "source.avi"),
            "profile_id":"photo_25mm", "mapping":"center_crop"}]}))


def test_photo_estimate_auto_binding_survives_reload_but_clear_disables_it(project, monkeypatch):
    write_test_photo_profile(project, auto_bind=True)
    player = load_ball_player(project, monkeypatch)
    try:
        first = player.snapshot()
        info = first["session"]["calibration"]
        assert info["approximate"] is True and info["usable_image_count"] == 5
        assert info["origin"] == "configured_source_hash_binding"
        for _ in range(2):
            current = player.control({"action":"step", "delta":1})
        angular = current["frame"]["angular_motion"]
        assert angular["status"] == "available" and angular["approximate"] is True
        assert current["frame"]["calibration_status"] == "approximate_photo_fixed_focal"
        reload = {"action":"load", "mode":"inference", "backend_id":"yolo26n_ball_bytetrack",
                  "video_id":first["session"]["video_id"]}
        assert player.control(reload)["session"]["calibration"]["approximate"] is True
        player.control({"action":"clear_calibration", "video_id":first["session"]["video_id"]})
        assert player.control(reload)["session"]["calibration"] is None
        applied = player.control({"action":"set_photo_estimate", "video_id":first["session"]["video_id"],
                                  "profile_id":"photo_25mm", "mapping":"center_crop"})
        assert applied["session"]["calibration"]["approximate"] is True
    finally:
        player.close()


def test_photo_binding_does_not_follow_a_different_source_with_the_same_name(project, monkeypatch):
    write_test_photo_profile(project, auto_bind=True, wrong_hash=True)
    player = load_ball_player(project, monkeypatch)
    try:
        assert player.snapshot()["session"]["calibration"] is None
        assert "SHA-256 differs" in player.snapshot()["session"]["calibration_notice"]
    finally:
        player.close()


def test_photo_profile_bad_commands_and_focal_mismatch_leave_binding_intact(project, monkeypatch):
    write_test_photo_profile(project, auto_bind=True)
    player = load_ball_player(project, monkeypatch)
    try:
        initial = player.snapshot()
        command = {"action":"set_photo_estimate", "video_id":initial["session"]["video_id"],
                   "profile_id":"photo_25mm", "mapping":"center_crop"}
        for changes in [{"video_id":"other"}, {"profile_id":"../escape"}, {"profile_id":[]}, {"mapping":[]}, {"mapping":"guess"}]:
            with pytest.raises(ValueError):
                player.control({**command, **changes})
            assert player.snapshot()["session"]["calibration"] == initial["session"]["calibration"]
        player._session["focal_metadata_mm"] = 60.
        with pytest.raises(ValueError, match="focal length"):
            player.control(command)
        player._session["focal_metadata_mm"] = 25.
        player._config["continuous_zoom"] = True
        with pytest.raises(ValueError, match="continuous zoom"):
            player.control(command)
    finally:
        player.close()


def test_switching_video_uses_its_own_focal_snapshot_and_explicit_video_keeps_metadata(project, monkeypatch):
    from toad_vision.photo_calibration import discover_photo_profiles, bindings_from_inventory
    from toad_vision.benchmark import sha256_file
    write_test_photo_profile(project)
    folder = project / "calibrations/photo_estimates"
    lower = json.loads((folder / "photo_25mm.json").read_text())
    lower["focal_mm"] = 12.
    (folder / "photo_12mm.json").write_text(json.dumps(lower))
    (folder / "photo_25mm.json").unlink()
    upper = json.loads(json.dumps(lower))
    upper["focal_mm"] = 60.
    upper["K"][0][0] = upper["K"][1][1] = 2000.
    (folder / "photo_60mm.json").write_text(json.dumps(upper))
    second = project / "second.avi"
    writer = cv2.VideoWriter(str(second),cv2.VideoWriter_fourcc(*"MJPG"),10,(100,60))
    for i in range(5):
        writer.write(np.full((60,100,3),180+i,np.uint8))
    writer.release()
    clips = []
    for path,focal in [(project / "source.avi",27.),(second,60.)]:
        clips.append({"file":"../"+path.name,"width":100,"height":60,"avg_frame_rate":"10/1","frame_count":5,
                      "focal_mm":focal,"sha256":sha256_file(path),"camera_model":"DC-GH5M2",
                      "lens_metadata":"LEICA DG 12-60/F2.8-4.0"})
    inventory = {"clips":clips}
    (project / "data/inventory.json").write_text(json.dumps(inventory))
    bindings = bindings_from_inventory(inventory,discover_photo_profiles(project))
    (project / "data/viewer_photo_bindings.json").write_text(json.dumps(bindings))
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend",lambda config:MovingBallBackend())
    player = ComparisonEngine(project,auto_load=False,video_paths=[project / "source.avi"])
    try:
        videos = {v["name"]:v for v in player.catalog["videos"]}
        assert videos["source.avi"]["focal_metadata_mm"] == 27.
        def load(name):
            return player.control({"action":"load","mode":"inference","backend_id":"yunet","video_id":videos[name]["id"]})
        first = load("source.avi")
        a = first["session"]["calibration"]
        assert a["focal_mm"] == 27. and a["interpolated"] and a["usable_image_count"] == 0
        for _ in range(2):
            observed = player.control({"action":"step","delta":1})
        assert observed["frame"]["angular_motion"]["approximate"] is True
        assert observed["frame"]["calibration_status"] == "approximate_photo_fixed_focal"
        second = load("second.avi")
        b = second["session"]["calibration"]
        assert b["focal_mm"] == 60. and not b["interpolated"] and b["usable_image_count"] == 5
        assert b["sha256"] != a["sha256"]
        assert second["frame"]["angular_motion"]["yaw_rate_rad_s"] is None
        player.control({"action":"clear_calibration","video_id":videos["second.avi"]["id"]})
        assert load("source.avi")["session"]["calibration"]["focal_mm"] == 27.
        assert load("second.avi")["session"]["calibration"] is None
    finally:
        player.close()


def load_ball_player(project, monkeypatch):
    (project / "configs/yolo26n_ball_bytetrack.json").write_text(json.dumps({
        "backend":"yolo", "width":50, "device":"cpu", "classes":[32]}))
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", lambda config:MovingBallBackend())
    player=ComparisonEngine(project, auto_load=False, display_width=100)
    player.control({"action":"load", "mode":"inference", "backend_id":"yolo26n_ball_bytetrack",
                    "video_id":player.catalog["videos"][0]["id"]})
    return player


def test_single_ball_viewer_keeps_rates_across_new_tracks_and_filters_low_scores(project, monkeypatch):
    class ChangingBallBackend:
        def __init__(self):
            self.index = 0

        def process(self, image, timestamp_ms):
            index = self.index
            self.index += 1
            track_id, confidence = [(5,.9), (12,.8), (None,.7), (14,.69), (100,.9)][index]
            x = 10+2*index
            return BackendResult([Detection((x-2,10,x+2,14), confidence, "sports ball", track_id)])

        def close(self):
            pass

    config = {"backend":"yolo", "classes":[32], "width":50,
              "target_selection":{"mode":"single_ball", "min_confidence":.7}}
    (project / "configs/yolo26n_ball_bytetrack.json").write_text(json.dumps(config))
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", lambda config: ChangingBallBackend())
    player = ComparisonEngine(project, auto_load=False)
    try:
        command = {"action":"load", "mode":"inference", "backend_id":"yolo26n_ball_bytetrack",
                   "video_id":player.catalog["videos"][0]["id"]}
        initial = player.control(command)
        assert initial["session"]["target_selection"]["min_confidence"] == .7
        assert initial["frame"]["selected"]["logical_target_id"] == "B1"
        apply_test_calibration(player)
        for _ in range(2):
            packet = player.control({"action":"step", "delta":1})
        assert packet["frame"]["selected"]["track_id"] is None
        assert packet["frame"]["state"] == "tracking"
        assert packet["frame"]["motion"]["status"] == "observed"
        assert packet["frame"]["angular_motion"]["status"] == "available"
        low = player.control({"action":"step", "delta":1})
        assert low["frame"]["selected"] is None and low["frame"]["state"] == "lost"
        assert low["frame"]["angular_motion"]["yaw_rate_rad_s"] is None
        returned = player.control({"action":"step", "delta":1})
        assert returned["frame"]["selected"]["logical_target_id"] == "B1"
        assert returned["frame"]["selected"]["track_id"] == 100
        assert returned["frame"]["motion"]["status"] == "observed"
        assert returned["frame"]["angular_motion"]["status"] == "available"
        reset = player.control({"action":"seek", "frame_id":0})
        assert reset["frame"]["selected"]["logical_target_id"] == "B1"
        assert reset["frame"]["motion"]["status"] == "warming_up"
        assert reset["session"]["target_selection"]["mode"] == "single_ball"
    finally:
        player.close()


def test_calibrated_viewer_publishes_rates_with_matching_frames_and_withholds_on_loss(project, monkeypatch):
    player=load_ball_player(project,monkeypatch)
    try:
        applied=apply_test_calibration(player)
        assert applied['frame']['angular_motion']['reason']=='warming_up'
        assert applied['session']['calibration']['capture_mode']=='synthetic_fixture'
        for _ in range(2):packet=player.control({'action':'step','delta':1})
        a=packet['frame']['angular_motion']
        assert a['status']=='available' and a['yaw_rate_deg_s']>0
        assert a['timestamp_ms']==packet['frame']['timestamp_ms']
        assert a['calibration_id']==packet['session']['calibration']['sha256']
        assert packet['frame']['yaw_error_rad'] is not None
        same=player.control({'action':'speed','value':.25})
        assert same['frame']['angular_motion']==a
        lost=player.control({'action':'step','delta':1})
        assert lost['frame']['motion']['status']=='predicted'
        assert lost['frame']['selected'] is None
        assert lost['frame']['angular_motion']['yaw_rate_rad_s'] is None
        assert lost['frame']['yaw_error_rad'] is None
        reset=player.control({'action':'seek','frame_id':0})
        assert reset['frame']['angular_motion']['reason']=='warming_up'
        assert reset['session']['calibration'] is not None
    finally:player.close()


def test_calibration_apply_is_transactional_and_clear_restarts_motion(project, monkeypatch):
    player=load_ball_player(project,monkeypatch)
    try:
        initial=apply_test_calibration(player)
        for changes in [{'video_id':'stale-source'}, {'capture_match_confirmed':False},
                        {'focal_mm':12.}, {'capture_mode':'unmatched'},
                        {'calibration':{'schema_version':0}}]:
            with pytest.raises(ValueError):apply_test_calibration(player,**changes)
            assert player.snapshot()['session']['calibration']==initial['session']['calibration']
        cleared=player.control({'action':'clear_calibration','video_id':initial['session']['video_id']})
        assert cleared['session']['calibration'] is None
        assert cleared['frame']['angular_motion']['reason']=='calibration_unavailable'
        assert cleared['frame']['yaw_error_rad'] is None
    finally:player.close()


def test_processing_error_clears_previously_available_angular_output(project, monkeypatch):
    class FailingBackend(MovingBallBackend):
        def process(self, image, timestamp_ms):
            if self.index >= 3:
                raise RuntimeError("Controlled backend failure")
            return super().process(image, timestamp_ms)

    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", lambda config: FailingBackend())
    player = ComparisonEngine(project, auto_load=False)
    try:
        player.control({"action": "load", "mode": "inference", "backend_id": "yunet",
                        "video_id": player.catalog["videos"][0]["id"]})
        apply_test_calibration(player)
        for _ in range(2):
            packet = player.control({"action": "step", "delta": 1})
        assert packet["frame"]["angular_motion"]["status"] == "available"
        with pytest.raises(RuntimeError, match="Controlled backend failure"):
            player.control({"action": "step", "delta": 1})
        error = player.snapshot()
        assert error["session"]["status"] == "error"
        assert error["frame"]["angular_motion"]["reason"] == "processing_error"
        assert error["frame"]["angular_motion"]["yaw_rate_rad_s"] is None
        assert error["frame"]["yaw_error_rad"] is None
    finally:
        player.close()


@pytest.mark.parametrize("change", ["continuous_zoom", "focal_metadata"])
def test_unvalidated_zoom_or_focal_metadata_mismatch_rejects_binding(project, monkeypatch, change):
    if change == "continuous_zoom":
        path = project / "configs/yunet.json"
        config = json.loads(path.read_text())
        config["continuous_zoom"] = True
        path.write_text(json.dumps(config))
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", lambda config: MovingBallBackend())
    player = ComparisonEngine(project, auto_load=False)
    try:
        if change == "focal_metadata":
            player._videos[player.catalog["videos"][0]["id"]]["focal_metadata_mm"] = 60.
        player.control({"action": "load", "mode": "inference", "backend_id": "yunet",
                        "video_id": player.catalog["videos"][0]["id"]})
        with pytest.raises(ValueError, match="zoom|metadata"):
            apply_test_calibration(player)
        assert player.snapshot()["session"]["calibration"] is None
    finally:
        player.close()


@pytest.mark.parametrize("lost", [False, True])
def test_saved_angular_telemetry_is_replayed_but_not_used_for_missing_target(project, lost):
    path = project / "results/face_point_selection_demo/frames.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    saved = {"status": "available", "reference_frame": "camera_relative", "timestamp_ms": 0.,
             "yaw_rate_rad_s": .1, "yaw_rate_deg_s": float(np.degrees(.1))}
    rows[0]["angular_motion"] = saved
    if lost:
        rows[0].update(state="lost", selected=None, target_found=False)
    path.write_text("\n".join(json.dumps(row) for row in rows) + "\n")
    player = ComparisonEngine(project, auto_load=False)
    try:
        result = load_recorded(player)["frame"]["angular_motion"]
        if lost:
            assert result["yaw_rate_rad_s"] is None
        else:
            assert result == saved
        assert [json.loads(line) for line in path.read_text().splitlines()] == rows
    finally:
        player.close()


def test_runtime_calibration_count_and_dimensions_are_not_bypassed(project, monkeypatch):
    player=load_ball_player(project,monkeypatch)
    try:
        for count in [5,8]:
            c=Calibration(width=100,height=60,K=np.array([[100.,0,50],[0,100.,30],[0,0,1]]),distortion=np.zeros(5),rms=.1,
                          focal_mm=25.,capture_mode='synthetic_fixture',usable_image_count=12,per_view_errors=(.1,)*12).to_dict()
            c.update(usable_image_count=count,per_view_errors=[.1]*count)
            with pytest.raises(ValueError,match='10 usable'):apply_test_calibration(player,calibration=c)
        with pytest.raises(ValueError,match='size'):
            c.update(usable_image_count=12,per_view_errors=[.1]*12,width=200)
            apply_test_calibration(player,calibration=c)
        assert player.snapshot()['session']['calibration'] is None
    finally:player.close()


def test_loading_a_source_again_clears_the_calibration_binding(project, monkeypatch):
    player=load_ball_player(project,monkeypatch)
    try:
        apply_test_calibration(player)
        packet=player.control({'action':'load','mode':'inference','backend_id':'yolo26n_ball_bytetrack',
                               'video_id':player.catalog['videos'][0]['id']})
        assert packet['session']['calibration'] is None
        assert packet['frame']['angular_motion']['reason']=='calibration_unavailable'
    finally:player.close()


def test_saved_results_do_not_recalculate_angular_motion(engine):
    packet=load_recorded(engine)
    assert packet['frame']['angular_motion']['reason']=='saved_log_has_no_angular_motion'
    with pytest.raises(ValueError,match='read-only'):apply_test_calibration(engine)


def test_ball_velocity_and_prediction_preserve_observation_based_target(project, monkeypatch):
    (project / "configs/yolo26n_ball_bytetrack.json").write_text(json.dumps({
        "backend": "yolo", "width": 50, "device": "cpu", "classes": [32],
    }))
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", lambda config: MovingBallBackend())
    with_player = ComparisonEngine(project, auto_load=False, display_width=100)
    try:
        packet = with_player.control({"action": "load", "mode": "inference", "backend_id": "yolo26n_ball_bytetrack",
                                     "video_id": with_player.catalog["videos"][0]["id"]})
        assert packet["frame"]["motion"]["speed_px_s"] is None
        for _ in range(2):
            packet = with_player.control({"action": "step", "delta": 1})
        motion = packet["frame"]["motion"]
        assert motion["status"] == "observed"
        assert motion["coordinate_system"] == "source_image_pixels"
        assert motion["velocity_px_s"][0] == pytest.approx(40, abs=8)
        assert abs(motion["velocity_px_s"][1]) < 1
        packet = with_player.control({"action": "step", "delta": 1})
        frame = packet["frame"]
        assert frame["motion"]["status"] == "predicted"
        assert frame["motion"]["age_ms"] == pytest.approx(100)
        assert frame["motion"]["center_px"][0] > 28
        assert frame["motion"]["control_eligible"] is False
        assert frame["selected"] is None and frame["target_found"] is False
        assert frame["state"] == "lost" and frame["yaw_error_rad"] is None
        assert frame["detections"] == []
        unchanged = with_player.control({"action": "speed", "value": .25})
        assert unchanged["frame"]["motion"] == frame["motion"]
        reset = with_player.control({"action": "seek", "frame_id": 0})
        assert reset["frame"]["motion"]["status"] == "warming_up"
        assert reset["frame"]["motion"]["speed_px_s"] is None
    finally:
        with_player.close()


def test_motion_overlay_draws_prediction_only_on_annotated_half():
    image = np.full((100, 160, 3), 20, np.uint8)
    row = {"detections": [], "selected": None, "motion": {
        "status": "predicted", "center_px": [60, 45], "velocity_px_s": [30, 0],
        "speed_px_s": 30, "spread_px": [8, 6], "age_ms": 100,
    }}
    pair = cv2.imdecode(np.frombuffer(render_pair(image, row, 160), np.uint8), cv2.IMREAD_COLOR)
    assert np.max(np.abs(pair[:, :158].astype(int) - 20)) < 8
    prediction_area = pair[25:70, 205:230]
    assert prediction_area.max() > 150
    assert np.array_equal(image, np.full((100, 160, 3), 20, np.uint8))


def test_catalog_resolves_external_inventory_paths_and_skips_bad_runs(project):
    bad = project / "results/broken"
    bad.mkdir()
    (bad / "run.json").write_text("invalid")
    catalog = discover_catalog(project)
    assert len(catalog["runs"]) == len(catalog["videos"]) == 1
    assert catalog["runs"][0]["coverage_frames"] == 3
    assert catalog["videos"][0]["focal_metadata_mm"] == 25
    assert catalog["backends"][0]["device"] == "CPU"
    assert catalog["runs"][0]["device"] == "CPU"


def test_catalog_device_capabilities_do_not_import_torch(project, monkeypatch):
    def reject_import(name):
        raise AssertionError(f"Unexpected import: {name}")
    monkeypatch.setattr("toad_vision.devices.importlib.import_module", reject_import)
    (project / "configs/yolo26n_bytetrack.json").write_text(json.dumps({
        "backend": "yolo", "device": "cuda:1", "width": 50,
    }))
    entries = {item["id"]: item for item in discover_catalog(project)["backends"]}
    assert entries["yunet"]["supported_devices"] == ["cpu"]
    assert entries["yunet"]["default_device"] == "cpu"
    assert entries["yolo26n_bytetrack"]["supported_devices"] == ["auto", "cpu", "cuda", "mps"]
    assert entries["yolo26n_bytetrack"]["default_device"] == "1"


def test_saved_pair_uses_same_frame_and_source_coordinate_boxes(engine):
    packet = load_recorded(engine)
    assert packet["session"]["coverage_frames"] == 3
    assert packet["session"]["total_frames"] == 5
    assert packet["frame"]["frame_id"] == 0
    image = cv2.imdecode(np.frombuffer(base64.b64decode(packet["image_base64"]), np.uint8), cv2.IMREAD_COLOR)
    assert image.shape == (60, 200, 3)
    assert np.max(np.abs(image[45:55, 40:50].astype(int) - image[45:55, 140:150].astype(int))) < 5
    assert packet["frame"]["selected"]["center_px"] == [20, 20]
    assert packet["frame"]["yaw_error_rad"] is None
    assert packet["frame"]["timings"]["source"] == "saved benchmark"


def test_seek_and_step_preserve_frame_identity_and_stop_at_logged_prefix(engine):
    load_recorded(engine)
    packet = engine.control({"action": "seek", "frame_id": 2})
    assert packet["frame"]["frame_id"] == 2
    image = cv2.imdecode(np.frombuffer(base64.b64decode(packet["image_base64"]), np.uint8), cv2.IMREAD_COLOR)
    assert abs(float(image[45:55, 40:50].mean()) - 100) < 4
    packet = engine.control({"action": "step", "delta": 1})
    assert packet["frame"]["frame_id"] == 2
    assert not packet["session"]["playing"]
    with pytest.raises(ValueError):
        engine.control({"action": "seek", "frame_id": 3})
    with pytest.raises(ValueError, match="inference"):
        engine.control({"action": "select_target", "point": [20, 20]})


class FakeBackend:
    def __init__(self):
        self.calls = 0
        self.closed = False

    def process(self, image, timestamp_ms):
        self.calls += 1
        detections = [Detection((5, 5, 15, 15), .9, "face", 1)]
        if self.calls == 1:
            detections.append(Detection((25, 5, 40, 20), .8, "face", 2))
        return BackendResult(detections)

    def close(self):
        self.closed = True


@pytest.mark.parametrize("requested,normalized,actual", [
    (" CPU ", "cpu", "cpu"), ("CUDA:1", "1", "1"),
    (0, "0", "0"), ("mps", "mps", "mps"), ("auto", "auto", "cpu"),
])
def test_inference_device_override_is_private_and_survives_seek(project, monkeypatch, requested, normalized, actual):
    path = project / "configs/yolo26n_bytetrack.json"
    path.write_text(json.dumps({"backend": "yolo", "device": "auto", "width": 50}))
    original = path.read_bytes()
    configs, backends = [], []
    def create(config):
        configs.append(dict(config))
        backend = FakeBackend()
        backend.metadata = {"device": actual}
        backends.append(backend)
        return backend
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", create)
    player = ComparisonEngine(project, auto_load=False)
    try:
        packet = player.control({"action": "load", "mode": "inference", "device": requested,
                                 "video_id": player.catalog["videos"][0]["id"], "backend_id": "yolo26n_bytetrack"})
        assert configs[0]["device"] == normalized
        assert packet["session"]["requested_device"] == normalized
        assert packet["session"]["device"] == {"cpu": "CPU", "0": "CUDA 0", "1": "CUDA 1", "mps": "MPS"}[actual]
        player.control({"action": "step", "delta": 1})
        packet = player.control({"action": "step", "delta": -1})
        assert configs[1]["device"] == normalized and backends[0].closed
        assert packet["session"]["requested_device"] == normalized
        assert path.read_bytes() == original
    finally:
        player.close()


def test_omitted_device_uses_configuration_default(project, monkeypatch):
    (project / "configs/yolo26n_bytetrack.json").write_text(json.dumps({"backend": "yolo", "device": "cuda:1", "width": 50}))
    configs = []
    def create(config):
        configs.append(dict(config))
        backend = FakeBackend()
        backend.metadata = {"device": "1"}
        return backend
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", create)
    player = ComparisonEngine(project, auto_load=False)
    try:
        packet = player.control({"action": "load", "mode": "inference", "video_id": player.catalog["videos"][0]["id"],
                                 "backend_id": "yolo26n_bytetrack"})
        assert configs[0]["device"] == packet["session"]["requested_device"] == "1"
    finally:
        player.close()


def test_face_auto_is_cpu_but_retains_requested_value(engine, monkeypatch):
    configs = []
    def create(config):
        configs.append(dict(config))
        return FakeBackend()
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", create)
    packet = engine.control({"action": "load", "mode": "inference", "device": "auto",
                             "video_id": engine.catalog["videos"][0]["id"], "backend_id": "yunet"})
    assert configs[0]["device"] == "cpu"
    assert packet["session"]["requested_device"] == "auto"
    assert packet["session"]["device"] == "CPU"


@pytest.mark.parametrize("device", ["cuda", "cuda:0", "mps", 0, True, None, [], {}, 1.5, "invalid"])
def test_unsupported_or_malformed_device_preserves_loaded_source(engine, monkeypatch, device):
    backends = []
    def create(config):
        backend = FakeBackend()
        backends.append(backend)
        return backend
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", create)
    command = {"action": "load", "mode": "inference", "video_id": engine.catalog["videos"][0]["id"], "backend_id": "yunet"}
    initial = engine.control(command)
    with pytest.raises(ValueError, match="device|CPU"):
        engine.control({**command, "device": device})
    assert engine.snapshot() == initial
    assert len(backends) == 1 and not backends[0].closed
    assert engine.control({"action": "step", "delta": 1})["frame"]["frame_id"] == 1


@pytest.mark.parametrize("device", ["cpu", "auto", "cuda", None, True])
def test_saved_device_is_historical_and_cannot_be_overridden(engine, device):
    initial = load_recorded(engine)
    assert initial["session"]["requested_device"] == "cpu"
    with pytest.raises(ValueError, match="Saved|saved|recorded"):
        engine.control({"action": "load", "mode": "recorded", "run_id": "face_point_selection_demo", "device": device})
    assert engine.snapshot() == initial


def test_explicit_accelerator_failure_is_visible_and_never_retried_on_cpu(project, monkeypatch):
    (project / "configs/yolo26n_bytetrack.json").write_text(json.dumps({"backend": "yolo", "device": "auto", "width": 50}))
    configs = []
    def create(config):
        configs.append(dict(config))
        raise RuntimeError("Requested CUDA device 0 is unavailable")
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", create)
    player = ComparisonEngine(project, auto_load=False)
    try:
        with pytest.raises(RuntimeError, match="CUDA.*unavailable"):
            player.control({"action": "load", "mode": "inference", "device": "cuda",
                            "video_id": player.catalog["videos"][0]["id"], "backend_id": "yolo26n_bytetrack"})
        assert len(configs) == 1 and configs[0]["device"] == "0"
        assert player.snapshot()["session"]["requested_device"] == "0"
        assert player.snapshot()["session"]["device"] == "Unknown"
    finally:
        player.close()


def test_inference_click_uses_source_pixels_without_rerunning_and_loss_stays_empty(engine, monkeypatch):
    backends = []
    def create(config):
        backend = FakeBackend()
        backends.append(backend)
        return backend
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", create)
    video_id = engine.catalog["videos"][0]["id"]
    packet = engine.control({"action": "load", "mode": "inference", "video_id": video_id, "backend_id": "yunet"})
    assert packet["frame"]["state"] == "ambiguous"
    assert packet["session"]["device"] == "CPU"
    packet = engine.control({"action": "select_target", "point": [60, 20]})
    assert backends[0].calls == 1
    assert packet["frame"]["selected"]["track_id"] == 2
    assert packet["frame"]["selected"]["bbox"] == [50, 10, 80, 40]
    packet = engine.control({"action": "step", "delta": 1})
    assert packet["frame"]["state"] == "lost"
    assert packet["frame"]["selected"] is None
    assert packet["frame"]["yaw_error_rad"] is None
    packet = engine.control({"action": "step", "delta": -1})
    assert backends[0].closed and len(backends) == 2
    assert packet["session"]["tracking_reset_reason"]
    assert packet["frame"]["state"] == "ambiguous"


def test_invalid_controls_and_nonfinite_values_fail_without_changing_frame(engine):
    initial = load_recorded(engine)
    for command in ({"action": "speed", "value": float("nan")},
                    {"action": "load", "mode": "recorded", "run_id": "../../secrets"},
                    {"action": "seek", "frame_id": -1}, {"action": "unknown"}):
        with pytest.raises(ValueError):
            engine.control(command)
    assert engine.snapshot()["frame"]["frame_id"] == initial["frame"]["frame_id"]


def test_saved_run_refuses_source_hash_mismatch(project):
    path = project / "results/face_point_selection_demo/summary.json"
    data = json.loads(path.read_text())
    data["source"]["sha256"] = "0" * 64
    path.write_text(json.dumps(data))
    player = ComparisonEngine(project, auto_load=False)
    try:
        with pytest.raises(RuntimeError, match="SHA-256"):
            load_recorded(player)
        assert player.snapshot()["session"]["status"] == "error"
        assert player.snapshot()["frame"] is None
    finally:
        player.close()


def test_nonfinite_saved_timing_is_excluded_from_catalog(project):
    timing = project / "results/face_point_selection_demo/timings.csv"
    timing.write_text("frame_id,backend_ms,processing_ms\n0,nan,8\n")
    assert discover_catalog(project)["runs"] == []


def test_bad_backend_configuration_becomes_visible_error(engine, monkeypatch):
    def fail(config):
        raise ValueError("Model configuration is invalid")
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", fail)
    with pytest.raises(RuntimeError, match="configuration"):
        engine.control({"action": "load", "mode": "inference", "video_id": engine.catalog["videos"][0]["id"], "backend_id": "yunet"})
    state = engine.snapshot()
    assert state["session"]["status"] == "error" and state["error"]


def test_http_whitelist_bad_json_and_cross_origin_controls(engine):
    load_recorded(engine)
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(engine))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = f"http://127.0.0.1:{server.server_port}"
    try:
        with urllib.request.urlopen(base + "/api/frame") as response:
            assert json.load(response)["frame"]["frame_id"] == 0
        for path in ("/../pyproject.toml", "/config.toml"):
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(base + path)
            assert error.value.code == 404
        for body, headers, code in ((b"bad-json", {"Content-Type": "application/json"}, 400),
                                    (b'{"action":"pause"}', {"Content-Type": "application/json", "Origin": "https://untrusted.example"}, 403)):
            request = urllib.request.Request(base + "/api/control", data=body, headers=headers)
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(request)
            assert error.value.code == code
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_http_device_discovery_is_lazy_and_reports_optional_dependency_failure(engine, monkeypatch):
    calls = []
    def missing(name):
        calls.append(name)
        raise ModuleNotFoundError("No module named 'torch'", name="torch")
    monkeypatch.setattr("toad_vision.devices.importlib.import_module", missing)
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(engine))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = f"http://127.0.0.1:{server.server_port}"
    try:
        with urllib.request.urlopen(base + "/api/catalog") as response:
            assert json.load(response)["backends"]
        assert not calls
        with urllib.request.urlopen(base + "/api/devices") as response:
            payload = json.load(response)
        assert calls == ["torch"] and payload["error"]
        assert next(item for item in payload["devices"] if item["value"] == "cpu")["available"]
        assert engine.snapshot()["session"]["status"] == "empty"
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_http_malformed_device_returns_bad_request_and_preserves_comparison(engine):
    initial = load_recorded(engine)
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(engine))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        body = json.dumps({"action": "load", "mode": "inference", "video_id": engine.catalog["videos"][0]["id"],
                           "backend_id": "yunet", "device": None}).encode()
        request = urllib.request.Request(f"http://127.0.0.1:{server.server_port}/api/control", data=body,
                                         headers={"Content-Type": "application/json"})
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(request)
        assert error.value.code == 400
        assert engine.snapshot() == initial
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_explicit_video_registration_works_without_developer_inventory(project):
    (project / "data/inventory.json").unlink()
    for path in (project / "results").rglob("run.json"):
        path.unlink()
    video = project / "source.avi"
    catalog = discover_catalog(project, video_paths=[video])
    assert len(catalog["videos"]) == 1
    assert catalog["videos"][0]["name"] == "source.avi"
    assert catalog["videos"][0]["total_frames"] == 5
    with pytest.raises(ValueError, match="video|Video|recording"):
        discover_catalog(project, video_paths=[project / "missing.avi"])


def test_explicit_video_can_relocate_verified_saved_source(project):
    from toad_vision.benchmark import sha256_file
    original = project / "source.avi"
    expected = sha256_file(original)
    saved = project / "results/face_point_selection_demo/summary.json"
    data = json.loads(saved.read_text())
    data["source"]["sha256"] = expected
    saved.write_text(json.dumps(data))
    replacement = project / "renamed.avi"
    original.rename(replacement)
    catalog = discover_catalog(project, video_paths=[replacement])
    assert len(catalog["runs"]) == 1
    assert catalog["runs"][0]["source_name"] == "renamed.avi"


def test_explicit_video_takes_priority_over_saved_default(project, monkeypatch):
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", lambda config: FakeBackend())
    player = ComparisonEngine(project, video_paths=[project / "source.avi"])
    try:
        assert player.snapshot()["session"]["mode"] == "inference"
        assert player.snapshot()["frame"]["frame_id"] == 0
    finally:
        player.close()


def test_sports_ball_configuration_has_a_separate_catalog_task(project):
    config = {"backend": "yolo", "model": "models/yolo26n.pt", "classes": [32],
              "tracker": "configs/ball_bytetrack.yaml", "device": "auto"}
    (project / "configs/yolo26n_ball_bytetrack.json").write_text(json.dumps(config))
    catalog = discover_catalog(project)
    ball = next(item for item in catalog["backends"] if item["id"] == "yolo26n_ball_bytetrack")
    assert ball["label"] == "sports ball"


def test_viewer_selection_preserves_appearance_identity_across_new_track(engine, monkeypatch):
    class ReidentifiedBackend:
        def __init__(self):
            self.calls = 0
        def process(self, image, timestamp_ms):
            self.calls += 1
            return BackendResult([Detection((5, 5, 15, 15), .9, "face", self.calls, identity_id=7)])
        def close(self):
            pass
    monkeypatch.setattr("toad_vision.viewer_engine.create_backend", lambda config: ReidentifiedBackend())
    packet = engine.control({"action": "load", "mode": "inference",
                             "video_id": engine.catalog["videos"][0]["id"], "backend_id": "yunet"})
    assert packet["frame"]["selected"]["identity_id"] == 7
    packet = engine.control({"action": "step", "delta": 1})
    assert packet["frame"]["selected"]["track_id"] == 2
    assert packet["frame"]["selected"]["identity_id"] == 7
