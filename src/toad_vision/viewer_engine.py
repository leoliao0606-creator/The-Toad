"""Synchronized original/detection playback and interactive recording inference.

Only the worker owns decoder and model resources. Published image/telemetry
packets are immutable snapshots, so two panels cannot drift to different frames.
"""

import base64
import copy
import csv
from fractions import Fraction
import hashlib
import json
import math
from pathlib import Path, PureWindowsPath
import queue
import threading
import time

import cv2
import numpy as np

from .backends import create_backend
from .angular_motion import estimate_angular_motion, unavailable_angular_motion
from .benchmark import _load_config, _source_detection, sha256_file
from .devices import normalize_device
from .geometry import calibration_from_dict, assert_frame_geometry, pixel_to_yaw
from .motion import TargetMotion
from .motion_overlay import draw_motion
from .photo_calibration import discover_photo_profiles, adapt_photo_estimate, load_photo_bindings, interpolate_photo_fits
from .selection import TargetSelector, create_selector, is_selected_detection
from .types import Detection


BACKENDS = {
    "yunet": ("YuNet + IoU", "face", "CPU"),
    "mediapipe": ("MediaPipe + IoU", "face", "CPU"),
    "yunet_sface": ("YuNet + SFace identity (experimental)", "face", "CPU"),
    "yolo26n_bytetrack": ("YOLO26n + ByteTrack", "person", "CUDA"),
    "yolo26s_botsort": ("YOLO26s + BoT-SORT", "person", "CUDA"),
    "yolo26n_ball_bytetrack": ("YOLO26n + ByteTrack / sports ball", "sports ball", "auto"),
    "yolo26s_ball_botsort": ("YOLO26s + BoT-SORT / sports ball", "sports ball", "auto"),
}


def _fps(value):
    try:
        result = float(Fraction(str(value)))
        return result if math.isfinite(result) and result > 0 else None
    except (ValueError, ZeroDivisionError):
        return None


def _read_rows(path):
    rows = []
    with path.open() as file:
        for line in file:
            if not line.strip():
                continue
            row = json.loads(line)
            if (not isinstance(row, dict) or row.get("frame_id") != len(rows)
                    or not isinstance(row.get("detections"), list)
                    or not math.isfinite(float(row["timestamp_ms"]))):
                raise ValueError("Saved logs must contain a contiguous frame-zero prefix")
            for detection in row["detections"]:
                if (len(detection["bbox"]) != 4 or not all(math.isfinite(float(x)) for x in detection["bbox"])
                        or not isinstance(detection["label"], str)
                        or not math.isfinite(float(detection["confidence"]))
                        or len(detection["center_px"]) != 2
                        or not all(math.isfinite(float(x)) for x in detection["center_px"])):
                    raise ValueError("Malformed saved detection")
            rows.append(row)
    if not rows:
        raise ValueError("Saved run contains no frames")
    return rows


def _backend_id(config):
    name = config.get("backend", "")
    if name == "yolo":
        return PureWindowsPath(config.get("model", "")).stem + "_" + PureWindowsPath(config.get("tracker", "")).stem
    return name


def _device_name(value):
    value = str(value).lower()
    if value == "cpu":
        return "CPU"
    if value == "mps":
        return "MPS"
    if value == "auto":
        return "Auto"
    index = value.removeprefix("cuda:")
    return f"CUDA {index}" if index.isdecimal() else str(value)


def discover_catalog(root: str | Path, *, include_private=False, video_paths=None) -> dict:
    """Discover only known configuration and saved-result files under the project."""
    root = Path(root).resolve()
    videos, runs, backends = {}, [], []

    def add_video(path, metadata):
        path = Path(path).resolve()
        if not path.is_file():
            raise ValueError("Video source is missing")
        identifier = hashlib.sha256(str(path).encode()).hexdigest()[:16]
        if identifier not in videos:
            width, height = int(metadata["width"]), int(metadata["height"])
            fps = _fps(metadata.get("avg_frame_rate", metadata.get("nominal_fps")))
            total = int(metadata.get("frame_count", metadata.get("declared_frame_count", 0)) or 0)
            if width <= 0 or height <= 0 or fps is None or total <= 0:
                raise ValueError("Video lacks usable geometry, FPS or frame count")
            videos[identifier] = {
                "id": identifier, "name": path.name, "width": width, "height": height,
                "fps": fps, "total_frames": total, "focal_metadata_mm": metadata.get("focal_mm"),
                "_path": path, "_sha256": metadata.get("sha256"),
            }
        elif (videos[identifier]["width"], videos[identifier]["height"]) == (metadata.get("width"), metadata.get("height")):
            # Explicit --video probing has no lens metadata; enrich the same known source from inventory.
            for destination, source_key in (("focal_metadata_mm", "focal_mm"), ("_sha256", "sha256")):
                if videos[identifier].get(destination) is None and metadata.get(source_key) is not None:
                    videos[identifier][destination] = metadata[source_key]
        return identifier

    for supplied in video_paths or []:
        path = Path(supplied).expanduser().resolve()
        if not path.is_file():
            raise ValueError(f"Video does not exist: {path}")
        capture = cv2.VideoCapture(str(path))
        try:
            if not capture.isOpened():
                raise ValueError(f"Video cannot be decoded: {path}")
            metadata = {
                "width": int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
                "height": int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                "nominal_fps": capture.get(cv2.CAP_PROP_FPS),
                "frame_count": int(capture.get(cv2.CAP_PROP_FRAME_COUNT)),
                "sha256": None,
            }
            add_video(path, metadata)
        finally:
            capture.release()

    inventory = root / "data/inventory.json"
    if inventory.is_file():
        try:
            for item in json.loads(inventory.read_text()).get("clips", []):
                try:
                    add_video(inventory.parent / item["file"], item)
                except (ValueError, KeyError, TypeError, OSError):
                    continue
        except (ValueError, OSError):
            pass
    for identifier, (name, label, device) in BACKENDS.items():
        config = root / "configs" / f"{identifier}.json"
        if config.is_file():
            try:
                configuration = json.loads(config.read_text())
                if not isinstance(configuration, dict):
                    continue
                yolo = configuration.get("backend") == "yolo"
                default_device = normalize_device(configuration.get("device", "auto" if yolo else "cpu"))
                backends.append({
                    "id": identifier, "name": name, "label": label, "device": _device_name(default_device),
                    "supported_devices": ["auto", "cpu", "cuda", "mps"] if yolo else ["cpu"],
                    "default_device": default_device, "_config": config,
                })
            except (ValueError, TypeError, OSError):
                continue
    for manifest in sorted((root / "results").rglob("run.json")):
        folder = manifest.parent
        try:
            run = json.loads(manifest.read_text())
            summary = json.loads((folder / "summary.json").read_text())
            if run.get("status") != "complete" or summary.get("status") != "complete":
                continue
            source = summary.get("source", run.get("source", {}))
            source_path = Path(run.get("source_video", source.get("path", "")))
            if not source_path.is_file():
                known = None
                if source.get("sha256"):
                    for registered in videos.values():
                        if registered["_sha256"] is None:
                            registered["_sha256"] = sha256_file(registered["_path"])
                        if registered["_sha256"] == source["sha256"]:
                            known = registered
                            break
                if known is None:
                    continue
                source_path = known["_path"]
            video_id = add_video(source_path, source)
            rows = _read_rows(folder / "frames.jsonl")
            if len(rows) > videos[video_id]["total_frames"]:
                continue
            config = run.get("config", summary.get("config", {}))
            backend_id = _backend_id(config)
            backend_name, label, _ = BACKENDS.get(backend_id, (backend_id or "Recorded backend", "unknown", "unknown"))
            times = {}
            timing_file = folder / "timings.csv"
            if timing_file.is_file():
                with timing_file.open() as stream:
                    for timing in csv.DictReader(stream):
                        times[int(timing["frame_id"])] = {
                            key: float(timing[key]) if timing.get(key) else None
                            for key in ("backend_ms", "processing_ms")
                        }
                        if any(value is not None and (not math.isfinite(value) or value < 0)
                               for value in times[int(timing["frame_id"])].values()):
                            raise ValueError("Saved timing must be finite and nonnegative")
            runs.append({
                "id": folder.relative_to(root / "results").as_posix(),
                "name": folder.relative_to(root / "results").as_posix().replace("__", " / "),
                "video_id": video_id, "backend_id": backend_id,
                "source_name": videos[video_id]["name"], "backend_name": backend_name, "label": label,
                "device": _device_name(summary.get("backend_metadata", {}).get("device", config.get("device", "cpu"))),
                "requested_device": normalize_device(config.get("device", "auto" if config.get("backend") == "yolo" else "cpu")),
                "coverage_frames": len(rows), "total_frames": videos[video_id]["total_frames"],
                "fps": videos[video_id]["fps"], "_rows": rows, "_times": times,
                "_source_sha256": source.get("sha256"),
            })
        except (ValueError, KeyError, TypeError, OSError, OverflowError):
            continue
    result = {"videos": list(videos.values()), "runs": runs, "backends": backends,
              "photo_calibrations": discover_photo_profiles(root)}
    if include_private:
        return result
    return {key: [{k: v for k, v in item.items() if not k.startswith("_")} for item in items]
            for key, items in result.items()}


def render_pair(image: np.ndarray, row: dict, display_width: int) -> bytes:
    """Encode two views of one source image; the left side is unannotated."""
    source_height, source_width = image.shape[:2]
    width = min(display_width, source_width)
    height = max(1, round(source_height * width / source_width))
    original = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
    annotated = original.copy()
    sx, sy = width / source_width, height / source_height
    cv2.line(annotated, (width // 2, 0), (width // 2, height - 1), (110, 120, 110), 1)
    cv2.drawMarker(annotated, (width // 2, height // 2), (220, 225, 220), cv2.MARKER_CROSS, 12, 1)
    selected = row.get("selected")
    for item in row.get("detections", []):
        chosen = is_selected_detection(item, selected)
        color = (80, 230, 170) if chosen else (80, 190, 250)
        x1, y1, x2, y2 = item["bbox"]
        first, last = (round(x1 * sx), round(y1 * sy)), (round(x2 * sx), round(y2 * sy))
        cv2.rectangle(annotated, first, last, color, 2)
        appearance = f' P{item["identity_id"]}' if item.get("identity_id") is not None else ""
        track = item["track_id"] if item.get("track_id") is not None else "?"
        text = f'{item["label"]} T{track}{appearance}  {item["confidence"]:.2f}'
        cv2.putText(annotated, text, (max(0, first[0]), max(14, first[1] - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, .43, color, 1, cv2.LINE_AA)
    if selected is not None:
        x, y = selected["center_px"]
        cv2.circle(annotated, (round(x * sx), round(y * sy)), 4, (80, 230, 170), -1)
    draw_motion(annotated, row.get("motion"), scale_x=sx, scale_y=sy)
    encoded, jpeg = cv2.imencode(".jpg", np.concatenate((original, annotated), axis=1),
                                 [cv2.IMWRITE_JPEG_QUALITY, 86])
    if not encoded:
        raise RuntimeError("Could not encode the comparison frame")
    return jpeg.tobytes()


class ComparisonEngine:
    """One serialized playback worker with atomic frame and telemetry publication."""

    def __init__(self, root: str | Path, *, auto_load=True, display_width=960, video_paths=None):
        self.root = Path(root).resolve()
        self.display_width = int(display_width)
        if self.display_width < 1:
            raise ValueError("Display width must be positive")
        self._catalog = discover_catalog(self.root, include_private=True, video_paths=video_paths)
        self.catalog = {key: [{k: v for k, v in item.items() if not k.startswith("_")} for item in items]
                        for key, items in self._catalog.items()}
        self._videos = {v["id"]: v for v in self._catalog["videos"]}
        self._runs = {v["id"]: v for v in self._catalog["runs"]}
        self._backends = {v["id"]: v for v in self._catalog["backends"]}
        self._photo_profiles = {v["id"]: v for v in self._catalog["photo_calibrations"]}
        self._photo_bindings = load_photo_bindings(self.root)
        self._disabled_photo_bindings = set()
        self._condition = threading.Condition()
        self._commands = queue.Queue()
        self._closed = False
        self._capture = self._backend = None
        self._raw = self._row = None
        self._selector = TargetSelector()
        self._motion = TargetMotion()
        self._calibration = None
        self._calibration_id = None
        self._last_backend_timestamp = -1
        self._last_video_timestamp = -1.
        self._next_source_frame = 0
        self._checked_sources = {}
        self._previous_opencv_threads = cv2.getNumThreads()
        self._session = {
            "mode": "recorded", "status": "empty", "playing": False, "speed": 1.,
            "run_id": None, "video_id": None, "backend_id": None,
            "width": 0, "height": 0, "fps": 0, "total_frames": 0, "coverage_frames": 0,
            "source_name": "No source", "backend_name": "No backend", "label": "unknown",
            "device": "Unknown", "requested_device": None,
            "tracking_reset_reason": None, "selection_mode": "recorded",
            "calibration": None,
            "calibration_notice": None,
            "target_selection": None,
        }
        self._packet = {"revision": 0, "image_base64": None, "frame": None,
                        "session": dict(self._session), "error": None}
        self._error = None
        self._deadline = time.monotonic()
        self._thread = threading.Thread(target=self._loop, name="toad-comparison", daemon=True)
        self._thread.start()
        if auto_load and video_paths and self._videos and self._backends:
            backend_id = "yunet" if "yunet" in self._backends else next(iter(self._backends))
            self.control({"action": "load", "mode": "inference", "video_id": next(iter(self._videos)), "backend_id": backend_id})
        elif auto_load and self._runs:
            preferred = "face_point_selection_demo" if "face_point_selection_demo" in self._runs else next(iter(self._runs))
            self.control({"action": "load", "mode": "recorded", "run_id": preferred})

    def snapshot(self, *, after: int | None = None, timeout: float = 1.) -> dict:
        with self._condition:
            if after is not None and self._packet["revision"] <= after and not self._closed:
                self._condition.wait_for(lambda: self._packet["revision"] > after or self._closed, timeout)
            return copy.deepcopy(self._packet)

    def close(self):
        self._closed = True
        self._commands.put(None)
        with self._condition:
            self._condition.notify_all()
        self._thread.join(timeout=8)
        if not self._thread.is_alive():
            cv2.setNumThreads(self._previous_opencv_threads)

    def control(self, command: dict) -> dict:
        if self._closed:
            raise ValueError("Viewer has closed")
        if not isinstance(command, dict) or not isinstance(command.get("action"), str):
            raise ValueError("Control requires an action")
        completed, outcome = threading.Event(), {}
        self._commands.put((dict(command), completed, outcome))
        if not completed.wait(30):
            return self.snapshot()
        if "error" in outcome:
            raise outcome["error"]
        return self.snapshot()

    def _publish(self, *, render=False, clear=False):
        if self._row is not None and self._session["status"] == "error":
            self._row["angular_motion"] = unavailable_angular_motion(
                self._row["timestamp_ms"], "processing_error", self._calibration_id)
            self._row["yaw_error_rad"] = None
        image_base64 = self._packet["image_base64"]
        if clear:
            image_base64 = None
        elif render and self._raw is not None and self._row is not None:
            image_base64 = base64.b64encode(render_pair(self._raw, self._row, self.display_width)).decode("ascii")
        with self._condition:
            self._packet = {"revision": self._packet["revision"] + 1,
                            "image_base64": image_base64, "frame": copy.deepcopy(self._row),
                            "session": dict(self._session), "error": self._error}
            self._condition.notify_all()

    def _close_source(self):
        if self._capture is not None:
            self._capture.release()
            self._capture = None
        if self._backend is not None:
            self._backend.close()
            self._backend = None

    def _new_backend(self):
        if self._backend is not None:
            self._backend.close()
            self._backend = None
        self._backend = create_backend(self._config)
        self._session["device"] = _device_name(getattr(self._backend, "metadata", {}).get("device", self._config.get("device", "cpu")))
        self._selector = create_selector(self._config)
        self._session["target_selection"] = self._selector.metadata
        self._motion.reset()
        self._session["selection_mode"] = "auto"
        self._last_backend_timestamp = -1
        self._last_video_timestamp = -1.

    def _load(self, command):
        mode = command.get("mode")
        if mode == "recorded":
            if "device" in command:
                raise ValueError("Saved results use their historical device; use fresh inference to change devices")
            if not isinstance(command.get("run_id"), str):
                raise ValueError("Recorded run ID must be a string")
            run = self._runs.get(command.get("run_id"))
            if run is None:
                raise ValueError("Unknown recorded run")
            video = self._videos[run["video_id"]]
        elif mode == "inference":
            if not isinstance(command.get("video_id"), str) or not isinstance(command.get("backend_id"), str):
                raise ValueError("Video and backend IDs must be strings")
            video = self._videos.get(command.get("video_id"))
            backend = self._backends.get(command.get("backend_id"))
            if video is None or backend is None:
                raise ValueError("Unknown video or backend")
            configuration = copy.deepcopy(_load_config(backend["_config"]))
            create_selector(configuration)
            yolo = configuration.get("backend") == "yolo"
            requested_device = normalize_device(command["device"] if "device" in command
                                                else configuration.get("device", "auto" if yolo else "cpu"))
            if not yolo and requested_device not in {"auto", "cpu"}:
                raise ValueError("Face backends currently support CPU only")
            configuration["device"] = requested_device if yolo else "cpu"
            threads = configuration.get("opencv_threads", self._previous_opencv_threads)
            if type(threads) is not int or threads <= 0:
                raise ValueError("OpenCV thread count must be positive")
        else:
            raise ValueError("Mode must be recorded or inference")
        self._close_source()
        self._calibration = self._calibration_id = None
        self._raw = self._row = None
        self._error = None
        self._session.update({
            "mode": mode, "status": "loading", "playing": False,
            "run_id": run["id"] if mode == "recorded" else None,
            "video_id": video["id"], "width": video["width"], "height": video["height"],
            "fps": video["fps"], "total_frames": video["total_frames"],
            "coverage_frames": run["coverage_frames"] if mode == "recorded" else video["total_frames"],
            "source_name": video["name"], "focal_metadata_mm": video["focal_metadata_mm"],
            "backend_id": run["backend_id"] if mode == "recorded" else backend["id"],
            "backend_name": run["backend_name"] if mode == "recorded" else backend["name"],
            "label": run["label"] if mode == "recorded" else backend["label"],
            "device": run["device"] if mode == "recorded" else "Unknown",
            "requested_device": run["requested_device"] if mode == "recorded" else requested_device,
            "tracking_reset_reason": None, "selection_mode": "recorded" if mode == "recorded" else "auto",
            "calibration": None,
            "calibration_notice": None,
            "target_selection": None,
        })
        self._publish(clear=True)
        if mode == "recorded" and run["_source_sha256"]:
            stat = video["_path"].stat()
            key = (video["_path"], stat.st_mtime_ns, stat.st_size)
            if key not in self._checked_sources:
                self._checked_sources[key] = sha256_file(video["_path"])
            if self._checked_sources[key] != run["_source_sha256"]:
                raise RuntimeError("Source SHA-256 differs from the saved run; refusing a mismatched comparison")
        self._capture = cv2.VideoCapture(str(video["_path"]))
        if not self._capture.isOpened():
            raise RuntimeError("Could not open the selected recording")
        if (int(self._capture.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self._capture.get(cv2.CAP_PROP_FRAME_HEIGHT))) != (video["width"], video["height"]):
            raise RuntimeError("Recording geometry differs from its inventory")
        self._next_source_frame = 0
        if mode == "recorded":
            self._run = run
        else:
            self._config = configuration
            cv2.setNumThreads(threads)
            self._session["inference_width"] = self._config.get("width", 640)
            self._session["opencv_threads"] = threads
            self._new_backend()
            self._session["device"] = _device_name(getattr(self._backend, "metadata", {}).get("device", self._config.get("device", "cpu")))
            self._auto_bind_photo_estimate(video)
        self._session["status"] = "paused"
        self._render_frame(0)

    def _render_frame(self, index: int):
        started = time.perf_counter()
        if self._next_source_frame != index:
            if not self._capture.set(cv2.CAP_PROP_POS_FRAMES, index):
                raise RuntimeError("Decoder cannot seek to the requested frame")
        decode_start = time.perf_counter()
        ok, image = self._capture.read()
        decode_ms = (time.perf_counter() - decode_start) * 1000
        if not ok:
            raise RuntimeError(f"Frame {index} could not be decoded")
        self._next_source_frame = index + 1
        self._raw = image
        if self._session["mode"] == "recorded":
            row = copy.deepcopy(self._run["_rows"][index])
            if row.get("selected") is None or row.get("state") != "tracking":
                row["angular_motion"] = unavailable_angular_motion(row["timestamp_ms"], "no_selected_observation")
            else:
                row.setdefault("angular_motion", unavailable_angular_motion(row["timestamp_ms"], "saved_log_has_no_angular_motion"))
            times = self._run["_times"].get(index, {})
            row["timings"] = {"backend_ms": times.get("backend_ms"),
                              "processing_ms": times.get("processing_ms", row.get("processing_latency_ms")),
                              "source": "saved benchmark"}
        else:
            timestamp = float(self._capture.get(cv2.CAP_PROP_POS_MSEC))
            if not math.isfinite(timestamp) or timestamp < 0 or timestamp <= self._last_video_timestamp:
                timestamp = index * 1000 / self._session["fps"]
                timestamp_source = "frame_index_over_nominal_fps"
            else:
                timestamp_source = "opencv_pos_msec"
            self._last_video_timestamp = timestamp
            input_width = int(self._config.get("width", 640))
            if input_width <= 0:
                raise ValueError("Inference width must be positive")
            input_height = max(1, round(image.shape[0] * input_width / image.shape[1]))
            model_image = cv2.resize(image, (input_width, input_height), interpolation=cv2.INTER_AREA)
            backend_timestamp = max(round(timestamp), self._last_backend_timestamp + 1)
            backend_start = time.perf_counter()
            result = self._backend.process(model_image, backend_timestamp)
            backend_ms = (time.perf_counter() - backend_start) * 1000
            self._last_backend_timestamp = backend_timestamp
            detections = [_source_detection(d, input_width / image.shape[1], input_height / image.shape[0])
                          for d in result.detections]
            row = {"frame_id": index, "timestamp_ms": timestamp, "timestamp_source": timestamp_source,
                   "detections": detections, "calibration_status": "unavailable", "yaw_error_rad": None,
                   "timings": {"backend_ms": backend_ms, "processing_ms": None, "decode_ms": decode_ms,
                               "source": "current viewer",
                               "scope": "Decode, inference and viewer preparation; not sensor-to-output latency."}}
            self._apply_selection(row)
            row["timings"]["processing_ms"] = (time.perf_counter() - started) * 1000
        row["sensor_to_output_latency_ms"] = None
        row["target_found"] = row.get("selected") is not None
        self._row = row
        self._publish(render=True)

    def _apply_selection(self, row):
        items = [Detection(tuple(d["bbox"]), d["confidence"], d["label"], d.get("track_id"),
                           identity_id=d.get("identity_id"), logical_target_id=d.get("logical_target_id"))
                 for d in row["detections"]]
        selection = self._selector.select(items)
        row["state"] = selection.state
        row["selected"] = (_source_detection(selection.detection, 1., 1.)
                           if selection.detection is not None else None)
        row["yaw_error_rad"] = None
        row["target_found"] = selection.detection is not None
        row["motion"] = self._motion.update(row["timestamp_ms"], row["selected"],
                                             (self._session["width"], self._session["height"]))
        self._apply_geometry(row)

    def _apply_geometry(self, row):
        row["calibration_status"] = ("approximate_photo_fixed_focal" if self._calibration
                                     and self._calibration.is_approximate
                                     else "measured_fixed_focal" if self._calibration else "unavailable")
        row["focal_mm"] = self._calibration.focal_mm if self._calibration else None
        row["capture_mode"] = self._calibration.capture_mode if self._calibration else None
        row["yaw_error_rad"] = None
        if self._calibration is not None and row.get("selected") is not None:
            try:
                row["yaw_error_rad"] = pixel_to_yaw(*row["selected"]["center_px"], self._calibration)
            except (ValueError, cv2.error):
                pass
        row["angular_motion"] = estimate_angular_motion(
            row["timestamp_ms"], row.get("selected"), row.get("motion"),
            self._calibration, self._calibration_id,
            continuous_zoom=self._config.get("continuous_zoom", False))

    def _set_calibration(self, command):
        """Bind an operator-confirmed fixed capture state to this loaded source."""
        if self._session["mode"] != "inference":
            raise ValueError("Use Run model to apply calibration; saved runs are read-only")
        if command.get("video_id") != self._session["video_id"]:
            raise ValueError("The source changed; confirm calibration for the current video")
        if command["action"] == "set_calibration":
            if command.get("capture_match_confirmed") is not True:
                raise ValueError("Confirm fixed focal length, focus, stabilization and capture-mode match")
            if self._config.get("continuous_zoom"):
                raise ValueError("Fixed-focal calibration cannot be applied during continuous zoom")
            data = command.get("calibration")
            calibration = calibration_from_dict(data, command.get("focal_mm"), command.get("capture_mode"))
            assert_frame_geometry(calibration, self._session["width"], self._session["height"], command.get("capture_mode"))
            focal = self._session.get("focal_metadata_mm")
            if focal is not None and not math.isclose(calibration.focal_mm, float(focal), abs_tol=1e-6, rel_tol=0):
                raise ValueError("Calibration focal length differs from the source metadata snapshot")
            try:
                encoded = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
            except (TypeError, ValueError) as error:
                raise ValueError("Calibration must contain finite JSON values") from error
            fingerprint = hashlib.sha256(encoded).hexdigest()
            info = {"name": str(command.get("name", "Calibration"))[:120], "sha256": fingerprint,
                    "hash_scope": "canonical_uploaded_json",
                    "focal_mm": calibration.focal_mm, "capture_mode": calibration.capture_mode,
                    "capture_match": "operator_confirmed_fixed_state", "video_id": self._session["video_id"]}
        else:
            calibration = fingerprint = info = None
            self._disabled_photo_bindings.add(self._session["video_id"])
        # All validation precedes mutation: a rejected upload retains the last valid binding.
        self._calibration, self._calibration_id = calibration, fingerprint
        self._session.update(calibration=info, playing=False, status="paused")
        self._session["calibration_notice"] = None
        self._motion.reset()
        self._apply_selection(self._row)
        self._publish(render=True)

    def _photo_estimate(self, profile_id, mapping, *, origin):
        if self._config.get("continuous_zoom"):
            raise ValueError("Fixed photo estimates cannot compensate configured continuous zoom")
        if not isinstance(profile_id, str):
            raise ValueError("Choose a local photo calibration profile")
        profile = self._photo_profiles.get(profile_id)
        if profile is None:
            raise ValueError("Unknown local photo calibration profile")
        focal = self._session.get("focal_metadata_mm")
        if "_endpoints" in profile:
            data = interpolate_photo_fits(*profile["_endpoints"], focal)
        else:
            if focal is not None and not math.isclose(profile["focal_mm"], float(focal), abs_tol=1e-6, rel_tol=0):
                raise ValueError("Photo endpoint focal length differs from the video's metadata snapshot")
            data = profile["_data"]
        calibration, info = adapt_photo_estimate(data, width=self._session["width"],
                                                height=self._session["height"], mapping=mapping)
        info.update(name=profile["name"], profile_id=profile_id, video_id=self._session["video_id"], origin=origin)
        if "_artifact_sha256" in profile:
            info["artifact_sha256"] = profile["_artifact_sha256"]
        else:
            info["endpoint_artifact_sha256"] = profile["_endpoint_artifact_sha256"]
        return calibration, info

    def _auto_bind_photo_estimate(self, video):
        if video["id"] in self._disabled_photo_bindings:
            return
        for binding in self._photo_bindings:
            if binding["video_name"] != video["name"]:
                continue
            stat = video["_path"].stat()
            key = (video["_path"], stat.st_mtime_ns, stat.st_size)
            if key not in self._checked_sources:
                self._checked_sources[key] = sha256_file(video["_path"])
            if self._checked_sources[key] != binding["source_sha256"]:
                self._session["calibration_notice"] = "Photo estimate not applied: configured source SHA-256 differs."
                continue
            try:
                calibration, info = self._photo_estimate(binding["profile_id"], binding["mapping"],
                                                        origin="configured_source_hash_binding")
            except ValueError as error:
                self._session["calibration_notice"] = str(error)
                return
            info["source_video_sha256"] = self._checked_sources[key]
            self._calibration, self._calibration_id = calibration, info["sha256"]
            self._session["calibration"] = info
            return
        if self._session["calibration_notice"] is None:
            self._session["calibration_notice"] = "No automatic photo estimate is configured for this recording."

    def _set_photo_estimate(self, command):
        if self._session["mode"] != "inference":
            raise ValueError("Use Run model to apply photo estimates; saved runs are read-only")
        if command.get("video_id") != self._session["video_id"]:
            raise ValueError("The source changed; choose the photo estimate for the current video")
        calibration, info = self._photo_estimate(command.get("profile_id"), command.get("mapping", "center_crop"),
                                                origin="operator_photo_estimate_selection")
        self._calibration, self._calibration_id = calibration, info["sha256"]
        self._session.update(calibration=info, calibration_notice=None, playing=False, status="paused")
        self._disabled_photo_bindings.discard(self._session["video_id"])
        self._motion.reset()
        self._apply_selection(self._row)
        self._publish(render=True)

    def _command(self, command):
        action = command["action"]
        if action == "load":
            self._load(command)
            return
        if self._row is None:
            raise ValueError("Load a recording first")
        if action in {"set_calibration", "clear_calibration"}:
            self._set_calibration(command)
            return
        if action == "set_photo_estimate":
            self._set_photo_estimate(command)
            return
        if action == "play":
            if self._row["frame_id"] == self._session["coverage_frames"] - 1:
                self._seek(0)
            self._session.update(playing=True, status="playing")
            self._deadline = time.monotonic() + 1 / self._session["fps"] / self._session["speed"]
        elif action == "pause":
            self._session.update(playing=False, status="paused")
        elif action in {"step", "seek"}:
            if action == "step":
                delta = command.get("delta")
                if type(delta) is not int or delta not in {-1, 1}:
                    raise ValueError("Step delta must be -1 or 1")
                index = max(0, min(self._session["coverage_frames"] - 1, self._row["frame_id"] + delta))
            else:
                index = command.get("frame_id")
            if type(index) is not int or not 0 <= index < self._session["coverage_frames"]:
                raise ValueError("Requested frame is outside processed coverage")
            self._session.update(playing=False, status="paused")
            self._seek(index)
            return
        elif action == "speed":
            value = command.get("value")
            if not isinstance(value, (int, float)) or isinstance(value, bool) or value not in {.25, .5, 1., 2.}:
                raise ValueError("Playback speed must be 0.25, 0.5, 1 or 2")
            self._session["speed"] = float(value)
        elif action in {"select_target", "clear_target"}:
            if self._session["mode"] != "inference":
                raise ValueError("Use fresh inference to select a target; saved results are read-only")
            if action == "select_target":
                clicked_frame = command.get("frame_id")
                if clicked_frame is not None and clicked_frame != self._row["frame_id"]:
                    raise ValueError("The displayed frame changed; pause playback and select the target again")
                point = command.get("point")
                if (not isinstance(point, list) or len(point) != 2
                        or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in point)
                        or not 0 <= point[0] < self._session["width"] or not 0 <= point[1] < self._session["height"]):
                    raise ValueError("Target point must be inside original source pixels")
                self._selector = create_selector(self._config, point=tuple(point))
                self._session["selection_mode"] = "interactive"
            else:
                self._selector = create_selector(self._config)
                self._session["selection_mode"] = "auto"
            self._session["target_selection"] = self._selector.metadata
            self._motion.reset()
            self._apply_selection(self._row)
            self._publish(render=True)
            return
        else:
            raise ValueError(f"Unknown control action: {action}")
        self._publish()

    def _seek(self, index):
        if index == self._row["frame_id"]:
            self._publish()
            return
        sequential = index == self._row["frame_id"] + 1
        if self._session["mode"] == "inference" and not sequential:
            self._session["tracking_reset_reason"] = "Tracking and the appearance gallery restarted after a non-sequential seek; IDs are new hypotheses."
            self._new_backend()
        self._render_frame(index)

    def _loop(self):
        try:
            while not self._closed:
                delay = max(0., self._deadline - time.monotonic()) if self._session["playing"] else .2
                try:
                    item = self._commands.get(timeout=min(delay, .2))
                except queue.Empty:
                    if self._session["playing"] and time.monotonic() >= self._deadline:
                        try:
                            index = self._row["frame_id"] + 1
                            if index >= self._session["coverage_frames"]:
                                self._session.update(playing=False, status="ended")
                                self._publish()
                            else:
                                self._render_frame(index)
                                self._deadline = max(self._deadline + 1 / self._session["fps"] / self._session["speed"], time.monotonic())
                        except Exception as error:
                            self._session.update(playing=False, status="error")
                            self._error = f"{type(error).__name__}: {error}"
                            self._publish()
                    continue
                if item is None:
                    break
                command, completed, outcome = item
                try:
                    self._command(command)
                except ValueError as error:
                    if self._session["status"] == "loading":
                        self._session.update(playing=False, status="error")
                        self._error = f"ValueError: {error}"
                        self._publish()
                        self._close_source()
                        outcome["error"] = RuntimeError(self._error)
                    else:
                        outcome["error"] = error
                except Exception as error:
                    self._session.update(playing=False, status="error")
                    self._error = f"{type(error).__name__}: {error}"
                    self._publish()
                    outcome["error"] = RuntimeError(self._error)
                finally:
                    completed.set()
        finally:
            self._close_source()
