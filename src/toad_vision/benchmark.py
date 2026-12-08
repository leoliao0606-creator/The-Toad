"""Reproducible offline replay; processing time is not physical camera latency."""

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import platform
import subprocess
import sys
from time import perf_counter

import cv2
import numpy as np
import psutil

from .backends import create_backend
from .angular_motion import estimate_angular_motion
from .metrics import evaluate_quality, load_annotations, operational_metrics
from .motion import TargetMotion
from .motion_overlay import draw_motion
from .selection import create_selector, is_selected_detection
from .video import VideoSource


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _json_write(path: Path, value: dict):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def _command_output(command: list[str]) -> str | None:
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=5, check=False)
        return result.stdout.strip() if result.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired):
        return None


def environment_snapshot() -> dict:
    return {
        "python": sys.version,
        "platform": platform.platform(),
        "logical_cpu_count": psutil.cpu_count(),
        "opencv_threads": cv2.getNumThreads(),
        "physical_cpu_count": psutil.cpu_count(logical=False),
        "memory_total_bytes": psutil.virtual_memory().total,
        "versions": {dist.metadata["Name"]: dist.version for dist in importlib.metadata.distributions()
                     if dist.metadata.get("Name")},
        "nvidia_smi": _command_output([
            "nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"]),
        "git_revision": _command_output(["git", "rev-parse", "HEAD"]),
        "git_dirty_files": _command_output(["git", "status", "--porcelain"]),
    }


def _code_hashes() -> dict:
    package = Path(__file__).resolve().parent
    result = {f"toad_vision/{path.relative_to(package)}": sha256_file(path)
              for path in sorted(package.rglob("*.py"))}
    pyproject = package.parents[1] / "pyproject.toml"
    if pyproject.is_file():
        result["pyproject.toml"] = sha256_file(pyproject)
    return result


def _load_config(config: dict | str | Path) -> dict:
    if isinstance(config, dict):
        loaded = dict(config)
        base = Path.cwd()
    else:
        path = Path(config)
        loaded = json.loads(path.read_text())
        base = path.resolve().parent
    if not isinstance(loaded, dict):
        raise ValueError("Backend config must be a JSON object")
    for field in ("model", "tracker", "reid_model"):
        if field in loaded and isinstance(loaded[field], str):
            candidate = Path(loaded[field])
            for resolved in (base / candidate, base.parent / candidate, candidate):
                if resolved.is_file():
                    loaded[field] = str(resolved.resolve())
                    break
    return loaded


def _source_detection(detection, scale_x: float, scale_y: float) -> dict:
    box = detection.bbox
    restored = [float(box[0] / scale_x), float(box[1] / scale_y),
                float(box[2] / scale_x), float(box[3] / scale_y)]
    restored_detection = {
        "bbox": restored,
        "center_px": [(restored[0] + restored[2]) / 2, (restored[1] + restored[3]) / 2],
        "confidence": float(detection.confidence),
        "label": detection.label,
        "track_id": int(detection.track_id) if detection.track_id is not None else None,
        "identity_id": int(detection.identity_id) if getattr(detection, "identity_id", None) is not None else None,
    }
    if detection.logical_target_id is not None:
        restored_detection["logical_target_id"] = detection.logical_target_id
    return restored_detection


def _gpu_snapshot() -> str | None:
    return _command_output([
        "nvidia-smi", "--query-gpu=index,name,memory.used,memory.total,utilization.gpu,temperature.gpu,power.draw",
        "--format=csv,noheader,nounits"])


def _draw_overlay(frame, detections, selected, state, yaw, frame_id, timestamp_ms, backend_ms, processing_ms,
                  motion=None, *, scale_x=1., scale_y=1.):
    image = frame.copy()
    height, width = image.shape[:2]
    cv2.line(image, (width // 2, 0), (width // 2, height - 1), (128, 128, 128), 1)
    cv2.drawMarker(image, (width // 2, height // 2), (255, 255, 255), cv2.MARKER_CROSS, 12, 1)
    for item in detections:
        x1, y1, x2, y2 = (round(value) for value in item["bbox"])
        chosen = is_selected_detection(item, selected)
        color = (0, 255, 0) if chosen else (0, 190, 255)
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        identity = f' P{item["identity_id"]}' if item.get("identity_id") is not None else ""
        track = item["track_id"] if item.get("track_id") is not None else "?"
        cv2.putText(image, f'{item["label"]} T{track}{identity} {item["confidence"]:.2f}',
                    (max(0, x1), max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    angle_text = "uncalibrated" if yaw is None else f"yaw={yaw:+.4f} rad"
    if selected is not None:
        cv2.circle(image, tuple(round(value) for value in selected["center_px"]), 4, (0, 255, 0), -1)
    draw_motion(image, motion, scale_x=scale_x, scale_y=scale_y)
    cv2.putText(image, f"frame={frame_id} | decode-to-pre-output={processing_ms:.1f} ms",
                (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    cv2.putText(image, f"video={timestamp_ms / 1000:.3f} s | backend={backend_ms:.1f} ms",
                (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    cv2.putText(image, f"{state} | {angle_text}", (10, height - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return image


def _timing_summary(rows: list[dict], warmup: int) -> dict:
    measured = rows[warmup:]
    stages = ("decode_ms", "preprocess_ms", "backend_ms", "detector_ms", "tracker_ms",
              "selection_ms", "motion_ms", "geometry_ms", "output_ms", "processing_ms")
    result = {"warmup_frames": min(warmup, len(rows)), "measured_frames": len(measured), "stages": {}}
    for name in stages:
        values = [r[name] for r in measured if r[name] is not None]
        result["stages"][name] = {
            "mean_ms": float(np.mean(values)) if values else None,
            "p50_ms": float(np.percentile(values, 50)) if values else None,
            "p95_ms": float(np.percentile(values, 95)) if values else None,
        }
    total_ms = sum(r["processing_ms"] for r in measured)
    backend_ms = sum(r["backend_ms"] for r in measured)
    result["processing_fps"] = len(measured) * 1000 / total_ms if total_ms > 0 else None
    result["backend_fps"] = len(measured) * 1000 / backend_ms if backend_ms > 0 else None
    result["scope"] = (
        "processing_ms starts before decode and ends after JSONL/optional overlay output; "
        "it excludes timing-CSV serialization, resource sampling, buffered-file/encoder finalization, initialization, source hashing, and final reports. "
        "backend_ms encloses synchronized backend inference and tracking. detector_ms/tracker_ms are null "
        "when those stages cannot be measured independently. Offline replay is not sensor-to-output latency.")
    return result


def run_benchmark(video: str | Path, config: dict | str | Path, output: str | Path, *,
                  max_frames: int | None = None, warmup: int = 5, overlay: bool = False,
                  target_id: int | None = None, target_point: tuple[float, float] | None = None,
                  calibration_path: str | Path | None = None, focal_mm: float | None = None,
                  capture_mode: str | None = None, annotations_path: str | Path | None = None,
                  device: str | None = None) -> dict:
    """Run identical sequential source frames with explicit timing and evidence scope.

    Warmup frames are logged and included in quality/availability, but excluded
    from steady timing. A user point is in original source-video pixels.
    Output directories must be absent or empty to preserve previous runs.
    """
    if max_frames is not None and (isinstance(max_frames, bool) or not isinstance(max_frames, int) or max_frames <= 0):
        raise ValueError("max_frames must be positive")
    if isinstance(warmup, bool) or not isinstance(warmup, int) or warmup < 0:
        raise ValueError("warmup must be nonnegative")
    if target_id is not None and target_point is not None:
        raise ValueError("Choose target_id or target_point, not both")
    output = Path(output)
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        raise ValueError("Output directory must be absent or empty")
    loaded_config = _load_config(config)
    policy = create_selector(loaded_config, track_id=target_id)
    if device is not None:
        loaded_config["device"] = device
    width_config = loaded_config.get("width", 640)
    if isinstance(width_config, bool) or not isinstance(width_config, int) or width_config <= 0:
        raise ValueError("Config width must be a positive integer")
    if focal_mm is not None and (not math.isfinite(focal_mm) or focal_mm <= 0):
        raise ValueError("focal_mm must be a positive finite physical focal length")
    if calibration_path is not None and (focal_mm is None or not capture_mode):
        raise ValueError("Calibration requires both --focal-mm and --capture-mode")
    if loaded_config.get("continuous_zoom") and calibration_path is not None:
        raise ValueError("Fixed-focal calibration cannot produce angular output during continuous zoom")
    opencv_threads = loaded_config.get("opencv_threads")
    if opencv_threads is not None and (isinstance(opencv_threads, bool) or not isinstance(opencv_threads, int) or opencv_threads <= 0):
        raise ValueError("Config opencv_threads must be a positive integer")
    output.mkdir(parents=True, exist_ok=True)
    motion = TargetMotion()
    start_time = perf_counter()
    manifest = {"status": "running", "started_utc": datetime.now(timezone.utc).isoformat(),
                "config": loaded_config, "source_video": str(Path(video).resolve()),
                "motion_estimation": motion.metadata,
                "target_selection": policy.metadata,
                "code_sha256": _code_hashes(),
                "options": {"max_frames": max_frames, "warmup": warmup, "overlay": overlay,
                            "target_id": target_id, "target_point_source_px": target_point,
                            "calibration": str(calibration_path) if calibration_path else None,
                            "focal_mm": focal_mm, "capture_mode": capture_mode,
                            "annotations": str(annotations_path) if annotations_path else None,
                            "device": device}}
    _json_write(output / "run.json", manifest)
    previous_opencv_threads = cv2.getNumThreads()
    if opencv_threads is not None:
        cv2.setNumThreads(opencv_threads)
    backend = writer = None
    records, timing_rows = [], []
    try:
        _json_write(output / "environment.json", environment_snapshot())
        with VideoSource(video) as source:
            source_info = {"path": str(Path(video).resolve()), "sha256": sha256_file(video),
                           "bytes": Path(video).stat().st_size, "width": source.width, "height": source.height,
                           "nominal_fps": source.fps if math.isfinite(source.fps) else None,
                           "declared_frame_count": source.declared_frame_count}
            artifacts = {}
            for key in ("model", "tracker", "reid_model"):
                if isinstance(loaded_config.get(key), str) and Path(loaded_config[key]).is_file():
                    artifacts[key] = {"path": loaded_config[key], "sha256": sha256_file(loaded_config[key])}
            manifest["source"] = source_info
            manifest["artifacts"] = artifacts
            _json_write(output / "run.json", manifest)
            inference_width = width_config
            inference_height = max(1, round(source.height * inference_width / source.width))
            scale_x, scale_y = inference_width / source.width, inference_height / source.height
            if target_point is not None:
                if len(target_point) != 2 or not all(math.isfinite(v) for v in target_point):
                    raise ValueError("Target point requires two finite source-pixel coordinates")
                if not 0 <= target_point[0] < source.width or not 0 <= target_point[1] < source.height:
                    raise ValueError("Target point must lie inside the original source image")
                selection_point = (target_point[0] * scale_x, target_point[1] * scale_y)
            else:
                selection_point = None
            selector = create_selector(loaded_config, track_id=target_id, point=selection_point)
            calibration = None
            yaw_from_pixel = None
            if calibration_path is not None:
                from .geometry import assert_frame_geometry, load_calibration, pixel_to_yaw
                calibration = load_calibration(calibration_path, focal_mm=focal_mm, capture_mode=capture_mode)
                assert_frame_geometry(calibration, source.width, source.height, capture_mode)
                yaw_from_pixel = lambda u, v: pixel_to_yaw(u, v, calibration)
                manifest["calibration_sha256"] = sha256_file(calibration_path)
            annotations = (load_annotations(annotations_path, width=source.width, height=source.height)
                           if annotations_path is not None else None)
            if annotations_path is not None:
                manifest["annotations_sha256"] = sha256_file(annotations_path)
                expected_label = loaded_config.get("evaluation_label")
                if expected_label is None:
                    name = loaded_config.get("backend", "")
                    if name in ("yunet", "mediapipe", "yunet_sface"):
                        expected_label = "face"
                    elif name.startswith("yolo") and loaded_config.get("classes", [0]) == [0]:
                        expected_label = "person"
                if expected_label and any(row["label"] != expected_label for row in annotations):
                    raise ValueError("Annotation label does not match the configured evaluation task")
            init_start = perf_counter()
            backend = create_backend(loaded_config)
            initialization_ms = (perf_counter() - init_start) * 1000
            metadata = getattr(backend, "metadata", {})
            if overlay:
                if not math.isfinite(source.fps) or source.fps <= 0:
                    raise ValueError("Overlay video requires a valid nominal source FPS")
                writer = cv2.VideoWriter(str(output / "overlay.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                         source.fps, (inference_width, inference_height))
                if not writer.isOpened():
                    raise ValueError("Cannot open output video encoder")
            last_backend_ms = -1
            decode_end_reason = "frame_limit"
            gpu_start = _gpu_snapshot()
            measured_loop_start = None
            measured_loop_end = None
            peak_rss = psutil.Process().memory_info().rss
            fields = ["frame_id", "timestamp_ms", "warmup", "decode_ms", "preprocess_ms", "backend_ms",
                      "detector_ms", "tracker_ms", "selection_ms", "motion_ms", "geometry_ms", "output_ms", "processing_ms"]
            with (output / "frames.jsonl").open("w") as frame_log, (output / "timings.csv").open("w", newline="") as timing_log:
                timing_writer = csv.DictWriter(timing_log, fieldnames=fields)
                timing_writer.writeheader()
                while max_frames is None or len(records) < max_frames:
                    frame_start = perf_counter()
                    try:
                        packet = next(source)
                    except StopIteration:
                        decode_end_reason = "end_of_decodable_stream"
                        break
                    stage_start = perf_counter()
                    image = cv2.resize(packet.image, (inference_width, inference_height), interpolation=cv2.INTER_AREA)
                    preprocess_ms = (perf_counter() - stage_start) * 1000
                    backend_timestamp_ms = max(round(packet.timestamp_ms), last_backend_ms + 1)
                    last_backend_ms = backend_timestamp_ms
                    stage_start = perf_counter()
                    result = backend.process(image, backend_timestamp_ms)
                    backend_ms = (perf_counter() - stage_start) * 1000
                    stage_start = perf_counter()
                    selection = selector.select(result.detections)
                    detections = [_source_detection(item, scale_x, scale_y) for item in result.detections]
                    selected = (_source_detection(selection.detection, scale_x, scale_y)
                                if selection.detection is not None else None)
                    selection_ms = (perf_counter() - stage_start) * 1000
                    stage_start = perf_counter()
                    motion_row = motion.update(packet.timestamp_ms, selected, (source.width, source.height))
                    motion_ms = (perf_counter() - stage_start) * 1000
                    stage_start = perf_counter()
                    yaw = yaw_from_pixel(*selected["center_px"]) if selected is not None and yaw_from_pixel else None
                    angular = estimate_angular_motion(packet.timestamp_ms, selected, motion_row, calibration,
                                                       manifest.get("calibration_sha256"),
                                                       continuous_zoom=loaded_config.get("continuous_zoom", False))
                    geometry_ms = (perf_counter() - stage_start) * 1000
                    algorithm_ms = (perf_counter() - frame_start) * 1000
                    if packet.frame_id >= warmup and measured_loop_start is None:
                        measured_loop_start = frame_start
                    row = {"frame_id": packet.frame_id, "timestamp_ms": packet.timestamp_ms,
                           "timestamp_source": packet.timestamp_source, "backend_timestamp_ms": backend_timestamp_ms,
                           "warmup": packet.frame_id < warmup, "target_found": selected is not None,
                           "state": selection.state, "selected": selected, "detections": detections,
                           "motion": motion_row,
                           "angular_motion": angular,
                           "focal_mm": focal_mm, "capture_mode": capture_mode,
                           "calibration_status": "measured_fixed_focal" if calibration else "unavailable",
                           "yaw_error_rad": yaw, "processing_latency_ms": algorithm_ms,
                           "processing_latency_scope": "decode_start_to_pre_output",
                           "sensor_to_output_latency_ms": None}
                    stage_start = perf_counter()
                    if writer is not None:
                        infer_detections = [_source_detection(item, 1, 1) for item in result.detections]
                        infer_selected = (_source_detection(selection.detection, 1, 1)
                                          if selection.detection is not None else None)
                        writer.write(_draw_overlay(image, infer_detections, infer_selected, selection.state, yaw,
                                                   packet.frame_id, packet.timestamp_ms, backend_ms, algorithm_ms,
                                                   motion_row, scale_x=scale_x, scale_y=scale_y))
                    frame_log.write(json.dumps(row, allow_nan=False) + "\n")
                    output_ms = (perf_counter() - stage_start) * 1000
                    processing_ms = (perf_counter() - frame_start) * 1000
                    timings = {"frame_id": packet.frame_id, "timestamp_ms": packet.timestamp_ms,
                               "warmup": row["warmup"], "decode_ms": packet.decode_ms,
                               "preprocess_ms": preprocess_ms, "backend_ms": backend_ms,
                               "detector_ms": result.detector_ms, "tracker_ms": result.tracker_ms,
                               "selection_ms": selection_ms, "motion_ms": motion_ms, "geometry_ms": geometry_ms,
                               "output_ms": output_ms, "processing_ms": processing_ms}
                    timing_writer.writerow(timings)
                    records.append(row)
                    timing_rows.append(timings)
                    peak_rss = max(peak_rss, psutil.Process().memory_info().rss)
                    measured_loop_end = perf_counter()
            output_finalize_ms = None
            if writer is not None:
                finalize_start = perf_counter()
                writer.release()
                writer = None
                output_finalize_ms = (perf_counter() - finalize_start) * 1000
            if not records:
                raise ValueError("Video contains no decodable frames")
            # Check for semantic label errors before publishing a completed summary.
            quality = evaluate_quality(records, annotations, yaw_from_pixel=yaw_from_pixel)
            timing = _timing_summary(timing_rows, warmup)
            measured_loop_s = (measured_loop_end - measured_loop_start
                               if measured_loop_start is not None else None)
            timing["replay_loop_fps"] = (timing["measured_frames"] / measured_loop_s
                                         if measured_loop_s is not None and measured_loop_s > 0 else None)
            timing["replay_loop_scope"] = "Steady replay loop including timing CSV and resource sampling; excludes setup and output finalization."
            timing["video_encoder_finalize_ms"] = output_finalize_ms
            summary = {
                "status": "complete", "source": source_info, "config": loaded_config,
                "decode_end_reason": decode_end_reason,
                "source_declared_frames_not_processed": max(0, source.declared_frame_count - len(records)),
                "backend_metadata": metadata, "artifacts": artifacts,
                "motion_estimation": motion.metadata,
                "inference_size": [inference_width, inference_height],
                "backend_initialization_ms": initialization_ms,
                "timing": timing,
                "operational": operational_metrics(records), "quality": quality,
                "peak_sampled_process_rss_bytes": peak_rss,
                "gpu_snapshots": {
                    "columns": "index,name,memory.used_MiB,memory.total_MiB,utilization.gpu_percent,temperature.gpu_C,power.draw_W",
                    "after_initialization": gpu_start,
                    "after_frames_before_backend_close": _gpu_snapshot(),
                    "scope": "Whole-GPU snapshots include other processes; not model-specific or peak usage.",
                },
                "sensor_to_output_latency_ms": None,
                "timestamp_fallback_frames": sum(row["timestamp_source"] != "opencv_pos_msec" for row in records),
                "elapsed_including_setup_and_hashing_s": perf_counter() - start_time,
                "limitations": [
                    "Offline replay cannot measure exposure, camera buffering, transport, or physical scene-to-output latency.",
                    "Availability and ID continuity observations do not establish correctness without independent annotations.",
                    "Fixed-focal calibration requires unchanged capture geometry, lens focal length, focus, and stabilization settings.",
                    "Frame-index/FPS timestamp fallback is approximate for variable-frame-rate footage.",
                    "Warmup frames remain in logs and quality metrics but are excluded from steady timing.",
                    "RSS is sampled after each frame; short-lived memory peaks and GPU utilization are not measured.",
                    "Image velocity includes camera motion and zoom; physical speed is unavailable without scene/depth information.",
                    "Short-gap motion predictions are advisory model estimates, never observed targets or calibrated error bounds.",
                ],
            }
            _json_write(output / "summary.json", summary)
            manifest["status"] = "complete"
            manifest["motion_estimation"] = motion.metadata
            manifest["finished_utc"] = datetime.now(timezone.utc).isoformat()
            _json_write(output / "run.json", manifest)
            return summary
    except Exception as error:
        manifest["status"] = "failed"
        manifest["error"] = f"{type(error).__name__}: {error}"
        _json_write(output / "run.json", manifest)
        raise
    finally:
        if writer is not None:
            writer.release()
        try:
            if backend is not None:
                backend.close()
        finally:
            if opencv_threads is not None:
                cv2.setNumThreads(previous_opencv_threads)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", required=True, type=Path)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--max-frames", type=int)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--overlay", action="store_true")
    target = parser.add_mutually_exclusive_group()
    target.add_argument("--target-id", type=int)
    target.add_argument("--target-point", nargs=2, type=float, metavar=("U", "V"))
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--focal-mm", type=float)
    parser.add_argument("--capture-mode")
    parser.add_argument("--annotations", type=Path)
    parser.add_argument("--device", help="Override device: auto, cpu, mps, 0 or cuda:0")
    args = parser.parse_args()
    try:
        summary = run_benchmark(args.video, args.config, args.output, max_frames=args.max_frames,
                                warmup=args.warmup, overlay=args.overlay, target_id=args.target_id,
                                target_point=args.target_point, calibration_path=args.calibration,
                                focal_mm=args.focal_mm, capture_mode=args.capture_mode,
                                annotations_path=args.annotations, device=args.device)
    except (ValueError, FileNotFoundError, ImportError, RuntimeError) as error:
        parser.exit(2, f"Benchmark failed: {error}\n")
    print(json.dumps({"output": str(args.output), "frames": summary["operational"]["frames"],
                      "processing_fps": summary["timing"]["processing_fps"],
                      "recall": summary["quality"]["recall"]}, indent=2))


if __name__ == "__main__":
    main()
