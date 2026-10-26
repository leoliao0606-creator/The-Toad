"""Chessboard generation and measured per-focal camera calibration.

A low training-view reprojection RMS is a fit diagnostic, not independent
validation. Use held-out views and inspect corner coverage before control use.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np

from toad_vision.geometry import Calibration


IMAGE_SUFFIXES = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}


def _sha256_image(path: str | Path) -> str:
    """Hash each fitted input without reading an entire image file into memory."""
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _check_board(columns: int, rows: int, square_mm: float) -> None:
    if any(isinstance(value, bool) or not isinstance(value, int) or value < 2 for value in (columns, rows)):
        raise ValueError("columns and rows must each specify at least two inner corners")
    if not math.isfinite(square_mm) or square_mm <= 0:
        raise ValueError("square_mm must be a positive measured square edge length")


def generate_board(output: str | Path, *, columns: int, rows: int, square_mm: float,
                   pixels_per_square: int = 100) -> dict:
    """Save a black/white chessboard with a one-square white margin."""
    _check_board(columns, rows, square_mm)
    if isinstance(pixels_per_square, bool) or not isinstance(pixels_per_square, int) or pixels_per_square < 8:
        raise ValueError("pixels_per_square must be an integer of at least 8")
    grid = np.full((rows + 3, columns + 3), 255, dtype=np.uint8)
    for y in range(rows + 1):
        for x in range(columns + 1):
            grid[y + 1, x + 1] = 0 if (x + y) % 2 == 0 else 255
    image = np.repeat(np.repeat(grid, pixels_per_square, axis=0), pixels_per_square, axis=1)
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output), image):
        raise ValueError(f"Unable to write chessboard image: {output}")
    return {
        "inner_corners": [columns, rows],
        "square_mm": square_mm,
        "board_squares": [columns + 1, rows + 1],
        "printed_image_mm": [(columns + 3) * square_mm, (rows + 3) * square_mm],
        "pixels_per_square": pixels_per_square,
        "print_instruction": "Print without fit-to-page scaling; measure the printed square edge with a ruler before capture.",
    }


def calibrate_chessboard(image_paths: list[Path], *, columns: int, rows: int,
                        square_mm: float, focal_mm: float, capture_mode: str,
                        min_views: int = 10) -> dict:
    """Fit one fixed lens/capture state, rejecting mixed image geometry."""
    _check_board(columns, rows, square_mm)
    if not math.isfinite(focal_mm) or focal_mm <= 0 or not isinstance(capture_mode, str) or not capture_mode.strip():
        raise ValueError("A positive physical focal length and nonempty capture mode are required")
    if isinstance(min_views, bool) or not isinstance(min_views, int) or min_views < 10:
        raise ValueError("min_views must be an integer of at least 10")
    object_template = np.zeros((columns * rows, 3), dtype=np.float32)
    object_template[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2) * square_mm
    object_points, image_points, used, rejected = [], [], [], []
    image_size = None
    for image_path in image_paths:
        image_path = Path(image_path)
        image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            rejected.append({"file": str(image_path), "reason": "unreadable_image"})
            continue
        current_size = (image.shape[1], image.shape[0])
        if image_size is None:
            image_size = current_size
        elif current_size != image_size:
            raise ValueError(f"Mixed image size: {image_path} is {current_size}; expected {image_size}")
        found, corners = cv2.findChessboardCornersSB(image, (columns, rows), flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            rejected.append({"file": str(image_path), "reason": "inner_corners_not_found"})
            continue
        corners = np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2)
        if corners.shape != (columns * rows, 1, 2) or not np.isfinite(corners).all():
            rejected.append({"file": str(image_path), "reason": "invalid_corners"})
            continue
        if any(np.allclose(corners, previous, atol=0.01, rtol=0) for previous in image_points):
            rejected.append({"file": str(image_path), "reason": "duplicate_corner_positions"})
            continue
        object_points.append(object_template.copy())
        image_points.append(corners)
        used.append(str(image_path))
    if len(used) < min_views:
        raise ValueError(f"Need at least {min_views} usable diverse views; found {len(used)} of {len(image_paths)} images ({len(rejected)} rejected)")
    try:
        rms, K, distortion, rotations, translations = cv2.calibrateCamera(
            object_points, image_points, image_size, None, None,
        )
    except cv2.error as error:
        raise ValueError(f"OpenCV calibration failed: {error}") from error
    per_view_errors = []
    for objects, observed, rotation, translation in zip(object_points, image_points, rotations, translations):
        projected, _ = cv2.projectPoints(objects, rotation, translation, K, distortion)
        residual = projected.reshape(-1, 2) - observed.reshape(-1, 2)
        per_view_errors.append(float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1)))))
    calibration = Calibration(width=image_size[0], height=image_size[1], K=K, distortion=distortion,
                              rms=float(rms), focal_mm=focal_mm, capture_mode=capture_mode,
                              usable_image_count=len(used), per_view_errors=tuple(per_view_errors))
    data = calibration.to_dict()
    all_corners = np.concatenate(image_points).reshape(-1, 2)
    data.update({
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "opencv_version": cv2.__version__,
        "board": {"type": "chessboard", "inner_corners": [columns, rows], "square_mm": square_mm},
        "source_images": used,
        "source_image_sha256": {path: _sha256_image(path) for path in used},
        "rejected_images": rejected,
        "corner_bounds_px": [all_corners.min(axis=0).tolist(), all_corners.max(axis=0).tolist()],
        "validation_status": "fit_only_not_independently_validated",
        "limitations": [
            "Reprojection RMS uses the fitting images; it is not held-out accuracy.",
            "Inspect corner coverage, pose diversity, focus, blur, and held-out views before use.",
            "Valid only at the recorded fixed focal length, focus, stabilization state, and capture geometry.",
        ],
    })
    return data


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("board", "fit"):
        command = commands.add_parser(name)
        command.add_argument("--columns", type=int, required=True, help="Number of inner corner columns")
        command.add_argument("--rows", type=int, required=True, help="Number of inner corner rows")
        command.add_argument("--square-mm", type=float, required=True, help="Measured square edge length, millimeters")
        command.add_argument("--output", type=Path, required=True)
        if name == "board":
            command.add_argument("--pixels-per-square", type=int, default=100)
        else:
            command.add_argument("--images", type=Path, required=True)
            command.add_argument("--focal-mm", type=float, required=True, help="Physical lens focal length, not 35mm equivalent")
            command.add_argument("--capture-mode", required=True, help="Unique capture geometry and processing identifier")
            command.add_argument("--min-views", type=int, default=10)
    args = parser.parse_args(argv)
    if args.command == "board":
        report = generate_board(args.output, columns=args.columns, rows=args.rows,
                                square_mm=args.square_mm, pixels_per_square=args.pixels_per_square)
    else:
        if not args.images.is_dir():
            raise ValueError(f"Image directory does not exist: {args.images}")
        paths = sorted(path for path in args.images.iterdir() if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES)
        report = calibrate_chessboard(paths, columns=args.columns, rows=args.rows, square_mm=args.square_mm,
                                      focal_mm=args.focal_mm, capture_mode=args.capture_mode, min_views=args.min_views)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({"output": str(args.output), **report}, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
