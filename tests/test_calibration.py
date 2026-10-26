import hashlib
import json

import cv2
import numpy as np
import pytest

from toad_vision.calibration import calibrate_chessboard, generate_board, main
from toad_vision.geometry import load_calibration


def test_generated_board_geometry(tmp_path):
    path = tmp_path / "board.png"
    result = generate_board(path, columns=9, rows=6, square_mm=25, pixels_per_square=40)
    board = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    assert board.shape == (360, 480)
    assert result["inner_corners"] == [9, 6]
    assert result["square_mm"] == 25
    found, corners = cv2.findChessboardCornersSB(board, (9, 6))
    assert found and corners.shape[0] == 54


def test_fit_projected_synthetic_views(tmp_path, monkeypatch):
    columns, rows = 9, 6
    objects = np.zeros((columns * rows, 3), np.float32)
    objects[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2) * 25
    K = np.array([[820.0, 0, 640], [0, 800, 360], [0, 0, 1]])
    corners_by_index = {}
    for i in range(12):
        rvec = np.array([0.02 * (i - 6), 0.03 * (i % 5 - 2), 0.01 * i])
        tvec = np.array([-100.0 + i * 4, -60.0 + i * 3, 650.0 + 30 * i])
        corners, _ = cv2.projectPoints(objects, rvec, tvec, K, np.zeros(5))
        corners_by_index[i] = corners.astype(np.float32)
        image = np.zeros((720, 1280), dtype=np.uint8)
        image[0, 0] = i
        cv2.imwrite(str(tmp_path / f"view_{i:02d}.png"), image)

    monkeypatch.setattr(cv2, "findChessboardCornersSB", lambda image, pattern, **kwargs: (True, corners_by_index[int(image[0, 0])]))
    result = calibrate_chessboard(sorted(tmp_path.glob("*.png")), columns=columns, rows=rows,
                                 square_mm=25, focal_mm=25, capture_mode="synthetic-video")
    assert result["usable_image_count"] == 12
    assert set(result["source_image_sha256"]) == set(result["source_images"])
    first_image = sorted(tmp_path.glob("*.png"))[0]
    assert result["source_image_sha256"][str(first_image)] == hashlib.sha256(first_image.read_bytes()).hexdigest()
    assert result["rms"] < 0.001
    assert np.asarray(result["K"])[0, 0] == pytest.approx(820, abs=0.5)
    path = tmp_path / "calibration.json"
    path.write_text(json.dumps(result))
    assert load_calibration(path, 25, "synthetic-video").width == 1280


def test_insufficient_views_do_not_write_fit(tmp_path):
    cv2.imwrite(str(tmp_path / "blank.png"), np.zeros((240, 320), np.uint8))
    output = tmp_path / "intrinsics.json"
    with pytest.raises(ValueError, match="usable"):
        main(["fit", "--images", str(tmp_path), "--columns", "9", "--rows", "6",
              "--square-mm", "25", "--focal-mm", "25", "--capture-mode", "video",
              "--output", str(output)])
    assert not output.exists()


def test_mixed_image_sizes_are_rejected(tmp_path):
    cv2.imwrite(str(tmp_path / "a.png"), np.zeros((240, 320), np.uint8))
    cv2.imwrite(str(tmp_path / "b.png"), np.zeros((480, 640), np.uint8))
    with pytest.raises(ValueError, match="size"):
        calibrate_chessboard(sorted(tmp_path.glob("*.png")), columns=9, rows=6,
                             square_mm=25, focal_mm=25, capture_mode="video")


@pytest.mark.parametrize("kwargs", [{"square_mm": 0}, {"columns": 1}, {"rows": 1}, {"pixels_per_square": 0}])
def test_invalid_board_parameters(tmp_path, kwargs):
    args = dict(columns=9, rows=6, square_mm=25, pixels_per_square=40)
    args.update(kwargs)
    with pytest.raises(ValueError):
        generate_board(tmp_path / "board.png", **args)
