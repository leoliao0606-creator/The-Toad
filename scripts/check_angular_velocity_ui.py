"""Check angular readouts using generated geometry and optionally real footage.

The generated artifact is a synthetic test fixture, never a camera calibration.
Run with the ui-test extra and a supported Playwright/system browser installed.
"""

import argparse
from http.server import ThreadingHTTPServer
import json
import math
from pathlib import Path
import sys
import threading
import time
from unittest.mock import patch

import cv2
import numpy as np
from playwright.sync_api import sync_playwright

from check_viewer_ui import browser_executable
from toad_vision.geometry import Calibration
from toad_vision.types import BackendResult, Detection
from toad_vision.viewer import make_handler
from toad_vision.viewer_engine import ComparisonEngine


def target_position(timestamp_ms):
    return 150 + .06 * timestamp_ms, 160


class FixtureBackend:
    """Known boxes with a controlled missing observation at source frame 12."""

    def process(self, image, timestamp_ms):
        if 1200 <= timestamp_ms < 1300:
            return BackendResult([])
        x, y = target_position(timestamp_ms)
        return BackendResult([Detection((x-12, y-12, x+12, y+12), .99, "sports ball", 7)])

    def close(self):
        pass


def make_fixture(root):
    root.mkdir(parents=True, exist_ok=True)
    (root / "configs").mkdir(exist_ok=True)
    (root / "configs/yolo26n_ball_bytetrack.json").write_text(json.dumps({
        "backend": "yolo", "device": "cpu", "width": 640, "classes": [32]}))
    video = root / "synthetic-fixture-not-camera.avi"
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"MJPG"), 10, (640, 360))
    if not writer.isOpened():
        raise RuntimeError("The generated test video cannot be encoded")
    for frame_id in range(60):
        image = np.full((360, 640, 3), (16, 23, 18), np.uint8)
        cv2.putText(image, "SYNTHETIC GEOMETRY TEST", (24, 40), cv2.FONT_HERSHEY_SIMPLEX, .65, (190, 210, 190), 1)
        cv2.putText(image, "Not real-camera accuracy", (24, 65), cv2.FONT_HERSHEY_SIMPLEX, .5, (150, 165, 150), 1)
        if frame_id != 12:
            x, y = target_position(frame_id * 100)
            cv2.circle(image, (round(x), y), 12, (80, 190, 240), -1)
        writer.write(image)
    writer.release()
    calibration = Calibration(width=640, height=360, K=np.array([[500., 0, 320], [0, 500., 180], [0, 0, 1]]),
                              distortion=np.zeros(5), rms=0., focal_mm=25., capture_mode="synthetic_test_only",
                              usable_image_count=12, per_view_errors=(0.,)*12)
    artifact = root / "synthetic-fixture-not-measured.json"
    data = calibration.to_dict()
    data["test_fixture_only"] = True
    artifact.write_text(json.dumps(data, indent=2))
    return video, artifact


def wait_state(page, base, predicate, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = page.request.get(base + "/api/state").json()
        if predicate(value):
            return value
        page.wait_for_timeout(50)
    raise AssertionError("Viewer did not publish the expected state")


def check_synthetic(browser, base, artifact, output):
    page = browser.new_page(viewport={"width": 1600, "height": 1050})
    failures = []
    page.on("pageerror", lambda error: failures.append(str(error)))
    page.goto(base, wait_until="domcontentloaded")
    page.wait_for_function("document.querySelector('#frame-badge').textContent === '#0'")
    assert page.locator("#angular-status").inner_text() == "Uncalibrated"
    page.locator("#calibration-panel > summary").click()
    page.locator("#calibration-file").set_input_files(str(artifact))
    page.wait_for_function("document.querySelector('#calibration-mode').value === 'synthetic_test_only'")
    assert page.locator("#calibration-focal").input_value() == "25"
    page.locator("#calibration-confirm").check()
    page.locator("#apply-calibration").click()
    wait_state(page, base, lambda p: p["session"]["calibration"] is not None)
    page.wait_for_function("document.querySelector('#angular-status').textContent === 'Warming up'")
    for frame_id in range(1, 6):
        page.locator("#next-button").click()
        page.wait_for_function("i => document.querySelector('#frame-badge').textContent === '#' + i", arg=frame_id)
    observed = wait_state(page, base, lambda p: p["frame"]["frame_id"] == 5)
    angular = observed["frame"]["angular_motion"]
    u, v = observed["frame"]["motion"]["filtered_center_px"]
    vx, vy = observed["frame"]["motion"]["velocity_px_s"]
    expected = 500 * vx / (500**2 + (u-320)**2)
    assert math.isclose(angular["yaw_rate_rad_s"], expected, abs_tol=1e-7)
    page.wait_for_function("document.querySelector('#angular-readout').dataset.status === 'available'")
    assert page.locator("#angular-degrees").inner_text() == f"{math.degrees(expected):+.2f}"
    assert page.locator("#angular-radians").inner_text() == f"{expected:+.4f}"
    assert page.locator("#angular-overlay").inner_text() == f"Yaw rate {math.degrees(expected):+.2f} deg/s"
    layouts = []
    for width in (1600, 800, 360):
        page.set_viewport_size({"width": width, "height": 1050})
        assert page.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
        page.screenshot(path=str(output / f"synthetic-observed-{width}.png"), full_page=True)
        layouts.append(width)
    page.set_viewport_size({"width": 1600, "height": 1050})
    page.locator("#play-button").click()
    wait_state(page, base, lambda p: p["frame"]["frame_id"] >= 7)
    page.locator("#play-button").click()
    paused = wait_state(page, base, lambda p: not p["session"]["playing"])
    assert paused["frame"]["frame_id"] > observed["frame"]["frame_id"]
    assert paused["frame"]["angular_motion"]["yaw_rate_deg_s"] != angular["yaw_rate_deg_s"]
    # Sequential stepping preserves motion state, including the controlled gap.
    for frame_id in range(paused["frame"]["frame_id"] + 1, 13):
        page.locator("#next-button").click()
        page.wait_for_function("i => document.querySelector('#frame-badge').textContent === '#' + i", arg=frame_id)
    lost = wait_state(page, base, lambda p: p["frame"]["frame_id"] == 12)
    assert lost["frame"]["selected"] is None
    assert lost["frame"]["motion"]["status"] == "predicted"
    assert lost["frame"]["angular_motion"]["yaw_rate_rad_s"] is None
    assert page.locator("#angular-degrees").inner_text() == "—"
    assert page.locator("#angular-overlay").inner_text() == "Yaw rate: Unavailable"
    page.screenshot(path=str(output / "synthetic-lost.png"), full_page=True)
    page.locator("#clear-calibration").click()
    wait_state(page, base, lambda p: p["session"]["calibration"] is None)
    page.wait_for_function("document.querySelector('#angular-status').textContent === 'Uncalibrated'")
    assert not failures, failures
    page.close()
    return {"source": "generated video and known geometry; no measured camera calibration",
            "frame_id": 5, "expected_rad_s": expected, "published": angular,
            "tested_viewport_widths": layouts, "playback_updated": True, "loss_cleared": True,
            "calibration_cleared": True, "browser_errors": failures}


def check_real(browser, base, output):
    page = browser.new_page(viewport={"width": 1600, "height": 1050})
    page.goto(base, wait_until="domcontentloaded")
    page.wait_for_function("document.querySelector('#frame-badge').textContent.startsWith('#')")
    catalog = page.request.get(base + "/api/catalog").json()
    video = next(v for v in catalog["videos"] if v["name"] == "close_up_attack.mp4")
    page.locator("#mode-select").select_option("inference")
    page.locator("#video-select").select_option(video["id"])
    page.locator("#backend-select").select_option("yunet")
    page.locator("#load-button").click()
    value = wait_state(page, base, lambda p: p["session"]["mode"] == "inference" and p["session"]["status"] == "paused")
    prior_calibration = value["session"].get("calibration")
    if prior_calibration:
        response = page.request.post(base + "/api/control", data={"action":"clear_calibration", "video_id":video["id"]})
        assert response.ok
    page.wait_for_function("document.querySelector('#angular-status').textContent === 'Uncalibrated'")
    page.locator("#detection-list button").first.click()
    wait_state(page, base, lambda p: p["frame"]["selected"] is not None and p["session"]["selection_mode"] == "interactive")
    for frame_id in range(1, 4):
        page.locator("#next-button").click()
        page.wait_for_function("i => document.querySelector('#frame-badge').textContent === '#' + i", arg=frame_id)
    value = wait_state(page, base, lambda p: p["frame"]["frame_id"] == 3)
    assert value["frame"]["motion"]["status"] == "observed"
    assert value["frame"]["angular_motion"]["yaw_rate_deg_s"] is None
    assert page.locator("#angular-degrees").inner_text() == "—"
    assert page.locator("#angular-overlay").inner_text() == "Yaw rate: Uncalibrated"
    page.screenshot(path=str(output / "real-video-uncalibrated.png"), full_page=True)
    if prior_calibration and prior_calibration.get("profile_id"):
        response = page.request.post(base + "/api/control", data={"action":"set_photo_estimate", "video_id":video["id"],
            "profile_id":prior_calibration["profile_id"], "mapping":prior_calibration["mapping"]})
        assert response.ok
    page.close()
    return {"source_name": video["name"], "width": video["width"], "height": video["height"],
            "frame_id": value["frame"]["frame_id"], "pixel_motion_status": value["frame"]["motion"]["status"],
            "angular_motion": value["frame"]["angular_motion"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("results/angular_velocity_review"))
    parser.add_argument("--real-url", help="Also check the existing viewer using real close_up_attack.mp4 footage")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    video, artifact = make_fixture(args.output.resolve() / "synthetic_fixture")
    with patch("toad_vision.viewer_engine.create_backend", lambda config: FixtureBackend()):
        engine = ComparisonEngine(artifact.parent, video_paths=[video])
        server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(engine))
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with sync_playwright() as playwright:
                browser = playwright.chromium.launch(executable_path=browser_executable(), headless=True,
                                                     args=["--no-sandbox", "--disable-dev-shm-usage"] if sys.platform.startswith("linux") else [])
                try:
                    report = {"synthetic": check_synthetic(browser, f"http://127.0.0.1:{server.server_port}", artifact, args.output)}
                    if args.real_url:
                        report["real"] = check_real(browser, args.real_url.rstrip("/"), args.output)
                finally:
                    browser.close()
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)
            engine.close()
    (args.output / "review.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
