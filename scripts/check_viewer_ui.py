"""Exercise the running viewer in an isolated headless browser using real footage."""

import argparse
import json
import os
from pathlib import Path
import shutil
import sys
import time

from playwright.sync_api import sync_playwright


def browser_executable():
    """Find a system browser on desktop platforms, or use Playwright's browser."""
    for command in ("google-chrome", "chrome", "msedge", "chromium", "chromium-browser"):
        executable = shutil.which(command)
        if executable:
            return executable
    candidates = [
        Path("/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"),
        Path("/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge"),
    ]
    for environment in ("PROGRAMFILES", "PROGRAMFILES(X86)", "LOCALAPPDATA"):
        if os.environ.get(environment):
            root = Path(os.environ[environment])
            candidates.extend([root / "Google/Chrome/Application/chrome.exe", root / "Microsoft/Edge/Application/msedge.exe"])
    return next((str(path) for path in candidates if path.is_file()), None)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8766")
    parser.add_argument("--output", type=Path, default=Path("results/viewer_review"))
    parser.add_argument("--browser-executable", default=browser_executable())
    parser.add_argument("--skip-gpu", action="store_true")
    parser.add_argument("--all-backends", action="store_true", help="Also check opt-in identity and sports-ball candidates")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(
            executable_path=args.browser_executable, headless=True,
            args=["--no-sandbox", "--disable-dev-shm-usage"] if sys.platform.startswith("linux") else [],
        )
        try:
            page = browser.new_page(viewport={"width": 1600, "height": 1100})
            failures = []
            page.on("pageerror", lambda error: failures.append(str(error)))
            page.goto(args.url, wait_until="domcontentloaded")
            # Long polling intentionally keeps a request open; wait on rendered state.
            page.wait_for_function("document.querySelector('#frame-badge').textContent.startsWith('#')")

            def state():
                response = page.request.get(args.url + "/api/state")
                assert response.ok
                return response.json()

            def wait_state(predicate, timeout=20):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    value = state()
                    if predicate(value):
                        return value
                    page.wait_for_timeout(75)
                raise AssertionError("Viewer did not reach the expected state")

            def wait_frame(index):
                result = wait_state(lambda value: (value.get("frame") or {}).get("frame_id") == index)
                page.wait_for_function(
                    "index => document.querySelector('#frame-badge').textContent === '#' + index", arg=index)
                return result

            initial = state()
            assert initial["session"]["mode"] == "recorded" and not initial["session"]["playing"]
            assert initial["session"]["coverage_frames"] < initial["session"]["total_frames"]
            assert page.locator("#backend-device").inner_text() == "CPU"
            assert page.locator("#comparison-canvas").evaluate("c => c.width / c.height") > 3
            page.screenshot(path=str(args.output / "saved_comparison.png"), full_page=True)
            page.locator("#next-button").click()
            wait_frame(initial["frame"]["frame_id"] + 1)
            page.locator("#previous-button").click()
            wait_frame(initial["frame"]["frame_id"])
            page.locator("#play-button").click()
            wait_state(lambda value: value["session"]["playing"] and value["frame"]["frame_id"] > 1)
            page.locator("#play-button").click()
            paused = wait_state(lambda value: not value["session"]["playing"])
            page.wait_for_timeout(250)
            assert state()["frame"]["frame_id"] == paused["frame"]["frame_id"]
            page.locator("#frame-slider").evaluate("e => { e.value=30; e.dispatchEvent(new Event('change', {bubbles:true})); }")
            wait_frame(30)
            page.locator("#speed-select").select_option("0.5")
            wait_state(lambda value: value["session"]["speed"] == .5)

            catalog = page.request.get(args.url + "/api/catalog").json()
            video = next(item for item in catalog["videos"] if item["name"] == "close_up_attack.mp4")
            page.locator("#mode-select").select_option("inference")
            page.locator("#video-select").select_option(video["id"])
            page.locator("#backend-select").select_option("yunet")
            page.locator("#load-button").click()
            fresh = wait_state(lambda value: value["session"]["mode"] == "inference" and value.get("frame") is not None)
            wait_frame(0)
            assert fresh["frame"]["timings"]["source"] == "current viewer"
            assert fresh["frame"]["yaw_error_rad"] is None
            assert fresh["frame"]["sensor_to_output_latency_ms"] is None
            assert fresh["session"]["coverage_frames"] == video["total_frames"]
            candidate = fresh["frame"]["detections"][0]
            point = candidate["center_px"]
            rectangle = page.locator("#comparison-canvas").bounding_box()
            page.mouse.click(rectangle["x"] + rectangle["width"] * (.5 + .5 * point[0] / video["width"]),
                             rectangle["y"] + rectangle["height"] * point[1] / video["height"])
            chosen = wait_state(lambda value: value["session"]["selection_mode"] == "interactive" and value["frame"]["selected"] is not None)
            assert chosen["frame"]["selected"]["track_id"] == candidate["track_id"]
            page.wait_for_function("document.querySelector('#selection-source').textContent === 'Point selection'")
            page.screenshot(path=str(args.output / "fresh_face_selection.png"), full_page=True)
            page.locator("#clear-target-button").click()
            wait_state(lambda value: value["session"]["selection_mode"] == "auto")
            page.locator("#frame-slider").evaluate("e => { e.value=150; e.dispatchEvent(new Event('change', {bubbles:true})); }")
            beyond = wait_frame(150)
            assert beyond["session"]["tracking_reset_reason"]

            tested_backends = ["yunet"]
            for backend in catalog["backends"]:
                if (backend["id"] == "yunet" or args.skip_gpu and backend["id"].startswith("yolo")
                        or not args.all_backends and backend["id"] not in {"mediapipe", "yolo26n_bytetrack", "yolo26s_botsort"}):
                    continue
                page.locator("#backend-select").select_option(backend["id"])
                page.locator("#load-button").click()
                output = wait_state(lambda value: value["session"]["backend_id"] == backend["id"]
                                    and value["session"]["status"] == "paused" and value.get("frame") is not None, timeout=40)
                assert output["error"] is None and output["frame"]["timings"]["backend_ms"] > 0
                assert output["session"]["label"] == backend["label"]
                tested_backends.append(backend["id"])

            page.locator("#mode-select").select_option("recorded")
            page.locator("#run-select").select_option(initial["session"]["run_id"])
            page.locator("#load-button").click()
            wait_state(lambda value: value["session"]["mode"] == "recorded" and value["session"]["status"] == "paused")
            wait_frame(0)
            page.screenshot(path=str(args.output / "comparison_viewer.png"), full_page=True)
            assert not failures, failures
            summary = {"status": "passed", "backend_ids": tested_backends,
                       "checks": ["saved paired image", "step forward/back", "play/pause", "seek", "speed",
                                  "fresh video inference", "source-coordinate canvas target selection", "clear target",
                                  "fresh seek beyond saved coverage and tracking reset", "all requested backends",
                                  "unknown physical latency and yaw", "no uncaught browser errors"],
                       "default_restored": initial["session"]["run_id"]}
            (args.output / "browser_check.json").write_text(json.dumps(summary, indent=2) + "\n")
            print(json.dumps(summary, indent=2))
        finally:
            browser.close()


if __name__ == "__main__":
    main()
