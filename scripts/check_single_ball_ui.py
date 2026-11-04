"""Review single-ball selection on actual footage in the running local viewer.

Requires local close_up_attack.mp4, the configured sports-ball model and the
ui-test extra. Changes the loaded inspection session, leaving frame 136 paused.
"""

import argparse
import json
from pathlib import Path
import sys
import time

from playwright.sync_api import sync_playwright

from check_viewer_ui import browser_executable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8766")
    parser.add_argument("--output", type=Path, default=Path("results/single_ball_review/browser"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    base = args.url.rstrip("/")
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(executable_path=browser_executable(), headless=True,
                                             args=["--no-sandbox", "--disable-dev-shm-usage"] if sys.platform.startswith("linux") else [])
        try:
            page = browser.new_page(viewport={"width":1600, "height":1100})
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(base, wait_until="domcontentloaded")
            page.wait_for_function("document.querySelector('#frame-badge').textContent.startsWith('#')")
            catalog = page.request.get(base + "/api/catalog").json()
            video = next(item for item in catalog["videos"] if item["name"] == "close_up_attack.mp4")

            def state():
                return page.request.get(base + "/api/state").json()

            def wait_state(predicate, timeout=30):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    packet = state()
                    if predicate(packet):
                        return packet
                    page.wait_for_timeout(50)
                raise AssertionError("Viewer state did not reach the expected condition")

            def load():
                page.locator("#mode-select").select_option("inference")
                page.locator("#video-select").select_option(video["id"])
                page.locator("#backend-select").select_option("yolo26s_ball_botsort")
                page.locator("#load-button").click()
                packet = wait_state(lambda p: p["session"]["backend_id"] == "yolo26s_ball_botsort"
                                    and p["session"]["status"] == "paused" and p["frame"]["frame_id"] == 0)
                page.wait_for_function("document.querySelector('#frame-badge').textContent === '#0'")
                assert packet["session"]["target_selection"]["mode"] == "single_ball"
                return packet

            first = load()
            page.locator("#play-button").click()
            played = wait_state(lambda p: p["session"]["playing"] and p["frame"]["frame_id"] >= 3)
            page.locator("#play-button").click()
            wait_state(lambda p: not p["session"]["playing"])
            packet = load()
            threshold = packet["session"]["target_selection"]["min_confidence"]
            rows = []
            for index in range(137):
                if index:
                    response = page.request.post(base + "/api/control", data={"action":"step", "delta":1})
                    assert response.ok, response.text()
                    packet = response.json()
                frame = packet["frame"]
                assert frame["frame_id"] == index
                eligible = [d for d in frame["detections"] if d["label"] == "sports ball" and d["confidence"] >= threshold]
                if eligible:
                    assert frame["state"] == "tracking" and frame["selected"]["logical_target_id"] == "B1"
                    assert frame["selected"]["confidence"] == max(d["confidence"] for d in eligible)
                else:
                    assert frame["selected"] is None
                    assert frame["angular_motion"]["yaw_rate_rad_s"] is None
                rows.append({"frame_id":index, "state":frame["state"], "selected":frame["selected"],
                             "motion_status":frame["motion"]["status"], "velocity_px_s":frame["motion"]["velocity_px_s"]})
            page.wait_for_function("document.querySelector('#frame-badge').textContent === '#136'")
            assert packet["frame"]["state"] == "tracking"
            assert packet["frame"]["motion"]["status"] == "observed"
            assert page.locator("#target-state").inner_text() == "Tracking"
            assert page.locator("#selected-id").inner_text().startswith("B1 · T")
            assert page.locator("#selection-source").inner_text() == f"Single ball ≥{threshold:.2f}"
            assert page.locator("#detection-list .chosen").count() == 1
            layouts = []
            for width in (1600, 800, 360):
                page.set_viewport_size({"width":width, "height":1100})
                assert page.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
                page.screenshot(path=str(args.output / f"frame-136-{width}.png"), full_page=True)
                layouts.append(width)
            selected_tracks = {row["selected"]["track_id"] for row in rows if row["selected"]}
            assert len(selected_tracks) > 1
            assert not errors, errors
            report = {"scope":"Actual-video selection/UI behavior; no physical identity or accuracy validation",
                      "source":video["name"], "backend":packet["session"]["backend_id"],
                      "actual_device":packet["session"]["device"], "policy":packet["session"]["target_selection"],
                      "frames_checked":len(rows), "selected_backend_track_ids":sorted(selected_tracks, key=lambda v:-1 if v is None else v),
                      "final_frame":rows[-1], "playback_advanced_to_frame":played["frame"]["frame_id"],
                      "tested_viewport_widths":layouts, "browser_errors":errors}
            (args.output / "review.json").write_text(json.dumps(report, indent=2)+"\n")
            (args.output / "frame-states.json").write_text(json.dumps(rows, indent=2)+"\n")
            print(json.dumps(report, indent=2))
        finally:
            browser.close()


if __name__ == "__main__":
    main()
