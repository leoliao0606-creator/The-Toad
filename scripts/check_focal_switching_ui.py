"""Check actual-video endpoint/interior source switching and leave the user's shot at frame146."""

import argparse
import json
from pathlib import Path
import sys
import time

from playwright.sync_api import sync_playwright

from check_viewer_ui import browser_executable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url",default="http://127.0.0.1:8766")
    parser.add_argument("--output",type=Path,default=Path("results/focal_selection_review/browser"))
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    base = args.url.rstrip("/")
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(executable_path=browser_executable(),headless=True,
                                             args=["--no-sandbox","--disable-dev-shm-usage"] if sys.platform.startswith("linux") else [])
        try:
            page = browser.new_page(viewport={"width":1600,"height":1100})
            errors = []
            page.on("pageerror",lambda e:errors.append(str(e)))
            page.goto(base,wait_until="domcontentloaded")
            page.wait_for_function("document.querySelector('#frame-badge').textContent.startsWith('#')")
            catalog = page.request.get(base+"/api/catalog").json()

            def state():
                return page.request.get(base+"/api/state").json()

            def wait_state(predicate):
                end = time.monotonic()+30
                while time.monotonic() < end:
                    packet = state()
                    if predicate(packet):
                        return packet
                    page.wait_for_timeout(50)
                raise AssertionError("Focal-switching viewer state did not arrive")

            switches = []
            for name,focal in [("close_up_attack.mp4",60.),("fully_tracked_shot.mp4",27.),
                               ("good_charge_weird_lighting.mp4",12.),("fully_tracked_shot.mp4",27.)]:
                video = next(v for v in catalog["videos"] if v["name"] == name)
                previous = state()["revision"]
                page.locator("#mode-select").select_option("inference")
                page.locator("#video-select").select_option(video["id"])
                page.locator("#backend-select").select_option("yolo26s_ball_botsort")
                page.locator("#load-button").click()
                packet = wait_state(lambda p:p["revision"]>previous and p["session"]["source_name"]==name
                                    and p["session"]["status"]=="paused" and p["frame"]["frame_id"]==0)
                info = packet["session"]["calibration"]
                assert info and info["focal_mm"] == focal and info["approximate"] is True
                assert info["interpolated"] == (focal==27.)
                switches.append({"source":name,"focal_mm":focal,"quality":info["validation_level"],"sha256":info["sha256"]})
            for _ in range(146):
                response = page.request.post(base+"/api/control",data={"action":"step","delta":1})
                assert response.ok,response.text()
                packet = response.json()
            info = packet["session"]["calibration"]
            angular = packet["frame"]["angular_motion"]
            assert packet["frame"]["frame_id"] == 146 and packet["frame"]["state"] == "tracking"
            assert angular["status"] == "available" and angular["approximate"] is True
            assert angular["calibration_quality"] == "interpolated_photo_estimate"
            assert info["usable_image_count"] == 0 and info["fit_rms_px"] is None
            assert info["endpoint_view_counts"] == [8,5] and angular["control_eligible"] is False
            page.wait_for_function("document.querySelector('#frame-badge').textContent === '#146'")
            page.wait_for_function("document.querySelector('#angular-status').textContent === 'Approximate'")
            assert page.locator("#angular-degrees").inner_text() == f"≈ {angular['yaw_rate_deg_s']:+.2f}"
            assert page.locator("#angular-radians").inner_text() == f"≈ {angular['yaw_rate_rad_s']:+.4f}"
            assert page.locator("#calibration-summary").inner_text() == "Approximate · 27 mm interpolated"
            assert "endpoint interpolation" in page.locator("#angular-reason").inner_text()
            page.locator("#calibration-panel > summary").click()
            assert page.locator("#photo-profile").input_value() == "photo_focal_interpolation"
            for width in (1600,800,360):
                page.set_viewport_size({"width":width,"height":1100})
                assert page.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
                page.screenshot(path=str(args.output/f"fully-tracked-shot-146-{width}.png"),full_page=True)
            assert not errors,errors
            report = {"scope":"Actual-video source switching and approximate angular telemetry, not physical accuracy verification",
                      "switches":switches,"source_name":packet["session"]["source_name"],"frame_id":146,
                      "calibration":info,"selected":packet["frame"]["selected"],"motion":packet["frame"]["motion"],
                      "angular_motion":angular,"browser_errors":errors,"tested_viewports":[1600,800,360]}
            (args.output/"review.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
            print(json.dumps(report,indent=2))
        finally:
            browser.close()


if __name__ == "__main__":
    main()
