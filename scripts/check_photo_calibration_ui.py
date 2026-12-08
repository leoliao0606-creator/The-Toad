"""Check actual-video photo-estimate binding, labels, controls and angular output."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from playwright.sync_api import sync_playwright

from check_viewer_ui import browser_executable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8766")
    parser.add_argument("--output", type=Path, default=Path("results/photo_calibration_review/browser"))
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    with (output / "single-ball-check.log").open("w") as log:
        subprocess.run([sys.executable, str(root / "scripts/check_single_ball_ui.py"), "--url", args.url,
                        "--output", str(output / "single_ball")], check=True, stdout=log, stderr=subprocess.STDOUT)
    base = args.url.rstrip("/")
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(executable_path=browser_executable(), headless=True,
                                             args=["--no-sandbox", "--disable-dev-shm-usage"] if sys.platform.startswith("linux") else [])
        try:
            page = browser.new_page(viewport={"width":1600, "height":1100})
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(base, wait_until="domcontentloaded")
            page.wait_for_function("document.querySelector('#frame-badge').textContent === '#136'")

            def state():
                return page.request.get(base + "/api/state").json()

            def wait_state(predicate, timeout=30):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    packet = state()
                    if predicate(packet):
                        return packet
                    page.wait_for_timeout(50)
                raise AssertionError("Photo-estimate viewer did not reach the expected state")

            def control(command):
                response = page.request.post(base + "/api/control", data=command)
                assert response.ok, response.text()
                return response.json()

            initial = state()
            info = initial["session"]["calibration"]
            angular = initial["frame"]["angular_motion"]
            assert info["approximate"] is True and info["usable_image_count"] == 5
            assert info["assumed_crop"] == [0,486,5184,2916]
            source = json.loads((root / "calibrations/photo_estimates/photo_60mm.json").read_text())
            scale = 3840/5184
            expected_K = np.array([[scale,0,0],[0,scale,-486*scale],[0,0,1]]) @ np.array(source["K"])
            np.testing.assert_allclose(info["effective_K"], expected_K)
            assert angular["status"] == "available" and angular["approximate"] is True
            assert angular["control_eligible"] is False and angular["zoom_compensated"] is False
            page.wait_for_function("document.querySelector('#angular-status').textContent === 'Approximate'")
            assert page.locator("#angular-degrees").inner_text() == f"≈ {angular['yaw_rate_deg_s']:+.2f}"
            assert page.locator("#angular-radians").inner_text() == f"≈ {angular['yaw_rate_rad_s']:+.4f}"
            assert page.locator("#angular-overlay").inner_text().startswith("Approx yaw rate ")

            page.locator("#play-button").click()
            played = wait_state(lambda p: p["frame"]["frame_id"] > 138 and p["frame"]["angular_motion"]["status"] == "available")
            page.locator("#play-button").click()
            wait_state(lambda p: not p["session"]["playing"])
            assert played["frame"]["angular_motion"]["timestamp_ms"] != angular["timestamp_ms"]

            page.locator("#calibration-panel > summary").click()
            page.locator("#photo-profile").select_option("photo_12mm")
            page.locator("#apply-photo-estimate").click()
            page.wait_for_function("document.querySelector('#error-banner').textContent.includes('focal length differs')")
            assert state()["session"]["calibration"]["sha256"] == info["sha256"]
            page.locator("#photo-profile").select_option("photo_60mm")
            page.locator("#photo-mapping").select_option("full_frame_resize")
            page.locator("#apply-photo-estimate").click()
            full = wait_state(lambda p: p["session"]["calibration"]["mapping"] == "full_frame_resize")
            assert full["session"]["calibration"]["sha256"] != info["sha256"]
            assert full["frame"]["angular_motion"]["yaw_rate_rad_s"] is None
            page.wait_for_function("document.querySelector('#angular-degrees').textContent === '—'")

            # An estimate uploaded through the strict form cannot be promoted to measured calibration.
            page.locator("#calibration-file").set_input_files(str(root / "calibrations/photo_estimates/photo_60mm.json"))
            page.wait_for_function("document.querySelector('#calibration-mode').value === 'stored_jpeg_photo'")
            page.locator("#calibration-confirm").check()
            page.locator("#apply-calibration").click()
            page.wait_for_function("document.querySelector('#error-banner').textContent.includes('explicit approximate')")
            assert state()["session"]["calibration"]["sha256"] == full["session"]["calibration"]["sha256"]

            page.locator("#clear-calibration").click()
            wait_state(lambda p: p["session"]["calibration"] is None)
            page.wait_for_function("document.querySelector('#angular-status').textContent === 'Uncalibrated'")
            page.locator("#photo-profile").select_option("photo_60mm")
            page.locator("#photo-mapping").select_option("center_crop")
            page.locator("#apply-photo-estimate").click()
            wait_state(lambda p: p["session"]["calibration"] is not None)
            page.locator("#load-button").click()
            packet = wait_state(lambda p: p["session"]["status"] == "paused" and p["frame"]["frame_id"] == 0)
            assert packet["session"]["calibration"]["origin"] == "configured_source_hash_binding"
            for _ in range(136):
                packet = control({"action":"step", "delta":1})
            assert packet["frame"]["angular_motion"]["status"] == "available"
            page.wait_for_function("document.querySelector('#frame-badge').textContent === '#136'")
            page.wait_for_function("document.querySelector('#angular-readout').dataset.status === 'approximate'")
            assert page.locator("#photo-profile").input_value() == "photo_60mm"
            assert "Approximate" in page.locator("#calibration-summary").inner_text()
            page.locator("#calibration-file").set_input_files([])
            page.locator("#calibration-confirm").uncheck()
            page.locator("#calibration-focal").fill("")
            page.locator("#calibration-mode").fill("")
            layouts = []
            for width in (1600,800,360):
                page.set_viewport_size({"width":width, "height":1100})
                assert page.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
                page.screenshot(path=str(output / f"photo-estimate-{width}.png"), full_page=True)
                layouts.append(width)
            assert not errors, errors
            report = {"scope":"Approximate photo-derived geometry and actual-video UI verification; no physical angular accuracy claim",
                      "source_name":packet["session"]["source_name"], "frame_id":packet["frame"]["frame_id"],
                      "calibration":packet["session"]["calibration"], "selected":packet["frame"]["selected"],
                      "motion":packet["frame"]["motion"], "angular_motion":packet["frame"]["angular_motion"],
                      "initial_frame_136_angular_motion":angular,
                      "playback_observed_frame":played["frame"]["frame_id"],
                      "playback_angular_motion":played["frame"]["angular_motion"],
                      "focal_mismatch_rejected":True, "strict_promotion_rejected":True,
                      "mapping_change_cleared_velocity":True, "clear_worked":True, "reload_auto_bound":True,
                      "tested_viewport_widths":layouts, "browser_errors":errors}
            (output / "review.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
            print(json.dumps(report, indent=2))
        finally:
            browser.close()


if __name__ == "__main__":
    main()
