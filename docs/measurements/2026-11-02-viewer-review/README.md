# Compact viewer review before committing

_2026-11-02 · local CPU and headless-browser verification_

The pending viewer change removes repeated explanatory panels, shortens controls to **Saved run**, **Run model** and **Load**, and keeps detailed motion, angle, device and timing explanations in tooltips. Source-frame matching, selected-target loss behavior and angular availability remain governed by the existing processing pipeline.

[browser_check.json](browser_check.json) records the actual asset hashes and eight checks: saved rendering, control labels, explanatory tooltips, responsive page width, stepping, playback speed, CPU YuNet inference with candidate selection, and reset. No uncaught browser errors were observed. Screenshots are retained locally under the ignored `results/precommit_review_2026-11-02/` directory.

The checked viewport widths were 1600, 800 and 360 pixels; each had no horizontal page overflow. Real inference used the existing local `close_up_attack.mp4` recording and YuNet model. This is a functional smoke check, not a measurement of accuracy, physical latency or accelerator behavior.

The complete existing suite passed **226 tests**; its output is preserved in [pytest.txt](pytest.txt). `node --check src/toad_vision/viewer_assets/viewer.js` passed, and all literal `byId` references resolved to IDs in the HTML. No dependencies changed.
