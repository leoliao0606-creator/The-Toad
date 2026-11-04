# Single-ball continuity verification

_2026-11-02 · observed software behavior on real footage; no detector or physical-identity accuracy claim_

The [policy guide](../../single-ball-tracking.md) documents behavior and configuration. [review.json](review.json) preserves the original problem snapshot, replay policy comparison, test result, browser checks and provenance.

The original live snapshot was frame 136 of `close_up_attack.mp4`: selected output was empty, motion remembered track 5 with a 967.63 ms gap, and the current ball detection was track 12 at confidence 0.9328736663. The snapshot was read before restarting the local viewer; it was not rewritten as a new result.

## Fresh actual-video replay

```bash
.venv/bin/python -m toad_vision.benchmark \
  --video ../test_footage_1/close_up_attack.mp4 \
  --config configs/yolo26s_ball_botsort.json \
  --output results/single_ball_review/replay \
  --max-frames 180 --device 0
```

The run processes source frames 0–179 with CUDA device 0. `run.json` records source/model/tracker SHA-256 hashes, loaded configuration, code hashes and explicit single-ball policy. `environment.json`, frame logs and timings remain in ignored `results/single_ball_review/replay/`. This offline test is not sensor-to-output latency or ground-truth quality evaluation.

The unchanged strict selector was replayed on those exact detection outputs for comparison. The single-ball selector was also reconstructed with the configured 0.70 gate and checked against every logged selected box. Counts in review.json measure how often the policy resumes a qualified observation that strict trajectory holding would leave Lost. These are policy behavior counts, not proof that every detection is the same physical ball.

At source frame 136, the fresh run observes raw T43 at confidence 0.9328736663, selects logical B1, and publishes observed image velocity. The source box and confidence equal those in the original live snapshot; raw numbering differs because tracker initialization/history differs.

## Browser and regression checks

```bash
.venv/bin/python -m pytest -q
node --check src/toad_vision/viewer_assets/viewer.js
.venv/bin/python scripts/check_single_ball_ui.py
```

The browser checker exercises model loading and playback, then sequentially checks frames 0–136 of the real video through the HTTP API. Every frame with a qualified observation must select B1; frames without one must have no selected target or angular rate. It checks backend-ID changes, the `B1 · T43` readout, the displayed 0.70 gate, exactly one highlighted candidate and layouts at 1600/800/360 px. It leaves frame 136 paused in the existing viewer. Full screenshots and frame summaries are under ignored `results/single_ball_review/browser/`; the public guide includes the actual frame screenshot.

**297 tests passed.** Tests cover threshold boundaries, invalid scores/configuration, changed/missing T IDs, multiple candidates, initial clicks, motion continuity and resets, logical-ID mismatch in angular geometry, low-score loss/recovery, source-coordinate restoration, viewer and benchmark integration, and the pre-existing face/person policies. No dependency was added.
