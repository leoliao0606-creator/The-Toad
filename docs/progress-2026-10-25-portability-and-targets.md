# Portability, identity and ball tracking: 2026-10-25

## Implemented and verified locally

- `AGENTS.md` is ignored and was not tracked. Local guidance remains available; the shared README carries project requirements.
- README setup is CPU-first for Windows/macOS/Linux, with optional CUDA/MPS and generic user-video commands. The directory and module maps explain responsibilities rather than assuming one developer machine.
- Explicit device requests fail when unavailable; `auto` resolves and records CUDA, MPS or CPU. Core code does not require Torch for YuNet/SFace.
- A six-job OS/Python generated-fixture CI matrix is configured. These remote jobs have not been executed here.
- Python 3.13 core dependency resolution succeeded for Windows x64, macOS Apple Silicon and macOS Intel binary wheels. This is package-availability evidence, not actual foreign-OS execution.
- The full current Linux regression has 132 passing tests, including identity, device and portable-source registration checks. The same fixture suite passed with optional Torch/Ultralytics/MediaPipe imports deliberately blocked. Dependency checks passed.
- The actual local browser test passed all seven candidates, transport controls, target selection, coverage and tracking-reset behavior. Both ball candidates executed on the available CUDA device; the SFace candidate executed on CPU.

## What changed about numbering

`track_id` remains a short trajectory ID, displayed as `T`. Expiration/reentry can create a new trajectory. Person baselines and ball trackers do not have persistent global identity.

The optional `yunet_sface` backend adds a separate `identity_id`, displayed as `P`. YuNet landmarks align each eligible face; SFace produces an appearance vector. A bounded, memory-only gallery compares it with accepted prototypes using similarity and ambiguity gates. Embeddings are never stored in the run logs. The gallery resets on source/model/restart and nonsequential seek; it is not a cross-session identity database.

Once a selected appearance hypothesis is available, target selection can reacquire it on a new track. Missing/ambiguous appearance produces no selected target, rather than forcing a match. The configuration is experimental: a 0.55 similarity threshold, 0.08 ambiguity margin and minimum face-size/confidence checks have not been calibrated against identity ground truth in this dataset.

In `close_up_attack`, P1 was associated with T1, T9 and T16; its link from frame 113/T1 to frame 149/T9 demonstrates output-level reassociation. That does not independently verify a physical exit/reentry event or recognition correctness.

## Measured observations

The face comparison uses the complete 555-frame `close_up_attack` recording at matched 960 width and the same detector/IoU settings. Initial target T1 is requested in both jobs. Another SFace run covers the complete 300-frame `fully_tracked_shot`. Ball runs use the first 300 frames of three clips at 960 width, with automatic unique-target acquisition. Ten warmup frames are excluded from steady timing; annotated output is enabled. All jobs ran sequentially in one process, so caches and system load can affect timing/memory observations.

Face backends use CPU; ball YOLO backends resolve `auto` to CUDA 0 on this machine. `backend_ms` includes the relevant detection/tracking/appearance work, not physical camera-to-result latency.

| Run | Frames | Frames with any detection | Selected frames | Distinct raw tracks | Reacquisition events | Mean backend ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| close_up_attack__yunet_matched_960 | 555 | 438 | 117 | 129 | 0 | 16.69 |
| close_up_attack__yunet_sface | 555 | 438 | 74 | 129 | 8 | 34.72 |
| fully_tracked_shot__yunet_sface | 300 | 270 | 92 | 91 | 9 | 36.39 |
| fully_tracked_shot__yolo26n_ball_bytetrack | 300 | 179 | 2 | 8 | 0 | 6.10 |
| fully_tracked_shot__yolo26s_ball_botsort | 300 | 242 | 4 | 14 | 0 | 16.52 |
| close_up_attack__yolo26n_ball_bytetrack | 300 | 164 | 7 | 11 | 0 | 6.40 |
| close_up_attack__yolo26s_ball_botsort | 300 | 222 | 15 | 16 | 2 | 17.63 |
| good_clip__yolo26n_ball_bytetrack | 300 | 149 | 1 | 10 | 0 | 6.38 |
| good_clip__yolo26s_ball_botsort | 300 | 212 | 4 | 12 | 1 | 17.08 |

All quality fields require independent labels and remain null. Detection presence is not recall, and selection availability is not accuracy.

The matched face jobs each emitted detections on 438/555 frames and 129 distinct raw trajectory IDs. The baseline selected output was available on 117/555 frames; SFace produced 74/555 frames and 8 reacquisition events. Thus this conservative candidate did not improve aggregate availability in this clip. It also emitted 62 appearance IDs, with 29 of them spanning multiple raw tracks. The second clip emitted 40 appearance IDs. These are fragmented appearance hypotheses, not counts of real people. Stable long-term identity remains unresolved.

The ball candidate is COCO class 32, `sports ball`, not a basketball-specific classifier. The actual overlays show basketball boxes in the supplied footage. Nano produced a box on 149-179 of 300 frames across the samples; small produced 212-242 of 300 frames. Without visible-ball ground truth these counts cannot establish recall or superiority. Selected-target availability was only 1-15 frames per 300-frame job because tracks fragment and selection does not silently replace its chosen ID. Therefore detection plus short trajectories now exists, but reliable continuous ball following is not established.

## Recommended next work, in order

1. **Create a small independently labeled evaluation set before adding more models.** Include explicit actor IDs, visible/absent frames, box centers and ball visibility for controlled exit/reentry, crossing, profile/occlusion and fast/small-ball cases. Start with short representative segments and known recording settings. This makes false merges, identity splits, missed balls and reacquisition assessable.
2. **Stabilize selected-target continuity.** For faces, evaluate high-resolution face crops, conservative multi-view appearance prototypes and track-to-identity evidence against those labels. For people viewed from behind or without a usable face, evaluate a body/face association path rather than pretending a face model recognizes an invisible face. Longer track buffers alone do not establish identity.
3. **Build a ball-specific recovery experiment.** Compare detector resolution/thresholds on visible-ball labels, then test a motion/scale-gated ball tracker with explicit short-gap recovery and ambiguity handling. Consider basketball fine-tuning only if measured missed/false boxes justify it. Preserve a clear lost state when confidence is insufficient.
4. **Run actual Windows/macOS validation.** Push/run the configured CI when authorized, and try representative real recordings and optional acceleration on those machines. Wheel resolution and mocks do not substitute for that evidence.
5. **Collect measured camera calibration.** Start with actual 12/25/35/60 mm positions and matched video geometry/focus/stabilization settings, then expand the focal range and validate continuous zoom separately. This unblocks physically meaningful yaw output.
6. **Integrate live capture and a simulated yaw controller after the vision evidence is adequate.** Confirm capture hardware, quantify queue/transport and optical-event latency, then validate direction, rate/acceleration limits and manual handoff before real motor actuation.

These priorities preserve the face/yaw MVP while treating basketball as an explicit additional target experiment. Embedded platform choice remains deferred. No labeled recognition accuracy, actual camera intrinsics, physical latency, motor readiness, Windows/macOS execution, or remote-CI pass is claimed.
