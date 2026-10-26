# GUI Device Selection Implementation Plan

> **For Hermes:** Use subagent-driven-development skill to implement this plan task-by-task.

**Goal:** Choose CPU or an available accelerator in the local comparison viewer without editing configuration files.

**Architecture:** Fresh-inference load requests carry a device override, resolved by the existing backend. A lazy capabilities endpoint supplies GUI choices. Saved runs retain their recorded device; CPU-only face adapters expose that limitation directly.

**Tech Stack:** Existing Python HTTP/OpenCV/backend modules, plain JavaScript/CSS, pytest and actual headless browser checks.

## Task 1: Device choices and load override

**Files:** `devices.py`, `viewer_engine.py`, `viewer.py`, `tests/test_devices.py`, `tests/test_viewer.py`.

1. Write meaningful tests for mocked available/unavailable CUDA/MPS, absent optional Torch, per-load overrides, actual/requested device metadata, invalid face-device choices and saved-run immutability.
2. Add lazy device discovery with auto/CPU, named CUDA indices, and MPS availability/reasons; expose `GET /api/devices`. Discovery failures must not break the CPU viewer. Do not probe Torch merely to replay saved logs or use a CPU-only face model.
3. Accept `device` on fresh `load` commands only, validate it, and override a copied configuration without changing files. CPU-only face backends reject unsupported explicit devices. Record requested and resolved device in session metadata.
4. Add supported device types/default choice to backend catalog metadata. Preserve recorded-device semantics and current error reporting.
5. Run focused tests, obtain independent specification review and then quality review.

## Task 2: GUI control

**Files:** `viewer_assets/index.html`, `viewer.js`, `viewer.css`.

1. Add an English Device selector alongside the model choice, with Auto, CPU, available CUDA GPUs, and Apple MPS where supported.
2. CPU-only face models display CPU and a brief explanation. Unavailable/unsupported choices cannot be selected. Saved replay uses its original device and offers no override.
3. Apply selection with Load comparison; make reinitialization/reset behavior clear. Display the requested choice separately from actual execution. Avoid stale discovery responses changing another model's choices.
4. Preserve responsive layout, accessibility, keyboard controls and playback synchronization.
5. Obtain independent spec and quality review, then test the actual GUI with CPU and CUDA on the available laptop. MPS behavior is mocked here until an actual Mac is available.

## Task 3: Integration

1. Restart the existing local viewer after final code is ready.
2. Verify actual CPU and CUDA inference through the GUI, CPU-only face restrictions, and saved-run device immutability.
3. Run the full regression suite, dependency and English-only checks. Add one brief README operation sentence and keep detailed setup in linked documentation.
4. Leave the viewer usable and explain how to change device, what Auto means, and which models support acceleration.
