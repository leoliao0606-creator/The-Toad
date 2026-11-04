"""Live preview of a camera or HDMI-to-USB capture device.

This is a capture check only: it shows frames, measured receive FPS, and can save
snapshots or recordings. It does not track, compute angles, or drive motors.
Measured FPS is the rate frames arrive in this process, not sensor-to-output latency.

Examples:
  python scripts/preview_capture.py --list
  python scripts/preview_capture.py --device /dev/video4 --size 1920x1080 --fps 60
  python scripts/preview_capture.py --device 4 --snapshot 5 --out results/capture_check
Keys in the window: s = save snapshot, r = start/stop recording, q or Esc = quit.
"""

from __future__ import annotations

import argparse
import json
import platform
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np


def list_devices() -> list[dict]:
    """Return capture devices. Linux reads names from sysfs; other OSes probe indexes."""
    devices = []
    sysfs = Path("/sys/class/video4linux")
    if platform.system() == "Linux" and sysfs.is_dir():
        for node in sorted(sysfs.iterdir(), key=lambda p: int(p.name.removeprefix("video") or 0)):
            name = (node / "name").read_text().strip()
            index = int((node / "index").read_text().strip())
            # index 0 is the image stream; other indexes of the same device are metadata nodes.
            devices.append({"device": f"/dev/{node.name}", "name": name, "image_node": index == 0})
        return devices
    for i in range(10):
        capture = cv2.VideoCapture(i)
        if capture.isOpened():
            devices.append({"device": str(i), "name": "unknown (index probe)", "image_node": True})
        capture.release()
    return devices


def open_capture(device: str, fourcc: str, width: int, height: int, fps: float) -> cv2.VideoCapture:
    source: int | str = int(device) if device.isdigit() else device
    backend = cv2.CAP_V4L2 if platform.system() == "Linux" else cv2.CAP_ANY
    capture = cv2.VideoCapture(source, backend)
    if not capture.isOpened():
        raise RuntimeError(f"Cannot open capture device {device}")
    # FOURCC must be set before size/FPS on V4L2, otherwise the driver may reject the mode.
    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    capture.set(cv2.CAP_PROP_FPS, fps)
    # Do not set CAP_PROP_BUFFERSIZE=1: measured on the UGREEN 15389 at 1080p60 MJPG, one
    # V4L2 buffer halves the receive rate to 30 FPS; the default 4 buffers sustain 60 FPS.
    return capture


def negotiated_mode(capture: cv2.VideoCapture) -> dict:
    code = int(capture.get(cv2.CAP_PROP_FOURCC))
    return {
        "fourcc": "".join(chr((code >> 8 * i) & 0xFF) for i in range(4)),
        "width": int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
        "height": int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
        "driver_fps": capture.get(cv2.CAP_PROP_FPS),
    }


def frame_stats(image: np.ndarray) -> dict:
    """Simple signal check: a dark, low-variance frame usually means no HDMI input."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return {"mean_luma": round(float(gray.mean()), 1), "std_luma": round(float(gray.std()), 1)}


def wait_for_signal(capture, timeout_s: float, min_std: float = 2.0) -> float | None:
    """Return seconds until a non-uniform frame arrives, or None on timeout.

    Measured on the UGREEN 15389: it emits uniform dark frames for about 1 s after
    the device is opened, before it locks onto the HDMI input.
    """
    start = time.perf_counter()
    while time.perf_counter() - start < timeout_s:
        ok, image = capture.read()
        if ok and frame_stats(image)["std_luma"] > min_std:
            return time.perf_counter() - start
    return None


def run_snapshot(capture, mode, count: int, out: Path, signal_timeout: float) -> int:
    out.mkdir(parents=True, exist_ok=True)
    lock_s = wait_for_signal(capture, signal_timeout)
    if lock_s is None:
        print(f"No image signal within {signal_timeout} s: only uniform frames arrived. "
              "Check the camera HDMI output, cable, and that no other program holds the device.",
              file=sys.stderr)
        return 2
    stamps, saved = [], []
    for i in range(count):
        ok, image = capture.read()
        stamps.append(time.perf_counter())
        if not ok:
            print(f"Frame {i}: read failed", file=sys.stderr)
            continue
        path = out / f"snapshot_{i:03d}.jpg"
        cv2.imwrite(str(path), image)
        saved.append({"file": path.name, "shape": list(image.shape), **frame_stats(image)})
    # Receive rate over a separate burst without disk writes in between.
    burst = []
    for _ in range(120):
        if capture.read()[0]:
            burst.append(time.perf_counter())
    measured = (len(burst) - 1) / (burst[-1] - burst[0]) if len(burst) > 1 else None
    report = {"mode": mode, "signal_lock_s": round(lock_s, 2),
              "measured_receive_fps_120_frames": measured and round(measured, 2),
              "frames": saved, "note": "Receive FPS is not sensor-to-output latency."}
    (out / "capture_report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return 0 if saved else 1


def run_window(capture, mode, out: Path, fps: float) -> int:
    window = "The Toad capture preview"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    arrivals: deque[float] = deque(maxlen=60)
    writer = None
    while True:
        ok, image = capture.read()
        if not ok:
            print("Read failed; device disconnected or mode unsupported", file=sys.stderr)
            break
        arrivals.append(time.perf_counter())
        rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 else 0.0
        if writer is not None:
            writer.write(image)
        shown = image.copy()
        stats = frame_stats(image)
        text = (f"{mode['width']}x{mode['height']} {mode['fourcc']}  recv {rate:5.1f} fps  "
                f"luma {stats['mean_luma']}" + ("  REC" if writer is not None else ""))
        cv2.putText(shown, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(shown, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.imshow(window, shown)
        key = cv2.waitKey(1) & 0xFF
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        if key in (ord("q"), 27):
            break
        if key == ord("s"):
            out.mkdir(parents=True, exist_ok=True)
            path = out / f"snapshot_{stamp}.png"
            cv2.imwrite(str(path), image)  # saves the clean frame without the overlay
            print(f"Saved {path}")
        if key == ord("r"):
            if writer is None:
                out.mkdir(parents=True, exist_ok=True)
                path = out / f"recording_{stamp}.avi"
                writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), fps,
                                         (image.shape[1], image.shape[0]))
                print(f"Recording to {path} (container FPS is the requested {fps}, not measured)")
            else:
                writer.release()
                writer = None
                print("Recording stopped")
        if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
            break
    if writer is not None:
        writer.release()
    cv2.destroyAllWindows()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--list", action="store_true", help="List capture devices and exit")
    parser.add_argument("--device", default="0", help="Device path (/dev/video4) or index (4)")
    parser.add_argument("--size", default="1920x1080", help="Requested WIDTHxHEIGHT")
    parser.add_argument("--fps", type=float, default=60.0, help="Requested FPS")
    parser.add_argument("--fourcc", default="MJPG", help="Pixel format: MJPG or YUYV")
    parser.add_argument("--out", type=Path, default=Path("results/capture_preview"))
    parser.add_argument("--snapshot", type=int, metavar="N",
                        help="Headless: save N frames plus capture_report.json, no window")
    parser.add_argument("--signal-timeout", type=float, default=5.0,
                        help="Seconds --snapshot waits for a non-uniform frame before reporting no signal")
    args = parser.parse_args()

    if args.list:
        for item in list_devices():
            role = "image" if item["image_node"] else "metadata"
            print(f"{item['device']:<14} {role:<9} {item['name']}")
        return 0
    try:
        width, height = (int(v) for v in args.size.lower().split("x"))
    except ValueError:
        parser.error("--size must look like 1920x1080")
    if len(args.fourcc) != 4:
        parser.error("--fourcc must be four characters, e.g. MJPG or YUYV")

    capture = open_capture(args.device, args.fourcc.upper(), width, height, args.fps)
    try:
        mode = negotiated_mode(capture)
        if (mode["width"], mode["height"]) != (width, height):
            print(f"Driver chose {mode['width']}x{mode['height']} instead of {width}x{height}", file=sys.stderr)
        if args.snapshot:
            return run_snapshot(capture, mode, args.snapshot, args.out, args.signal_timeout)
        return run_window(capture, mode, args.out, args.fps)
    finally:
        capture.release()


if __name__ == "__main__":
    sys.exit(main())
