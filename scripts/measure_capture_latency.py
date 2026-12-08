"""Measure glass-to-process latency of a capture chain with a flashing screen.

Point the camera at this computer's screen. The script shows a full-screen window
that alternates black/white, and timestamps when each captured frame reaches this
process. Latency = arrival of the first frame showing the change - time the change
was submitted to the display.

What the number includes: display/compositor latency, camera exposure and processing,
HDMI, capture-card encoding, USB, and MJPEG decoding. Display latency is NOT removed,
so the result is an upper bound for camera-to-process latency. Resolution is limited
by the capture frame period (16.7 ms at 60 FPS).

Example:
  python scripts/measure_capture_latency.py --device /dev/video4 --trials 20
  # iPhone DroidCam MJPEG over USB (after `iproxy 4747:4747`):
  python scripts/measure_capture_latency.py --device http://127.0.0.1:4747/video --trials 20
Press Esc in the flashing window to abort.
"""

from __future__ import annotations

import argparse
import json
import platform
import statistics
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

SMALL = (160, 90)  # analysis resolution; enough to find a screen region


class Grabber(threading.Thread):
    """Read frames continuously and keep (arrival_time, small gray image)."""

    def __init__(self, capture):
        super().__init__(daemon=True)
        self.capture = capture
        self.frames: deque[tuple[float, np.ndarray]] = deque(maxlen=2000)
        self.lock = threading.Lock()
        self.running = True

    def run(self):
        while self.running:
            ok, image = self.capture.read()
            arrival = time.perf_counter()
            if not ok:
                continue
            gray = cv2.cvtColor(cv2.resize(image, SMALL, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
            with self.lock:
                self.frames.append((arrival, gray.astype(np.float32)))

    def since(self, start: float) -> list[tuple[float, np.ndarray]]:
        with self.lock:
            return [item for item in self.frames if item[0] > start]


def show(window: str, value: int, size: tuple[int, int]) -> float:
    cv2.imshow(window, np.full((size[1], size[0]), value, np.uint8))
    cv2.waitKey(1)
    return time.perf_counter()


def wait(seconds: float, window: str) -> bool:
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        if cv2.waitKey(5) & 0xFF == 27:
            return False
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--device", default="/dev/video4")
    parser.add_argument("--size", default="1920x1080")
    parser.add_argument("--fps", type=float, default=60.0)
    parser.add_argument("--fourcc", default="MJPG")
    parser.add_argument("--trials", type=int, default=20)
    parser.add_argument("--period", type=float, default=0.6, help="Seconds each black/white state is held")
    parser.add_argument("--out", type=Path, default=Path("results/capture_latency"))
    parser.add_argument("--window-pos", metavar="X,Y",
                        help="Desktop coordinate inside the monitor to flash on (see `xrandr --listmonitors`)")
    args = parser.parse_args()
    width, height = (int(v) for v in args.size.lower().split("x"))

    # A URL (e.g. a phone app's MJPEG stream) is read with FFmpeg; the sender fixes its
    # size and rate, so --size/--fps/--fourcc apply only to V4L2 devices.
    is_stream = "://" in args.device
    source = int(args.device) if args.device.isdigit() else args.device
    if is_stream:
        backend = cv2.CAP_FFMPEG
    else:
        backend = cv2.CAP_V4L2 if platform.system() == "Linux" else cv2.CAP_ANY
    capture = cv2.VideoCapture(source, backend)
    if not capture.isOpened():
        print(f"Cannot open {args.device}; close other programs using it", file=sys.stderr)
        return 1
    if not is_stream:
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc.upper()))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        capture.set(cv2.CAP_PROP_FPS, args.fps)
    grabber = Grabber(capture)
    grabber.start()

    window = "latency flash"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    if args.window_pos:
        x, y = (int(v) for v in args.window_pos.split(","))
        cv2.moveWindow(window, x + 50, y + 50)
        cv2.waitKey(50)
    cv2.setWindowProperty(window, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    canvas = (1280, 720)
    try:
        # Calibration: locate the screen in the camera image from the black/white difference.
        show(window, 0, canvas)
        if not wait(2.5, window):  # includes capture-card signal lock (~1 s measured)
            return 130
        black = [g for _, g in grabber.since(time.perf_counter() - 0.5)]
        show(window, 255, canvas)
        if not wait(1.5, window):
            return 130
        white = [g for _, g in grabber.since(time.perf_counter() - 0.5)]
        if not black or not white:
            print("No frames arrived from the capture device", file=sys.stderr)
            return 1
        diff = np.mean(white, axis=0) - np.mean(black, axis=0)
        if diff.max() < 30:
            print(f"Screen not visible to the camera: max brightness change {diff.max():.1f} < 30 levels. "
                  "Aim the camera at the flashing screen and retry.", file=sys.stderr)
            return 3
        roi = diff > 0.5 * diff.max()
        level_black = float(np.mean(black, axis=0)[roi].mean())
        level_white = float(np.mean(white, axis=0)[roi].mean())
        threshold = (level_black + level_white) / 2

        trials, state = [], 255
        for i in range(args.trials):
            state = 0 if state == 255 else 255
            submitted = show(window, state, canvas)
            if not wait(args.period, window):
                return 130
            hit = None
            for arrival, gray in grabber.since(submitted):
                level = float(gray[roi].mean())
                if (level > threshold) if state == 255 else (level < threshold):
                    hit = arrival
                    break
            trials.append({"trial": i, "to": "white" if state == 255 else "black",
                           "latency_ms": None if hit is None else round((hit - submitted) * 1000, 1)})
    finally:
        grabber.running = False
        grabber.join(timeout=2)
        frame_size = f"{int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))}"
        capture.release()
        cv2.destroyAllWindows()

    values = [t["latency_ms"] for t in trials if t["latency_ms"] is not None]
    arrivals = [a for a, _ in grabber.frames]
    receive_fps = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 else None
    report = {
        "device": args.device,
        "requested": None if is_stream else {"size": args.size, "fps": args.fps, "fourcc": args.fourcc},
        "frame_size": frame_size,
        "receive_fps": receive_fps and round(receive_fps, 2),
        "screen_roi_fraction": round(float(roi.mean()), 3),
        "levels": {"black": round(level_black, 1), "white": round(level_white, 1)},
        "latency_ms": values and {
            "median": round(statistics.median(values), 1), "min": min(values), "max": max(values),
            "n": len(values), "missed": len(trials) - len(values)},
        "trials": trials,
        "includes": ("display + phone camera + app JPEG encode + stream transport + decode; display latency not removed"
                     if is_stream else
                     "display + camera + HDMI + capture card + USB + decode; display latency not removed"),
    }
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / f"latency_{datetime.now():%Y%m%d_%H%M%S}.json"
    path.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "trials"}, indent=2))
    print(f"Saved {path}")
    return 0 if values else 4


if __name__ == "__main__":
    sys.exit(main())
