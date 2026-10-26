"""Run sequential, comparable replay jobs from an explicit video/config matrix."""

import argparse
import json
from pathlib import Path

from toad_vision.benchmark import run_benchmark


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", type=Path, default=Path("configs/smoke_suite.json"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-frames", type=int, default=120)
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--overlay", action="store_true")
    args = parser.parse_args()
    if args.output.exists() and any(args.output.iterdir()):
        parser.error("Suite output must be absent or empty")
    suite = json.loads(args.suite.read_text())
    root = args.suite.resolve().parent.parent
    args.output.mkdir(parents=True, exist_ok=True)
    entries = []
    for video in suite["videos"]:
        for config in suite["configs"]:
            name = f"{Path(video).stem}__{Path(config).stem}"
            job_output = args.output / name
            try:
                summary = run_benchmark(root / video, root / config, job_output,
                                        max_frames=args.max_frames, warmup=args.warmup,
                                        overlay=args.overlay)
                entry = {"name": name, "status": "complete", "summary": summary}
            except Exception as error:
                entry = {"name": name, "status": "failed", "error": str(error)}
            entries.append(entry)
            (args.output / "suite.json").write_text(json.dumps(entries, indent=2, allow_nan=False) + "\n")
            print(f"{name}: {entry['status']}", flush=True)
    if any(entry["status"] != "complete" for entry in entries):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
