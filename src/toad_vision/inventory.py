"""Inventory external footage without inferring camera settings from file names."""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def inventory(folder: Path, output: Path, *, hashes: bool = False, exiftool: str | None = None) -> list[dict]:
    output.mkdir(parents=True, exist_ok=True)
    metadata_path = output / "metadata.csv"
    if metadata_path.exists():
        raise FileExistsError(f"Refusing to overwrite manually curated metadata: {metadata_path}")
    files = sorted(p for p in folder.rglob("*") if p.suffix.lower() in {".mp4", ".mov", ".mkv"})
    if not files:
        raise ValueError(f"No video files found under {folder}")
    camera_metadata = {}
    if exiftool:
        tags = ["-Make", "-Model", "-LensType", "-LensModel", "-LensID", "-FocalLength",
                "-ImageStabilization", "-FocusMode", "-DigitalZoom", "-ElectronicStabilization"]
        extracted = subprocess.check_output([exiftool, "-json", "-G1", *tags, *map(str, files)], text=True)
        camera_metadata = {str(Path(item["SourceFile"]).resolve()): item for item in json.loads(extracted)}
        (output / "camera_metadata.json").write_text(json.dumps(list(camera_metadata.values()), indent=2) + "\n")
    rows = []
    for path in files:
        process = subprocess.run(
            ["ffprobe", "-v", "error", "-show_format", "-show_streams", "-of", "json", str(path)],
            check=True, capture_output=True, text=True,
        )
        info = json.loads(process.stdout)
        stream = next(s for s in info["streams"] if s["codec_type"] == "video")
        camera = camera_metadata.get(str(path.resolve()), {})
        focal_tag = camera.get("ExifIFD:FocalLength")
        focal_value = float(re.search(r"[0-9]+(?:\.[0-9]+)?", str(focal_tag))[0]) if focal_tag else None
        rows.append({
            "file": os.path.relpath(path.resolve(), output.resolve()),
            "bytes": path.stat().st_size,
            "sha256": sha256_file(path) if hashes else None,
            "width": stream["width"], "height": stream["height"],
            "avg_frame_rate": stream["avg_frame_rate"],
            "nominal_frame_rate": stream["r_frame_rate"],
            "duration_s": float(info["format"]["duration"]),
            "frame_count": int(stream["nb_frames"]) if stream.get("nb_frames", "").isdigit() else None,
            "codec": stream["codec_name"], "pixel_format": stream.get("pix_fmt"),
            "format_tags": info["format"].get("tags", {}),
            "stream_tags": stream.get("tags", {}),
            "focal_mm": focal_value,
            "focal_source": "file_metadata_snapshot" if camera.get("ExifIFD:FocalLength") else None,
            "stabilization_metadata": camera.get("Panasonic:ImageStabilization"),
            "camera_model": camera.get("IFD0:Model"), "lens_metadata": camera.get("Panasonic:LensType"),
            "scene": None, "camera_motion": None,
            "continuous_zoom": None, "camera_provenance": "unconfirmed",
        })
    result = {"path_base": "inventory file parent", "ffprobe_version": subprocess.check_output(
        ["ffprobe", "-version"], text=True).splitlines()[0], "clips": rows,
        "total_duration_s": sum(r["duration_s"] for r in rows),
        "total_bytes": sum(r["bytes"] for r in rows)}
    (output / "inventory.json").write_text(json.dumps(result, indent=2) + "\n")
    fields = ["file", "sha256", "focal_mm", "scene", "subject_distance_m", "width", "height", "avg_frame_rate",
              "camera_motion", "continuous_zoom", "ibis", "ois", "e_stabilization", "focus_mode", "crop_mode",
              "capture_mode", "focal_source", "stabilization_metadata", "camera_provenance", "notes"]
    with metadata_path.open("w", newline="") as target:
        writer = csv.DictWriter(target, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--hashes", action="store_true", help="Read full source files to calculate SHA-256")
    parser.add_argument("--exiftool", help="Optional ExifTool executable for camera/lens/focal metadata")
    args = parser.parse_args()
    try:
        rows = inventory(args.folder, args.output, hashes=args.hashes, exiftool=args.exiftool)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(2, f"Inventory failed: {error}\n")
    print(f"Inventoried {len(rows)} clips; settings not present in metadata remain unknown.")


if __name__ == "__main__":
    main()
