"""Import measured 12/60 mm photo fits as explicitly approximate viewer profiles."""

import argparse
import hashlib
import json
from pathlib import Path

from toad_vision.photo_calibration import import_photo_fit, discover_photo_profiles, bindings_from_inventory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-root", type=Path, default=Path("../calibration_results"))
    parser.add_argument("--output-root", type=Path, default=Path("calibrations/photo_estimates"))
    parser.add_argument("--bind-inventory", type=Path, help="Also generate source-hash bindings for compatible inventory clips")
    args = parser.parse_args()
    args.output_root.mkdir(parents=True, exist_ok=True)
    for focal in (12, 60):
        path = args.input_root / f"{focal}mm/calibration.json"
        source = path.read_bytes()
        data = import_photo_fit(json.loads(source), source_name=f"calibration_results/{focal}mm/calibration.json",
                                source_sha256=hashlib.sha256(source).hexdigest())
        target = args.output_root / f"photo_{focal}mm.json"
        target.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n", encoding="utf-8")
        print(f"Imported {target}: {data['usable_image_count']} actual views; photo_estimate only")
    if args.bind_inventory:
        profiles = discover_photo_profiles(Path.cwd(), profile_dir=args.output_root)
        bindings = bindings_from_inventory(json.loads(args.bind_inventory.read_text()), profiles)
        target = args.bind_inventory.parent / "viewer_photo_bindings.json"
        target.write_text(json.dumps(bindings, indent=2, allow_nan=False)+"\n", encoding="utf-8")
        print(f"Registered {len(bindings['bindings'])} source-hash bindings with focal-aware photo estimates")


if __name__ == "__main__":
    main()
