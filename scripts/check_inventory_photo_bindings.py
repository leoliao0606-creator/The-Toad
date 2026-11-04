"""Check real source hashes/decoding and automatic geometry using a synthetic backend."""

import argparse
import json
from pathlib import Path
from unittest.mock import patch

from toad_vision.types import BackendResult, Detection
from toad_vision.viewer_engine import ComparisonEngine


class FixtureBackend:
    metadata = {"device":"cpu", "scope":"synthetic detections; no detector accuracy check"}

    def process(self, image, timestamp_ms):
        h,w = image.shape[:2]
        return BackendResult([Detection((.4*w,.4*h,.6*w,.6*h),.99,"sports ball",7)])

    def close(self):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument("--output",type=Path,default=Path("results/focal_selection_review/inventory-check.json"))
    args = parser.parse_args()
    rows = []
    with patch("toad_vision.viewer_engine.create_backend",lambda config:FixtureBackend()):
        player = ComparisonEngine(args.root,auto_load=False,display_width=160)
        try:
            for video in player.catalog["videos"]:
                packet = player.control({"action":"load","mode":"inference","backend_id":"yunet",
                                         "video_id":video["id"],"device":"cpu"})
                for _ in range(2):
                    packet = player.control({"action":"step","delta":1})
                info = packet["session"]["calibration"]
                assert info is not None and info["focal_mm"] == video["focal_metadata_mm"],video["name"]
                angular = packet["frame"]["angular_motion"]
                assert angular["status"] == "available" and angular["approximate"] is True
                assert angular["control_eligible"] is False
                if info["interpolated"]:
                    assert info["usable_image_count"] == 0 and info["fit_rms_px"] is None
                rows.append({"source_name":video["name"],"focal_mm":info["focal_mm"],
                             "quality":info["validation_level"],"profile_id":info["profile_id"],
                             "actual_source_sha256":info["source_video_sha256"],
                             "direct_measured_views":info["usable_image_count"],
                             "endpoint_view_counts":info.get("endpoint_view_counts"),
                             "angular_status":angular["status"]})
        finally:
            player.close()
    if not rows:
        raise ValueError("No local inventory videos were available")
    report = {"scope":"Actual source hash/decode and geometry binding; detections are synthetic, not model quality evidence",
              "video_count":len(rows),"videos":rows}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print(json.dumps(report,indent=2))


if __name__ == "__main__":
    main()
