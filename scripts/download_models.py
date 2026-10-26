"""Fetch official, versioned model assets and record their SHA-256 digests."""

import argparse
import hashlib
import json
from pathlib import Path
import urllib.request


ASSETS = {
    "yunet": (
        "face_detection_yunet_2023mar.onnx",
        "https://media.githubusercontent.com/media/opencv/opencv_zoo/f12e12798e8314f7c074a6656816c048dcc95b7a/models/face_detection_yunet/face_detection_yunet_2023mar.onnx",
    ),
    "mediapipe": (
        "blaze_face_short_range.tflite",
        "https://storage.googleapis.com/mediapipe-models/face_detector/blaze_face_short_range/float16/1/blaze_face_short_range.tflite",
    ),
    "sface": (
        "face_recognition_sface_2021dec.onnx",
        "https://media.githubusercontent.com/media/opencv/opencv_zoo/ba91a3b91d00d76e86540d4013f944bd6b514e39/models/face_recognition_sface/face_recognition_sface_2021dec.onnx",
    ),
    "yolo26n": ("yolo26n.pt", "https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n.pt"),
    "yolo26s": ("yolo26s.pt", "https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26s.pt"),
}

EXPECTED_SHA256 = {
    "yunet": "8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4",
    "mediapipe": "b4578f35940bf5a1a655214a1cce5cab13eba73c1297cd78e1a04c2380b0152f",
    "sface": "0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79",
    "yolo26n": "9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef",
    "yolo26s": "646f8bc3fe0a656803d95c294f7852321748cb29d13466a1af8862e2db384a1b",
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", nargs="*", help="Asset names: " + ", ".join(ASSETS))
    parser.add_argument("--output", type=Path, default=Path("models"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    manifest_path = args.output / "manifest.json"
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    for name in args.models or list(ASSETS):
        if name not in ASSETS:
            parser.error(f"Unknown model: {name}")
        filename, url = ASSETS[name]
        destination = args.output / filename
        if not destination.exists():
            temporary = destination.with_suffix(destination.suffix + ".part")
            try:
                with urllib.request.urlopen(url, timeout=90) as source, temporary.open("wb") as target:
                    for chunk in iter(lambda: source.read(1024 * 1024), b""):
                        target.write(chunk)
                temporary.replace(destination)
            finally:
                temporary.unlink(missing_ok=True)
        digest = hashlib.sha256(destination.read_bytes()).hexdigest()
        if digest != EXPECTED_SHA256[name]:
            raise ValueError(f"Model does not match pinned official asset digest: {destination}")
        prior = manifest.get(name)
        if prior and prior["sha256"] != digest:
            raise ValueError(f"Existing model hash changed: {destination}")
        manifest[name] = {"file": filename, "url": url, "sha256": digest, "bytes": destination.stat().st_size}
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        print(f"{name}: {destination} SHA-256 {digest}")


if __name__ == "__main__":
    main()
