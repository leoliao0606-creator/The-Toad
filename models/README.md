# Model assets

Run `python scripts/download_models.py` from the repository root. Large model binaries stay out of Git. The script uses official, versioned asset URLs, checks pinned SHA-256 digests, and writes `manifest.json` with origin, size, and digest. It never downloads additional weights during benchmark creation.

YuNet comes from the OpenCV Zoo commit recorded in the downloader. MediaPipe uses version 1 of the short-range BlazeFace float16 asset. YOLO26n/s use Ultralytics assets release v8.4.0. Source/model licenses remain those of their respective upstream projects; consult the linked model pages before redistributing assets.

The optional SFace recognition asset comes from a pinned OpenCV Zoo commit and is used by `configs/yunet_sface.json`. Download it with `python scripts/download_models.py yunet sface`. It produces in-memory appearance features; embeddings are never stored in run logs or on disk. Appearance IDs are experimental similarity hypotheses and reset with the backend session. They can be lost or mismatched after pose, lighting, scale, or visibility changes. The initial similarity/margin thresholds are configuration choices, not measured recognition accuracy.

- [OpenCV YuNet](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet)
- [OpenCV SFace](https://github.com/opencv/opencv_zoo/tree/main/models/face_recognition_sface)
- [OpenCV face detection and recognition tutorial](https://docs.opencv.org/4.x/d0/dd4/tutorial_dnn_face.html)
- [MediaPipe Face Detector](https://developers.google.com/edge/mediapipe/solutions/vision/face_detector)
- [Ultralytics YOLO26](https://docs.ultralytics.com/models/yolo26/)
