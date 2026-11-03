# Footage and calibration protocol

The GH5 II/Leica dataset below is the current calibration experiment, not a prerequisite for demonstrating detection on another camera. Each physical camera and capture mode needs its own calibration. Commands assume the environment from the root README is active.

## Current evidence

The user confirmed that all 19 files in the sibling `test_footage_1` directory came from the GH5 II + Leica 12-60mm. ExifTool independently reports DC-GH5M2 and the matching lens for all 19 files. See `data/camera_metadata.json` for original metadata and `data/inventory.json` for SHA-256 and stream properties. Paths in inventory and metadata CSV are relative to their containing directory.

File-level physical focal lengths include 12, 16, 20, 23, 24, 25, 27, 34, 50, 52, 54, and 60 mm. These are metadata snapshots; they do not establish that zoom stayed fixed for a clip. Do not substitute the separate 35mm-equivalent field. Metadata reports Dual2 IS; the individual IBIS/OIS/processing configuration remains unverified.

As of 2026-10-30, measured still-image fits exist from 8 views at 12 mm and 5 at 60 mm, all 5184×3888. The supplied board has 10×7 inner corners and a user-confirmed measured 24 mm square edge. These fits are preliminary photo evidence, not a matching 3840×2160 video calibration. The current loader requires at least 10 usable views and the external reports use a different schema. Read the [integration review and diagrams](calibration-integration.md) for actual errors and the conditions needed to use them.

`data/metadata.csv` retains unknown fields as empty cells. A filename such as `bad_tracking` is a user label, not a measured algorithm result. Scenes and zoom timecourses require review; thumbnails alone cannot verify them.

## Recording matrix

Proposed fixed physical focal lengths: 12, 18, 25, 35, 50, and 60 mm. If the ring cannot precisely set a value, record the actual metadata/ring value and its uncertainty. Minimum first collection: 12 / 25 / 35 / 60 mm.

At each focal length record these scenes and label the selected subject consistently:

| Scene | Subject action | Camera action | Purpose |
| --- | --- | --- | --- |
| static_face | Face forward, then profile | Tripod, stationary | Small/large face baseline |
| lateral_walk | Walk left/right and return | Stationary | Yaw error and association |
| turn_around | Profile, turn away, return | Stationary | Loss/reacquisition |
| occlusion | Brief and longer obstruction | Stationary | Loss behavior |
| two_people_crossing | Two actors cross | Stationary | Selection/identity ambiguity |
| camera_pan | Actor still, then moving | Deliberate horizontal pan | Camera motion |
| fast_motion | Fast lateral/approach movement | Stationary and pan | Blur and rapid scale change |

Also record a continuous optical 12-to-60-to-12 mm zoom with time markers; do not claim calibrated angles without synchronized per-frame focal length and a validated zoom model. Create one series with subject distance fixed and another with approximately matched face pixel size across focal lengths to distinguish focal effects from target-size effects.

Record camera model, lens, physical focal length and whether fixed, distance, original resolution/frame rate/codec, shutter, aperture, ISO, white balance, focus mode/distance, IBIS/OIS/e-stabilization, digital crop/zoom, recording route, and any capture-device scaling. Keep camera settings consistent within a comparison. GH5 II internal recordings here are 4K 29.97 fps; do not relabel them as 60 fps.

## Chessboard calibration

Generate a board with 9 by 6 **inner corners**, then print it with a flat white border and mount on a rigid flat surface:

The following 9×6 / 25 mm commands are generic examples for a newly generated board. For the user's existing printed board, use **10×7 inner corners and the measured 24 mm square edge** instead; do not infer the actual printer scale from the template's 25 mm text.

```bash
python -m toad_vision.calibration board --columns 9 --rows 6 --square-mm 25 --pixels-per-square 100 --output results/chessboard.png
```

The PNG records raster square spacing, not physical printer scale. Disable print-to-fit, measure the actual printed square edge with a ruler, and supply that measured size to `fit`. Preserve a visible border outside the board. Never assume a 100-pixel square prints as 25 mm.

For each focal length and capture mode collect 15-25 sharp frames with varied board position, tilt, distance, and scale, including corners and image edges. Use the exact video geometry/capture route expected by the controller. Prefer IBIS/OIS/e-stabilization disabled for initial calibration; validate the eventual stabilization mode separately. Fix focus and document focus breathing. Keep held-out views for independent reprojection checks.

```bash
python -m toad_vision.calibration fit --images data/calibration/25mm --columns 9 --rows 6 --square-mm 25 --focal-mm 25 --capture-mode gh5ii_4k2997_isoff_manualfocus --output results/calibration/25mm.json
```

Fitting requires at least 10 usable nonduplicate corner views of identical dimensions. This minimum and duplicate rejection do not establish sufficient pose diversity. Inspect rejection reports, per-view RMS, coverage, tilted views, and held-out behavior; repeat poor coverage. Low training reprojection RMS alone does not establish accurate intrinsics. A pinhole radial/tangential OpenCV model is implemented; no fisheye model or automatic outlier pruning is assumed.

Each successful artifact includes source geometry, capture mode, physical focal length, K, distortion, fitted RMS and per-view errors, image counts, and input image hashes. Reprojection-error units refer to `fit_image_size`; derived resize/crop artifacts preserve that fitting provenance. Measured external still-image reports exist, but no accepted runtime video artifact is supplied yet.

## From pixels to yaw

The benchmark restores detections to original source pixels before calling `cv2.undistortPoints`. A normalized camera ray `(x, y, 1)` gives `yaw_error_rad = atan2(x, 1)`. Right of optical center is positive camera-relative yaw. Motor wiring/sign and camera-to-gimbal alignment still require measurement.

Only use calibration with matching focal length, capture mode, and image geometry. `transform_intrinsics` explicitly applies a known crop and resize; it cannot compensate unknown stabilization/capture processing. Continuous zoom currently supports tracking and pixel logs; angular output stays uncalibrated. The CLI refuses fixed-focal calibration when config `continuous_zoom` is true.

## Later live capture

Capture equipment has not been confirmed. Verify the actual GH5 II output mode and the capture device before selecting V4L2/GStreamer options. A laptop HDMI output is not a video input. Match calibration to the resulting live crop/resize. A later latest-frame buffer must record receive time, processing time, dropped frames, and queue age; physical scene-to-result latency needs a separately timed optical event or synchronized capture experiment.
