# Distortion, focal length, and calibration integration

_Calibration review · 2026-10-30 · viewer integration updated 2026-11-03 · start with the [visual system guide](visual-guide.md)_

---

The benchmark and fresh viewer remove distortion from a **selected target point** before computing yaw. With matching calibration, both also map the filter's matching position/velocity into camera-relative yaw rate. The viewer exposes strict calibration upload and an explicit [photo-estimate path](photo-calibration-estimates.md). The existing 12/60 mm fits can now produce approximate numeric rates under declared video-mapping/fixed-focal assumptions; validated video geometry remains unestablished.

## 🔍 1. Does distortion depend on focal length?

For a zoom lens, changing the zoom setting changes its optical configuration. Calibrated focal length, principal point and distortion coefficients can change with zoom/focus. A separate measured model is therefore needed for each fixed state, or a separately validated zoom-dependent model. There is no universal rule that distortion strength must increase or decrease monotonically with the millimeter focal-length label. Zoom-calibration research explicitly measures parameter variation across lens settings.[^1]

Three quantities should be kept distinct:

| Quantity | Example from these fits | Meaning |
| --- | --- | --- |
| Physical focal length | EXIF 12 mm or 60 mm | Lens setting used to group observations |
| Pixel focal length | $f_x\approx3777$ or $18071$ px | Image-to-ray scale in K |
| Distortion coefficients | $k_1\approx-0.04266$ or $+0.02799$ | Dimensionless deviations in normalized coordinates |

“Dimensionless” does not mean “independent of zoom.” In the simplified radial model,

$$
x_d=x(1+k_1r^2),\quad y_d=y(1+k_1r^2),\quad
r^2=x^2+y^2,\quad u=f_xx_d+c_x.
$$

Both the coefficients and the pixel-to-normalized-coordinate mapping matter. For an ideal point on the horizontal principal line, let $u_0=f_xx+c_x$. Its forward horizontal displacement is

$$
u_d-u_0=f_xk_1x^3=k_1\frac{(u_0-c_x)^3}{f_x^2}.
$$

Thus even equal numerical $k_1$ values would not imply equal pixel displacement at the same pixel offset with different $f_x$. Comparing $|k_1|$ alone is not a complete distortion comparison. This is an illustration of the model equations, not a claim that $k_1$ remains fixed when zooming. OpenCV and MathWorks document the pixel and normalized coordinate conventions.[^2][^3]

For our data, the 12 mm fit has negative $k_1$ and the 60 mm fit a small positive value. The 60 mm $k_1$ conditional standard deviation, about 0.03354, exceeds the estimate 0.02799; its sign is not reliably established by these five views. These are fits to camera-produced JPEGs, not direct measurements of unprocessed optical distortion. We have not determined whether or how much the camera already corrected those JPEGs.

The practical rule is: **same optics state and capture mapping, same calibration; change them, verify or recalibrate**. Pure known image resizing/cropping changes K while leaving the normalized distortion coefficients unchanged. That is different from physically changing the zoom.[^2]

## 📍 2. The existing point-undistortion path

![Implemented point correction: an actual selected source-pixel center passes matching calibration checks, undistortPoints, and atan2 to a benchmark log](diagrams/point-undistortion.svg)

<details>
<summary>Editable Mermaid source: point-undistortion integration</summary>

<!-- diagram: point-undistortion -->
```mermaid
flowchart TB
    accTitle: Existing Point Undistortion Integration
    accDescr: The benchmark validates a calibration against the recording, then undistorts an actual selected source pixel to compute a ray and yaw. A missing target produces no angle.
    load["Load accepted calibration<br/>focal length and capture mode match"] --> geometry["Check recording dimensions<br/>assert_frame_geometry"]
    target{"Actual selected target?"} -->|yes| center["Selected center in source pixels<br/>after inference-coordinate restoration"]
    target -->|no| missing["yaw_error_rad = null"]
    center --> undistort["cv2.undistortPoints<br/>source pixel to normalized x, y"]
    geometry --> undistort
    undistort --> angle["atan2 of x and 1<br/>camera-relative yaw, radians"]
    angle --> log["Benchmark frames.jsonl<br/>no motor command"]
```

</details>

---

This is the appropriate initial route for single-target yaw because geometry needs only the chosen observation. Detection, association, box drawing, user clicks and pixel-motion estimation can stay in the original image coordinate system. It avoids resampling a full image merely to convert one point. No measured speedup is claimed here.

The code path is:

| Stage | Code | Input → output |
| --- | --- | --- |
| Load and match | `geometry.load_calibration` | Repository JSON plus requested focal/mode → validated Calibration |
| Match dimensions | `geometry.assert_frame_geometry` | Recording dimensions/mode → accept or raise |
| Restore pixels | `benchmark._source_detection` | Inference box/center → source box/center |
| Remove point distortion | `geometry.pixel_to_yaw` | Source `(u,v)` plus K,d → normalized `(x,y)` |
| Compute yaw | `geometry.pixel_to_yaw` | `(x,y,1)` → `atan2(x,1)` radians |
| Publish or withhold | `benchmark.run_benchmark` | Actual selection plus geometry → yaw, otherwise `None` |

`cv2.undistortPoints` without `P` returns normalized coordinates. Passing those values as if they were image pixels would be a coordinate error. Likewise, using inference coordinates with a source-resolution K would give the wrong ray. Correcting the center of a detected box defines this project's target ray; it is not the same as rectifying all box boundaries and recomputing their center, because distortion is nonlinear.[^2]

Current behavior differs by workflow:

| Workflow | Current angular behavior |
| --- | --- |
| Offline benchmark | Optional `--calibration`, exact focal/mode/size checks, point yaw and filtered yaw-rate telemetry |
| Fresh viewer inference | Calibration upload, exact size/focal/mode checks and operator confirmation of fixed capture state; observed yaw and yaw rate when eligible |
| Explicit photo estimate | Preserve measured 8/5-view endpoint fits, assume crop/resize and constant focal state, publish visibly approximate angular telemetry; strict acceptance is not bypassed |
| Saved-run viewer | Displays saved angular telemetry when present; old logs show unavailable. Does not retroactively recalibrate or alter logs |
| Ball-gap prediction | Advisory only; never promoted to a selected target, yaw or angular velocity |

The viewer uses the same calibration validation policy as `load_calibration`, then binds the accepted artifact to the currently loaded video. Every source/model Load clears that binding. Apply/Clear pauses playback and restarts motion warmup. Rejected uploads retain the previous valid binding. Capture-mode text and an operator confirmation do not independently prove the physical lens state; matching capture and held-out validation are still required. Image and angular telemetry are published together, with no rates during loss or warmup.

## 🖼️ 3. What whole-frame undistortion would change

![Alternative whole-image path: build a pixel remapping for a matched calibration, remap each frame, and use a consistent rectified coordinate system downstream](diagrams/full-frame-undistortion.svg)

<details>
<summary>Editable Mermaid source: whole-frame alternative</summary>

<!-- diagram: full-frame-undistortion -->
```mermaid
flowchart TB
    accTitle: Proposed Whole Frame Undistortion Alternative
    accDescr: Whole-image correction would remap pixels before detection and require all downstream coordinates to refer to the rectified image. It is not the current inference pipeline.
    calibration["Matching K and distortion<br/>choose output K_new and canvas"] --> map["Build remap once per geometry<br/>initUndistortRectifyMap"]
    original["Decoded original frame"] --> remap["Remap each frame<br/>interpolate source pixels"]
    map --> remap
    remap --> backend["Detect and track<br/>in rectified-image coordinates"]
    backend --> downstream["Selection, clicks, motion and logs<br/>all use declared rectified coordinates"]
    downstream --> ray["Geometry uses K_new<br/>no second lens undistortion"]
```

</details>

---

Whole-frame correction is useful if the detector itself needs a rectilinear image, or for a visual comparison experiment. It introduces interpolation and possibly a new border/crop; performance and detection changes must be measured. With fixed geometry, compute the mapping once using `initUndistortRectifyMap`, then use `remap` per frame rather than rebuilding maps every time.[^2]

This is a coordinate-contract change. If inference uses a rectified frame, detections, selected centers, click mapping, motion history, overlays and saved logs must declare the rectified space. To compare a rectified right panel with a distorted original left panel, corresponding locations require the remapping, not just a shared display scale. Clear tracker/history when switching modes.

Do not remap the image and then call the original K,d point-undistortion on an already rectified point: that corrects distortion twice. A point in a rectified frame with output matrix K_new is converted using K_new and zero lens distortion. If the output is cropped to an ROI, update the principal point by that crop too.

The current viewer shows original versus annotated versions of the same distorted frame. Its image-center cross is not a calibrated optical-axis marker. Whole-frame correction remains an alternative to evaluate; it has not been inserted into the detector or viewer by this review.

## 📐 4. What the new measured photos establish

The local workspace now contains 13 JPEG exposures with matching RAW files. The RAW files are paired exposures, not additional viewpoints. The printed grid has 11×8 squares, 10×7 inner corners, and a user-confirmed measured square edge of **24 mm**, despite its template's 25 mm label. Each group was calibrated separately using stored JPEG orientation, with EXIF automatic rotation ignored.

| Evidence | 12 mm | 60 mm |
| --- | ---: | ---: |
| Usable JPEG views | 8 | 5 |
| Image dimensions | 5184×3888 | 5184×3888 |
| Training reprojection RMS | 1.758228 px | 3.147230 px |
| Leave-one-image-out score | 1.992985 px | 3.743671 px |
| Model | one free radial coefficient | one free radial coefficient |
| Runtime-ready video artifact | No | No |

Training RMS measures how well the fitted model explains its fitting points. The leave-one-view score additionally refits the other views, estimates held-out pose from part of its corners, and scores the remaining corners. Window/model selection used the same small collection; this is a diagnostic, not independent test-set accuracy. The 60 mm leave-one-out vertical principal point spans approximately 1472–2271 pixels, so its instability is material.

The [English review JSON](measurements/2026-10-30-calibration/review.json) preserves K, distortion, error metrics, source-report hashes, actual loader errors and the real-frame example. Detailed Chinese reports and derivation remain in the parent FinalProject workspace; those workspace-only files are not required to understand or clone this repository. Original photos, RAWs and video are not added to Git by this review.

## 🚦 5. Why these still-image files cannot simply be loaded

![Decision flow: inspect external measurements, verify the contract, exact capture geometry, validation and repository schema before supplying a runtime calibration](diagrams/calibration-readiness.svg)

<details>
<summary>Editable Mermaid source: calibration readiness</summary>

<!-- diagram: calibration-readiness -->
```mermaid
flowchart TB
    accTitle: Still Fits To Video Calibration Readiness
    accDescr: Measured photo fits currently fail the usable-view threshold and lack verified video geometry. Schema conversion alone would not make them valid runtime video calibration.
    measured["Measured 12 mm and 60 mm photo fits<br/>8 views and 5 views"] --> views{"At least 10 usable views<br/>under current contract?"}
    views -->|no: current collection| collect["Collect more diverse views<br/>prefer the target video mode"]
    views -->|yes| geometry{"Exact video geometry, focus<br/>and stabilization established?"}
    collect --> geometry
    geometry -->|no: current evidence| verify["Measure the video mode<br/>or verify a known pixel transform"]
    verify --> validation["Validate coverage and held-out behavior"]
    geometry -->|yes| validation
    validation --> schema["Produce repository-schema artifact<br/>with truthful capture-mode provenance"]
    schema --> benchmark["Run fixed-focal benchmark<br/>and inspect observed-target angles"]
```

</details>

---

Four separate issues need resolution:

1. **Different JSON schema.** The external files use `camera_matrix`, `dist_coeffs`, `image_size`, and other report fields. `load_calibration` expects `schema_version=1`, `distortion_model="opencv_pinhole"`, `K`, `distortion`, explicit width/height, fitting provenance and capture mode. Direct loading actually raises `Unsupported calibration schema_version`.
2. **The current runtime contract requires at least 10 usable views.** Mapping field names still raises `Calibration requires at least 10 usable images` for both 8-view and 5-view fits. Ten is the repository's engineering threshold, not a theorem that fewer images cannot yield a numerical solution. The existing threshold is preserved; schema conversion must not fabricate counts.
3. **Still and video geometry differ.** The calibrated photos are 5184×3888, aspect 4:3. The current GH5 II recordings are 3840×2160, aspect 16:9. A full-image resize and a center-crop-then-resize are different transforms. We have not established the actual active region, camera processing, focus or stabilization mapping. Some file metadata reports `Dual2 IS` and autofocus, but that does not reveal the entire per-frame mapping.
4. **Quality and focal-state evidence are incomplete.** The 60 mm fit is sensitive to view removal; other recording focal lengths have no corresponding fit. A clip's file-level EXIF focal value is not synchronized per-frame zoom telemetry. Independent video-mode validation is still needed.

`transform_intrinsics` can apply a **known** crop/resize. Its current implementation uses continuous-coordinate scaling, `u'=(u-crop_x)*sx`, matching this project's box-coordinate convention. The external still report also discusses the half-pixel convention used by `cv2.resize` pixel centers. If importing or deriving a calibration, document one convention consistently and do not silently mix the two. Neither convention can determine an unknown camera crop or stabilization warp.

Simply changing `width`, `height` or `capture_mode` in JSON does not establish a physical match. Likewise, interpolating two unvalidated endpoint fits cannot establish calibration at 25 mm or during continuous zoom.

## 🔄 6. The concrete path to calibrated video yaw

Use the actual target recording mode to capture 15–25 clear, diverse chessboard views at a fixed required focal setting, with documented focus and stabilization. Keep extra frames out of fitting. If using the current measured board, its inner-corner settings are **10×7** and its measured square is **24 mm**; the generic 9×6 examples elsewhere illustrate a different generated board.

Once those matching frames exist, the existing fitter and benchmark provide the route below. Replace the placeholders with verified settings; these are future commands, not claims of an already accepted artifact:

```bash
python -m toad_vision.calibration fit \
  --images data/calibration/video_12mm \
  --columns 10 --rows 7 --square-mm 24 \
  --focal-mm 12 --capture-mode YOUR_VERIFIED_CAPTURE_MODE \
  --output results/calibration/video_12mm.json

python -m toad_vision.benchmark \
  --video YOUR_FIXED_12MM_VIDEO.mp4 --config configs/yunet.json \
  --calibration results/calibration/video_12mm.json \
  --focal-mm 12 --capture-mode YOUR_VERIFIED_CAPTURE_MODE \
  --output results/calibrated_video_check --overlay
```

Inspect the artifact's rejection list, per-view errors, corner coverage and independent validation before interpreting angular output. Confirm a known object/ray on both sides of the optical axis; positive yaw currently means image right. Camera-to-gimbal alignment and motor sign remain separate measurements.

For later import of externally fitted results, the field mapping would be:

| External report field | Repository field | Additional requirement |
| --- | --- | --- |
| `camera_matrix` | `K` | Preserve original coordinate convention |
| `dist_coeffs` | `distortion` | Preserve OpenCV coefficient ordering/model |
| `image_size=[W,H]` | `width`, `height`, `fit_image_size` | Geometry of the fitted observations |
| `focal_length_exif_mm` | `focal_mm` | Verified fixed physical focal setting |
| `rms_reprojection_error_px` | `rms` | Retain fitting-pixel units |
| `number_of_views` | `usable_image_count` | Actual usable count, not duplicated RAW files |
| `per_image_poses[*].rms_px` | `per_view_errors` | One value per usable view |
| No verified video equivalent | `capture_mode` | Must be established by capture evidence |

This table specifies an import design. No runtime importer or loading-policy bypass was added. A complete importer would also carry source hashes, model constraints, quality status, focus/stabilization metadata and coordinate-transform provenance.

## ✅ 7. Verification and references

This review exercised the existing loader against the actual external files, then attempted the explicit field mapping without changing their real view counts. Both rejection reasons are captured in [review.json](measurements/2026-10-30-calibration/review.json). The actual frame illustration was re-rendered from saved source-pixel observations; it retains yaw `null`. Diagram validation and code-path checks are recorded in the [evidence note](measurements/2026-10-30-calibration/README.md).

[^1]: C. S. Fraser, S. Cronk, C. Stamatopoulos. (2012). *Implementation of zoom-dependent camera calibration in close-range photogrammetry*. Primary research on parameter changes across zoom/focus settings: https://isprs-archives.copernicus.org/articles/XXXIX-B5/15/2012/isprsarchives-XXXIX-B5-15-2012.pdf
[^2]: OpenCV. *Camera Calibration and 3D Reconstruction*. Pinhole/distortion equations, normalized point undistortion and remapping APIs: https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html
[^3]: MathWorks. *What Is Camera Calibration?* Physical and pixel focal length and dimensionless normalized coordinates: https://www.mathworks.com/help/vision/ug/camera-calibration.html
