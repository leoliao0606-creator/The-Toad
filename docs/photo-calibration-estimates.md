# Applying existing photo calibration to the viewer

_2026-11-03 · measured photo endpoints, explicitly approximate video geometry_

The existing 12 mm and 60 mm photo fits are connected to the animation. The viewer offers the endpoint profiles and **Interpolate photo endpoints (12–60 mm)** under **Calibration → Photo fit / focal estimate → Use photo estimate**. Its right-hand overlay and sidebar show **Approximate** and an `≈` prefix on angular values. The actual 8/5 endpoint fitting-view counts are retained.

All **19 existing compatible inventory recordings** have source-hash bindings in **Run model**. Seven use measured photo endpoints; twelve use an explicitly unvalidated interior-focal model. The file-level focal snapshot selects the geometry and is assumed constant; it is not per-frame telemetry. `close_up_attack.mp4` uses the 60 mm endpoint, while `fully_tracked_shot.mp4` uses a 27 mm interpolation. Exact source SHA-256 is checked, so another file with the same name cannot silently inherit a binding. Switching video or model reapplies that source's own estimate.

![Actual frame136 with an approximate photo-derived yaw rate, explicit 60mm and five-view provenance, and an assumed crop](images/photo-estimate-frame-136.png)

At frame 136, the reviewed animation shows approximately **−5.05 deg/s**, **−0.0881 rad/s**. These values verify the implemented conversion and display under the declared assumptions; they are not independently measured physical angular ground truth.

## Choose the geometry

1. Refresh the running viewer after the update. Choose **Run model**, the video and model, then **Load**. The summary shows the chosen focal geometry, for example **Approximate · 60 mm · 5 photo views** or **Approximate · 27 mm interpolated**.
2. To apply a profile manually, expand **Calibration**, select an endpoint or the interpolation model and a mapping assumption, then click **Use photo estimate**. A direct endpoint must match known focal metadata. The interpolation model requires a finite snapshot within 12–60 mm and never extrapolates.
3. Applying a profile or changing the mapping pauses playback and resets velocity warmup. Numeric rates require at least three actual selected observations. Missing targets still clear the rates immediately; ball predictions remain advisory.
4. **Clear** removes the geometry and disables configured photo auto-binding for that source in the current viewer process. Selecting **Use photo estimate** re-enables it. Restarting the viewer reloads the checked-in binding. Manual profiles for sources without a configured binding are cleared on source/model Load.
5. The separate **Matching video calibration (strict)** form retains the existing exact focal/mode/size checks and 10-view threshold. Uploading one of the photo-estimate profiles there is rejected rather than promoted to measured calibration.

The approximate branch has its own minimum of three recorded fitting views as an input guard; this is not an accuracy certification. The two imported fits contain their actual 8/5 views. Their fitting errors remain expressed in original photo pixels, even after video-coordinate adaptation.

## What is measured and what is assumed

| Quantity | Source or status |
| --- | --- |
| Original K and distortion | Actual 12/60 mm photo fit; values preserved |
| Interior-focal K and distortion | Unvalidated linear endpoint interpolation; no direct fit at that focal |
| View counts and residuals | Actual 8/5 views and original per-view RMS; preserved |
| Board square size | User-measured 24 mm, recorded in provenance |
| Video source | Exact bytes checked against the configured SHA-256 |
| Photo-to-video mapping | Chosen assumption; not independently verified |
| Constant focal length | Assumed at the selected file snapshot or endpoint; no per-frame telemetry |
| Focus/stabilization correspondence | Unverified; differences are not compensated |
| Physical angular accuracy | Not measured by these software checks |

## Photo-to-video transformation

The default assumption takes the 5184×3888 photo coordinates, crops the centered **5184×2916** rectangle starting at **(0,486)**, then resizes to 3840×2160. This matches the video aspect ratio with equal horizontal and vertical scale, but it does not establish the camera's actual active sensor region.

![Measured photo parameters are imported without changing view counts, adapted through an explicitly assumed crop, and displayed as approximate angular telemetry](diagrams/photo-estimate-integration.svg)

<details>
<summary>Editable Mermaid source: photo-estimate integration</summary>

<!-- diagram: photo-estimate-integration -->
```mermaid
flowchart TB
    accTitle: Explicit Approximate Photo Calibration Integration
    accDescr: Import actual photo K and distortion with unchanged eight and five view counts. Apply an assumed crop and resize to video geometry. Publish approximate angular rates and provenance, while the strict measured-video path remains separate.
    photo_fit["Measured photo endpoint fits<br/>12 mm: 8 views; 60 mm: 5 views"] --> imported["Import K, distortion, RMS and hashes<br/>validation level: photo estimate"]
    imported --> selection["Choose source focal geometry<br/>file snapshot assumed constant"]
    selection -->|endpoint| adapted
    selection -->|interior| linear["Unvalidated linear K and distortion<br/>zero directly measured views; RMS unknown"]
    linear --> adapted
    mapping["Assumed photo-to-video mapping<br/>center crop then resize by default"] --> adapted
    adapted["Transform K with crop and scale<br/>retain normalized distortion and source units"]
    adapted --> geometry["Observed selected state<br/>local undistortion derivative times velocity"]
    geometry --> output["Approximate yaw and yaw rate<br/>explicit approximation and no zoom compensation"]
    strict["Matching video calibration upload<br/>strict 10-view and geometry checks"] --> measured["Separate measured-calibration path"]
```

</details>

---

Using this project's continuous pixel-coordinate convention,

$$
s=\frac{3840}{5184}=\frac{20}{27},\qquad
u'=su,\quad v'=s(v-486),
$$

$$
A=\begin{bmatrix}s&0&0\\0&s&-486s\\0&0&1\end{bmatrix},\qquad
K_{\mathrm{video,estimate}}=A K_{\mathrm{photo}}.
$$

For the 60 mm fit this gives

$$
K_{\mathrm{video,estimate}}\approx
\begin{bmatrix}
13385.7230&0&1715.7261\\
0&13434.6018&1025.9229\\
0&0&1
\end{bmatrix}.
$$

The normalized distortion vector remains `[0.0279917845,0,0,0,0]`. This is the mathematical crop/resize transformation under the selected assumption, not a new video calibration fit. **Resize entire photo frame** is available as an alternative unverified mapping; its vertical scaling/principal point differ, and it receives a different geometry fingerprint.

The adapter does not undistort or resample the whole displayed image. It transforms intrinsics, then uses the existing point/Jacobian geometry on original source-video coordinates.

## Interior focal settings

For a file snapshot f between 12 and 60 mm, the current exploratory model uses

$$
\lambda=\frac{f-12}{60-12},\qquad
K_f=(1-\lambda)K_{12}+\lambda K_{60},\qquad
d_f=(1-\lambda)d_{12}+\lambda d_{60}.
$$

The crop/resize is then applied to K_f. At 27 mm, the endpoint weights are 0.6875 and 0.3125. This is a declared interpolation hypothesis; neither the linear law nor its interior parameters have been validated by board observations. All coefficients, including constrained endpoint zeros, are interpolated numerically rather than claimed as independently measured.

Interior geometry uses `validation_level="interpolated_photo_estimate"`, **0 directly fitted views**, an empty per-view residual list and `rms=null`. The original endpoint counts 8 and 5, source-report hashes and weights are stored separately. No fitting error or view count is fabricated for 27 mm. The strict loader rejects this geometry. Exact endpoints retain their original measured values/counts.

The [focal-switching verification](measurements/2026-11-03-focal-switching/README.md) checks all 19 hashes/decoders/bindings and actual 60→27→12→27 mm video switching. It includes the user's fully tracked shot at frame 146, which now displays approximately −2.31 deg/s instead of Uncalibrated.

![Actual fully_tracked_shot frame146 now uses a clearly marked 27mm endpoint interpolation and shows an approximate numeric yaw rate](images/focal-27mm-frame-146.png)

## Provenance and limits

The imported endpoint files are in [calibrations/photo_estimates](../calibrations/photo_estimates/README.md). The hash-bound source policy is [data/viewer_photo_bindings.json](../data/viewer_photo_bindings.json). The session records original report SHA-256, imported artifact SHA-256, effective K, assumed crop, source/video dimensions, fit-view count, original residual units and mapping origin. `calibration_id` hashes canonical profile data plus the video adaptation.

Frame telemetry uses `calibration_status="approximate_photo_fixed_focal"`, `calibration_quality="photo_estimate"`, `approximate=true`, `zoom_compensated=false` and `control_eligible=false`. The strict branch keeps its existing measured status. All angular values remain camera-relative and use source-video time.

If the recording actually zooms, one endpoint fit does not describe the changing geometry. A configuration explicitly marked `continuous_zoom` rejects this fixed photo estimate. Unknown per-frame zoom, focus and stabilization changes are not automatically detected or corrected. The 60 mm fit's limited views and parameter uncertainty also remain. No physical error bound or controller readiness is claimed.

## Reproduce the checks

```bash
.venv/bin/python -m pytest -q
node --check src/toad_vision/viewer_assets/viewer.js
.venv/bin/python scripts/check_photo_calibration_ui.py
```

The [verification record](measurements/2026-11-03-photo-integration/README.md) preserves actual parameter hashes, transformed geometry, unit/integration results, real-video values and browser checks. The browser checker exercises automatic binding, playback, wrong-focal rejection, mapping changes, rejection by the strict upload path, Clear, reload and 1600/800/360 px layouts. It leaves the current local viewer paused on frame 136 with the centered-crop estimate active.
