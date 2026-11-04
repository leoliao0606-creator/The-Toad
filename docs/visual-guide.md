# The Toad: a visual guide from video to target output

_For readers new to the implementation · checked against the working tree on 2026-10-30_

---

The Toad's first hardware goal is a camera that turns left and right to keep one chosen face in view. The implemented software lets us study that problem using recorded videos. Read the pictures below in order: what the system contains, what happens to one frame, how a target is chosen, and what the outputs can establish.

The diagrams are rendered SVGs, so they remain readable in Markdown viewers without Mermaid support. Expand each source block to edit its Mermaid definition. Solid arrows describe implemented data paths. Dashed arrows labeled **future** describe intended extensions, not connected hardware.

## 🗺️ 1. The whole system and its boundary

![System context: a recorded video enters the vision software, which feeds a browser or benchmark artifacts; future hardware is separate](diagrams/system-context.svg)

<details>
<summary>Editable Mermaid source: system context</summary>

<!-- diagram: system-context -->
```mermaid
flowchart TB
    accTitle: The Toad System Context
    accDescr: Implemented offline video processing serves a browser or benchmark artifacts. Live capture, physical control and IMU feedback remain future connections.
    recording["Recorded video<br/>existing input"] --> vision["Vision pipeline<br/>find, associate, choose, estimate"]
    operator["Person using the demo<br/>choose a model and target"] --> vision
    model["Local model weights<br/>and configuration"] --> vision
    calibration["Matching video calibration<br/>optional in viewer and benchmark"] --> vision
    vision --> browser["Browser comparison<br/>original and annotated frame"]
    vision --> evidence["Benchmark artifacts<br/>logs, timing, optional video"]
    live["Live capture<br/>future"] -.->|future input| vision
    vision -.->|future observed target and valid angle| control["Gimbal control and IMU<br/>future"]
```

</details>

---

The operator supplies a recording, selects **one** model pipeline, and chooses a target when several are present. Detection/tracking can run without calibration. Calibration is needed for a camera-ray angle, not for drawing a face box or estimating pixel velocity.

The browser is an inspection tool. The benchmark is a repeatable measurement tool. They share processing components but have different responsibilities: using the browser does not automatically create a benchmark run. No path in this diagram currently drives a motor, receives IMU data, or measures physical camera-to-output latency.

**Code map:** `video.py` reads recordings; `backends.py` runs the selected model and tracker; `selection.py` chooses a target; `motion.py` estimates image motion; `geometry.py` converts eligible target pixels to rays; `viewer_engine.py` and `benchmark.py` assemble these parts.

## 🎞️ 2. Follow one frame through the system

![One frame is decoded, resized for one backend, restored to source pixels, selected, measured, and rendered](diagrams/frame-lifecycle.svg)

<details>
<summary>Editable Mermaid source: frame lifecycle</summary>

<!-- diagram: frame-lifecycle -->
```mermaid
flowchart TB
    accTitle: One Frame Processing Lifecycle
    accDescr: One decoded image branches into display and model processing. Selected source-pixel observations feed motion and optional calibrated geometry. The matching filtered position and velocity feed angular-rate conversion before outputs are assembled.
    decode["Decode one frame<br/>image, frame ID, video time"] --> resize["Resize a copy<br/>for inference"]
    resize --> backend["One selected backend<br/>detection plus tracking"]
    backend --> select["Choose one observed target<br/>restore source-pixel coordinates"]
    select --> motion["Motion estimator<br/>pixel velocity and optional ball forecast"]
    select --> geometry["Angular geometry<br/>matching calibration plus actual target"]
    motion -->|same-time filtered position and velocity| geometry
    decode --> original["Unannotated display copy"]
    motion --> assemble["Assemble matching frame output"]
    geometry --> assemble
    original --> assemble
    assemble --> output["Viewer: paired frame and telemetry<br/>Benchmark: logs and optional overlay"]
```

</details>

---

The **same decoded image** supplies the original and annotated views. Two independent players are not synchronized after the fact. The inference copy may be small, while stored detections and target centers refer to the original video dimensions.

There is one ordering detail hidden by the high-level box: the benchmark selects in inference coordinates and then restores coordinates; fresh viewer inference restores coordinates before selection. Both produce a selected observation in original source pixels before motion or angular geometry. Selection and coordinate restoration are grouped above because their internal order differs between these workflows.

The motion and geometry arrows are logical data dependencies, not a claim that extra models or threads run in parallel. One viewer worker processes model resources and commands sequentially. Both fresh viewer and benchmark processing support optional calibrated yaw and yaw rate; without a matching calibration, numeric angular outputs remain empty.

### A real frame to keep the diagram concrete

![Frame zero from close_up_attack: decoded source at left and the saved selected face observation at right](images/one-frame-source-and-selection.jpg)

_Figure 1: frame 0 of `close_up_attack.mp4`, re-rendered from the existing `face_point_selection_demo` logs. No model was rerun for this illustration. The central cross is a display/image-center reference, not a measured optical principal point._

The original recording is 3840×2160. Its saved YuNet run used 640×360 inference, so each inference coordinate is multiplied by six to recover source coordinates. The selected face has this actual logged center:

| Coordinate space | Center | Meaning |
| --- | --- | --- |
| Inference, 640×360 | approximately (318.078, 82.328) | Where the model processed the image |
| Source, 3840×2160 | (1908.466, 493.970) | Position stored in logs and supplied to geometry |
| Right display panel, 960×540 | approximately (477.116, 123.493) | Where its center is drawn inside that panel |
| Combined paired JPEG | right-panel x plus 960 | Horizontal placement in the two-panel transport image |
| Normalized camera ray | unavailable for this clip | Requires a matching, accepted video calibration |

![Coordinate spaces: inference, source, display and normalized camera coordinates have different jobs](diagrams/coordinate-spaces.svg)

<details>
<summary>Editable Mermaid source: coordinate spaces</summary>

<!-- diagram: coordinate-spaces -->
```mermaid
flowchart TB
    accTitle: Image Coordinate Spaces And Units
    accDescr: Inference positions are restored to source pixels; display and calibrated geometry are separate transforms of those source coordinates.
    inference["Inference pixels<br/>640 x 360 in the worked example"] -->|restore x6| source["Source pixels<br/>3840 x 2160"]
    source -->|scale x0.25| display["Display-panel pixels<br/>960 x 540"]
    display -->|invert display mapping| click_point["User selection point<br/>back in source pixels"]
    click_point --> selection["Target selector"]
    source -->|matching K and distortion| ray["Normalized ray<br/>x, y, 1; dimensionless"]
    ray -->|atan2 of x and 1| yaw["Camera-relative yaw<br/>radians"]
```

</details>

---

The face is 11.534 source pixels left of the image midpoint. That is a pixel offset, not a measured angle: the optical principal point need not equal the image midpoint. Neither the 60 mm file metadata nor our later still-image fit establishes this recording's exact video geometry. Its saved yaw remains `null`.

**Inspect it:** [system walkthrough](system-walkthrough.md) retains the actual box coordinates. [Calibration integration](calibration-integration.md) explains when that source pixel can become an angle. [Review evidence](measurements/2026-10-30-calibration/review.json) records the figure's source and hashes.

## 🔎 3. What changes when you choose a model

A **detector** answers “where is a face/person/ball in this frame?” A **tracker** proposes which current box corresponds to a previous box. An **appearance association** adds another hypothesis based on how a face looks. These are different jobs, even when one backend API performs several of them.

![Face model choices: YuNet or MediaPipe feed IoU; optional SFace follows YuNet and its landmarks](diagrams/face-backends.svg)

<details>
<summary>Editable Mermaid source: face pipelines</summary>

<!-- diagram: face-backends -->
```mermaid
flowchart TB
    accTitle: Face Backend Alternatives
    accDescr: A session chooses one of three face backends. SFace follows YuNet and uses its face landmarks rather than running as a parallel detector.
    choice{"Choose one face pipeline"} -->|YuNet plus IoU| yunet["YuNet<br/>face boxes and landmarks"]
    choice -->|YuNet plus SFace| yunet_sface["YuNet<br/>face boxes and landmarks"]
    choice -->|MediaPipe plus IoU| mediapipe["MediaPipe short-range BlazeFace<br/>face boxes"]
    yunet --> iou["IoU association<br/>short track IDs"]
    mediapipe --> iou
    iou --> output["Face observations<br/>box, score, track ID<br/>optional appearance ID"]
    yunet_sface --> sface_iou["IoU association<br/>short track IDs"]
    sface_iou --> sface["Align eligible YuNet face crops<br/>SFace appearance vectors"]
    sface --> gallery["In-memory appearance gallery<br/>optional identity hypothesis"]
    gallery --> output
```

</details>

---

The SFace branch consumes **YuNet** landmarks; there is no MediaPipe→SFace path. The appearance gallery is local to a continuous session. A face can have a box and short track ID while lacking a usable appearance ID. Appearance matches remain experimental, not verified personal identity.

![YOLO alternatives: choose model size, select the person or sports-ball class, then run the configured tracker](diagrams/yolo-backends.svg)

<details>
<summary>Editable Mermaid source: person and ball pipelines</summary>

<!-- diagram: yolo-backends -->
```mermaid
flowchart TB
    accTitle: Person And Ball Backend Alternatives
    accDescr: A session chooses YOLO26n with ByteTrack or YOLO26s with BoT-SORT and retains one configured COCO class. All paths end in observations for the common selector.
    choice{"Choose one YOLO pipeline"} -->|YOLO26n option| small["YOLO26n inference"]
    choice -->|YOLO26s option| larger["YOLO26s inference"]
    small --> small_class["Retain person class 0<br/>OR sports ball class 32"]
    larger --> large_class["Retain person class 0<br/>OR sports ball class 32"]
    small_class --> bytetrack["ByteTrack association"]
    large_class --> botsort["BoT-SORT association<br/>visual camera-motion compensation<br/>appearance ReID disabled"]
    bytetrack --> output["Person OR sports-ball observations<br/>box, score, track ID"]
    botsort --> output
```

</details>

---

The seven viewer options are alternatives, not seven simultaneous detectors. A person box surrounds a body; it does not become a face box. The COCO sports-ball class can include basketballs but is not specific to basketball. Changing class, inference resolution and tracker configuration changes the task even when the weights are shared.

**Inputs and outputs:** every backend receives one BGR inference image plus a monotonic timestamp, and returns `BackendResult.detections`. Each `Detection` carries `[left, top, right, bottom]`, score, label, optional `track_id`, and optional `identity_id`. These coordinates initially belong to that backend's input image. [Backend code](../src/toad_vision/backends.py), [data contracts](../src/toad_vision/types.py), and [model setup](models-and-tools.md) provide the next level of detail.

## 🎯 4. Finding a box is different from choosing a target

![Target states: waiting or ambiguous before acquisition, tracking when the selected hypothesis is observed, lost when it is missing](diagrams/selection-states.svg)

<details>
<summary>Editable Mermaid source: target selection states</summary>

<!-- diagram: selection-states -->
```mermaid
stateDiagram-v2
    accTitle: Default Tracked Target State Transitions
    accDescr: Face and person selection acquire a unique eligible observation, hold its hypothesis, and clear selected output while it is missing. Sports-ball configurations use a separate explicit single-ball assumption.
    [*] --> waiting
    waiting --> ambiguous: Several eligible candidates
    ambiguous --> waiting: No eligible candidate
    waiting --> tracking: One eligible candidate
    ambiguous --> tracking: Unique candidate or explicit choice
    tracking --> lost: Selected hypothesis absent or not unique
    lost --> tracking: Same selected hypothesis returns uniquely
```

</details>

---

For the default face/person policy, the selector automatically acquires one unique tracked candidate. With several candidates it returns `ambiguous`; a click narrows the candidates to boxes containing the clicked point. Overlapping boxes may still be ambiguous. Requesting an unseen track stays `waiting` until it has been acquired; disappearance after acquisition gives `lost`.

Once selected, an unrelated new track does not silently replace the target. A selected appearance ID may return under a new short track ID, but only through a unique matching appearance hypothesis. Numeric IDs can still be wrong, so association continuity is not proof of physical identity.

**Sports-ball exception:** the two ball configurations explicitly assume one physical ball. The highest-score ball observation at or above **0.50** is assigned to logical **B1**, retaining its original backend T ID separately. An eligible new T ID or untracked box can therefore resume B1 automatically. With no qualified observation, selected output is empty. This assumption can merge different physical balls or a confident false positive; it is not visual reidentification. See the [single-ball flow and real-frame example](single-ball-tracking.md).

**Output consequence:** `lost` has `selected=None` and `target_found=False`. The benchmark produces no usable yaw for that frame, even if the motion display shows a forecast. A fresh user selection or reset starts a new history. The state diagram summarizes behavior; explicit requested-ID waiting and appearance matching are detailed in [selection.py](../src/toad_vision/selection.py).

## 🏀 5. Motion estimation and a missing ball

![Motion flow: observed centers update a Kalman estimate; only a sufficiently initialized missing ball receives an advisory forecast](diagrams/motion-gap.svg)

<details>
<summary>Editable Mermaid source: motion and detection gaps</summary>

<!-- diagram: motion-gap -->
```mermaid
flowchart TB
    accTitle: Motion Observations And Ball Forecasts
    accDescr: Real selected centers update a constant-velocity Kalman filter. Missing sports balls can receive short advisory forecasts that never become selected observations.
    input["Selected source-pixel center<br/>and source-video time"] --> observed{"Actual selected observation?"}
    observed -->|yes| update["Update Kalman state<br/>position and pixel velocity"]
    update --> ready{"At least 3 observations?"}
    ready -->|no| warmup["Warming up<br/>velocity withheld"]
    ready -->|yes| velocity["Publish image velocity<br/>pixels per video second"]
    observed -->|no| gap{"Initialized sports ball<br/>age at most 500 ms<br/>forecast inside frame?"}
    gap -->|yes| prediction["Advisory forecast and spread<br/>selected remains empty; yaw unavailable"]
    gap -->|no| unavailable["No usable forecast<br/>expired or unavailable"]
```

</details>

---

The four-state estimate is `(u, v, du/dt, dv/dt)`. The model predicts motion between measurements, then corrects with an actual selected center. Forecasts are never fed back as observations. A first observation initializes position, a second initializes velocity, and a third is required before velocity is published.

Time is the **recording's timeline**, not how fast you play the video. A 0.5× playback setting does not halve the estimated speed. A change of source, selected target, nonsequential seek or invalid history resets the estimate.

The dashed blue ellipse visualizes model position spread, not a measured confidence region. Image velocity includes camera motion and zoom. Intrinsics do not provide the depth needed for an airborne ball's metres/second. See [motion and occlusion](motion-and-occlusion.md) for the actual controlled-gap evidence and its limitations.

## 🖥️ 6. How the browser stays synchronized

![Sequence: browser controls pass through HTTP to one worker, which publishes a revision containing the paired image and telemetry](diagrams/viewer-sequence.svg)

<details>
<summary>Editable Mermaid source: browser and worker exchange</summary>

<!-- diagram: viewer-sequence -->
```mermaid
sequenceDiagram
    accTitle: Viewer Frame And Control Exchange
    accDescr: The browser sends commands through the local HTTP server to a serialized worker and receives immutable image and telemetry snapshots with revisions.
    actor user as User
    participant browser as Browser
    participant http as Local HTTP server
    participant worker as Playback worker
    user->>browser: Load a recording and one backend
    browser->>http: POST /api/control
    http->>worker: Enqueue validated command
    worker->>worker: Decode, process, render paired JPEG
    worker->>worker: Publish image plus telemetry at revision N
    browser->>http: GET /api/frame?after=previous_revision
    http->>worker: Wait for a newer snapshot
    worker-->>http: Matching image, row and session snapshot
    http-->>browser: JSON packet for revision N
    user->>browser: Pause, then click an observed box
    browser->>http: Selection point in source pixels plus frame ID
    http->>worker: Queue selection request
    worker->>worker: Reject stale frame or update selector and publish
```

</details>

---

A **revision** is a snapshot version; a **frame ID** identifies the video image. They are different: pausing or selecting can publish a new revision for the same frame. Sending the displayed frame ID prevents a delayed click from selecting a target on a later image.

Only the worker owns the video decoder and model. The HTTP server handles transport, and the browser maps display clicks back to source pixels. Multiple browser tabs control one session. The UI pauses a click made during playback and asks for another click on the stopped image.

**Saved run** reads existing rows and does not rerun detection or motion. Its coverage ends at the last analyzed frame, even if the recording is longer. **Run model** performs new inference on the recording and permits target selection. Nonsequential seeking restarts association/history. Neither mode opens a live camera. [viewer.py](../src/toad_vision/viewer.py), [viewer_engine.py](../src/toad_vision/viewer_engine.py), and [browser code](../src/toad_vision/viewer_assets/viewer.js) implement these boundaries.

## 📊 7. How an experiment becomes evidence

![Evidence flow: declared inputs and hashes create a run manifest, per-frame logs and timings feed aggregates, and optional overlays support visual inspection](diagrams/evidence-flow.svg)

<details>
<summary>Editable Mermaid source: experiment evidence</summary>

<!-- diagram: evidence-flow -->
```mermaid
flowchart TB
    accTitle: Reproducible Benchmark Evidence Flow
    accDescr: Inputs and software provenance accompany raw per-frame observations and timings. Summaries depend on these records, while labeled quality additionally needs independent annotations.
    inputs["Video, model and configuration<br/>optional calibration and labels"] --> run["run.json plus environment.json<br/>hashes, options and versions"]
    run --> process["Sequential benchmark processing"]
    process --> rows["frames.jsonl<br/>boxes, selected state, motion, optional yaw"]
    process --> timings["timings.csv<br/>stage measurements and warmup flag"]
    process --> overlay["Optional overlay.mp4<br/>visual inspection"]
    rows --> summary["summary.json<br/>aggregates and limitations"]
    timings --> summary
    labels["Independent annotations<br/>required for quality scores"] --> summary
```

</details>

---

Each file answers a different question. `frames.jsonl` lets you inspect a single observation; `timings.csv` supports repeated timing calculations; `run.json` and `environment.json` identify what produced them. An overlay makes failures visible but does not establish accuracy by itself.

Without labels, we can count observed detections, selected-output availability or ID fragmentation. We cannot claim detection recall, physical identity switches or hidden-ball accuracy. Warmup frames remain in observation logs but are excluded from steady timing summaries. Backend time, offline decode-to-output processing time and physical sensor-to-output latency measure different intervals; the last remains unavailable. Read [evaluation](evaluation.md) before comparing numbers.

## 🔌 8. Where calibration and future hardware fit

The benchmark already has a point-undistortion hook: an **actual selected source-pixel center** enters `geometry.pixel_to_yaw`, which calls `cv2.undistortPoints` and computes `atan2(x,1)`. It does not need to resample the whole video frame to produce this angle.

On 2026-10-30, real 12 mm and 60 mm **still-image** fits became available. They establish measured parameters for those photos, not validated video calibration. Their image size, limited view counts, external JSON schema and unknown video-mode correspondence prevent direct loading into the present runtime. The [calibration integration guide](calibration-integration.md) draws the exact path, compares point versus whole-image correction, and lists what must be measured next.

Since 2026-11-03, an explicit [photo-estimate adapter](photo-calibration-estimates.md) imports those measured values without changing their counts, assumes a crop/resize and fixed endpoint, and labels its numeric output Approximate. The configured local basketball clip now uses this path automatically. This adds an inspectable approximation while the strict matched-video requirements remain unchanged.

A future yaw controller would also need camera-to-gimbal alignment, motor polarity, limits, timing, and tested loss behavior. An IMU would supply a separate measurement of camera/gimbal motion; it is not the same as BoT-SORT's visual motion compensation. Live input, controller integration, IMU stabilization and an embedded target are unimplemented. A valid camera-ray angle alone is not a motor command.

The [angular-velocity guide](angular-velocity.md) explains the implemented next step from pixel velocity to camera-relative bearing rate, the Calibration control and the real-time readouts. Conversion depends on image position and distortion, so it uses the filter's matching posterior position. World-relative rates and changing zoom still require additional information. The [original plan](plans/2026-11-02-angular-velocity.md) retains the full derivation.

## 📚 9. Glossary and the next level of detail

| Term | Plain meaning | Practical limit |
| --- | --- | --- |
| Detection | A box the model found in one image | A score is not measured accuracy |
| Association / tracking | Linking boxes across frames | A track number can change or be wrong |
| Appearance ID | A face-vector matching hypothesis | Experimental; not verified identity |
| Selected target | The one observed candidate the selector follows | Cleared while missing or ambiguous |
| Source pixels | Coordinates in the decoded recording | Different from model/display coordinates |
| Calibration / K | How image coordinates correspond to camera rays | Tied to optics and capture geometry |
| Distortion | Departure from the ideal pinhole image mapping | Zoom/focus/processing can change it |
| Yaw error | Horizontal angle of the chosen ray relative to the camera axis | Radians; no motor polarity or world heading |
| Pixel velocity | Target movement across the image per video second | Includes camera/zoom effects |
| Forecast | A model estimate during a short ball gap | No new observation; never a selected control target |
| Ground truth | Independently established reference labels/positions | Required for accuracy claims |
| Latency | Delay between specifically named events | Offline speed omits capture transport and queueing |

| If you want to… | Read next |
| --- | --- |
| Launch the demo | [README](../README.md) |
| Trace real files and one frame | [System walkthrough](system-walkthrough.md) |
| Understand measured calibration and integration | [Calibration integration](calibration-integration.md) |
| Capture data and fit a matching video calibration | [Capture protocol](capture-and-calibration.md) |
| Install or compare a particular backend | [Models and tools](models-and-tools.md) |
| Understand motion and missing detections | [Motion and occlusion](motion-and-occlusion.md) |
| Interpret results and reproduce comparisons | [Evaluation](evaluation.md) |
| Run on a different operating system | [Cross-platform setup](cross-platform.md) |

These diagrams document the code and current evidence, rather than claiming new detection accuracy or hardware readiness. The [review record](measurements/2026-10-30-calibration/README.md) explains how the figures and calibration compatibility findings were checked.
