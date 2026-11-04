# Confidence-gated single-ball tracking

_Implemented 2026-11-02 · operator-selected one-ball scene assumption_

The two sports-ball configurations now assign every eligible observed ball to logical target **B1**, regardless of the backend's short-lived T ID. An observation must have label `sports ball` and finite confidence **≥0.50**. If several boxes qualify, the highest score wins; an exact score tie prefers the previous track, then input order. This is a scene assumption supplied by the operator, not learned appearance matching or proof of physical identity.

## Use it

Choose **Run model**, either sports-ball pipeline and **Load**. The ball is acquired automatically when an eligible observation exists. The inspector shows **B1 · T43**, for example, and **Single ball ≥0.50**. **B1** is the continuous logical target; **T43** is the current backend trajectory and remains available for diagnosis. `T—` means the accepted observation has no backend trajectory ID yet. Clicking a ball gates the first acquisition to that position, then qualified observations can continue B1 anywhere in the frame.

The fix is active in the current local viewer. Refresh an already-open page after the server restart. Saved runs preserve their historical selection states; they are not silently relabeled by new configuration.

## Selection flow

![Confidence-qualified ball observations are assigned to B1, while missing or lower-score observations produce no selected target](diagrams/single-ball-selection.svg)

<details>
<summary>Editable Mermaid source: single-ball selection</summary>

<!-- diagram: single-ball-selection -->
```mermaid
flowchart TB
    accTitle: Confidence Gated Single Ball Selection
    accDescr: Retain sports-ball observations with confidence at least 0.50. The highest score is assigned to logical B1, independently of tracker ID. Without an eligible observation, no target or angle is emitted; the next eligible observation resumes B1.
    observations["Current observed boxes<br/>label, confidence, raw T ID"] --> gate["Retain sports ball<br/>confidence at least 0.50"]
    gate --> eligible{"Any eligible observation?"}
    eligible -->|yes| choose["Choose highest score<br/>retain actual box and raw T ID"]
    choose --> logical["Assign logical target B1<br/>single-ball scene assumption"]
    logical --> motion["Update observed motion<br/>B1 defines continuity"]
    eligible -->|no| missing["Waiting before acquisition<br/>Lost after acquisition<br/>selected is empty"]
    missing --> forecast["Optional ball forecast up to 500 ms<br/>no selected target or angular rate"]
    forecast --> next["Next qualified observation<br/>automatically resumes B1"]
    next --> logical
```

</details>

---

Only an actual eligible observation supplies the selected center. Predictions remain advisory and supply no usable selected target or angular rate. No observation or a score below 0.50 still produces **Lost** after acquisition; this change removes loss caused solely by a different T ID. An expired gap does not require a manual re-selection: a new eligible observation reacquires B1 immediately, while velocity needs three new observations after a long gap.

## Motion and angular continuity

`Detection.logical_target_id`, the selected frame record and motion telemetry carry B1 separately from `track_id` and face `identity_id`. The motion filter uses logical identity first when explicitly supplied; existing face/person behavior still follows appearance or tracker identity. Switching T5 to T12 therefore updates the reported raw track without automatically resetting the filter. The existing 500 ms gap and large-innovation reset rules still restart velocity when needed. A manual click/reset, source reload or nonsequential seek restarts history.

Angular conversion checks that position/velocity belong to the same logical target, raw track and timestamp as the current observation. The matched-calibration requirement is unchanged. Merging observations into B1 does not create a calibration or establish physical angular accuracy.

## Configure or disable

Both [YOLO26s ball](../configs/yolo26s_ball_botsort.json) and [YOLO26n ball](../configs/yolo26n_ball_bytetrack.json) contain:

```json
"target_selection": {
  "mode": "single_ball",
  "min_confidence": 0.5
}
```

Change `min_confidence` within [0,1], then **Load** again. This is a selection gate. The detector's existing lower `confidence` setting can still supply boxes for tracker association, but below-threshold observations never become B1. Confidence is a model score, not a calibrated probability that a box is correct.

For the original strict trajectory policy, use `"target_selection": {"mode": "tracked_target"}` or remove the block. Single-ball mode is restricted to the YOLO sports-ball-only task (`classes: [32]`). An explicit benchmark `--target-id` retains its requested-ID semantics rather than silently adopting another track. A benchmark target point gates initial acquisition, like a viewer click.

The current policy assumes one relevant physical ball. Multiple balls or confident misdetections can be merged into B1. Use strict selection or a separately evaluated association method for those scenes. No independent physical reidentification accuracy is claimed.

## Inspect the real frame

![Actual close_up_attack frame136 now shows Tracking with B1 and its current raw backend trajectory](images/single-ball-frame-136.png)

The user's original live session at frame 136 held T5, saw a new T12 detection at confidence 0.93287, and remained Lost. A fresh sequential replay of that source frame now shows **Tracking**, B1 and observed velocity. Raw T numbering differs across tracker restarts; the fresh replay calls this box T43. The source-pixel box and confidence match the original observation. [Verification evidence](measurements/2026-11-02-single-ball/README.md) separates the original live snapshot, fresh replay and comparison of policies on identical detections.

The screenshot and original review preserve the earlier 0.70 threshold; the active configurations now use 0.50 at the user's request.

Implementation: [selection](../src/toad_vision/selection.py), [motion](../src/toad_vision/motion.py), [viewer](../src/toad_vision/viewer_engine.py) and [benchmark](../src/toad_vision/benchmark.py).
