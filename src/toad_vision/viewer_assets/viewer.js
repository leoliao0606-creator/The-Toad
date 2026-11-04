"use strict";

(() => {
  const byId = (id) => document.getElementById(id);
  const controls = {
    mode: byId("mode-select"), run: byId("run-select"), video: byId("video-select"),
    backend: byId("backend-select"), device: byId("device-select"), load: byId("load-button"), play: byId("play-button"),
    previous: byId("previous-button"), next: byId("next-button"),
    timeline: byId("frame-slider"), speed: byId("speed-select"), clear: byId("clear-target-button"),
  };
  const canvas = byId("comparison-canvas");
  const context = canvas.getContext("2d");
  let catalog = {runs: [], videos: [], backends: []};
  let packet = null;
  let lastRevision = -1;
  let sessionKey = null;
  let draggingTimeline = false;
  let stopped = false;
  let commandPending = false;
  let frameRequest = null;
  let deviceCatalog = null;
  let deviceDiscovery = null;
  let deviceOptionsGeneration = 0;
  let preferredInferenceDevice = null;
  let calibrationData = null;
  let calibrationGeometryKey = null;
  let calibrationSourceKey = null;
  const deviceChoices = new Map();

  const finite = (value) => typeof value === "number" && Number.isFinite(value);
  const number = (value, digits = 1) => finite(value) ? value.toFixed(digits) : "—";
  const title = (value) => value ? value.charAt(0).toUpperCase() + value.slice(1) : "Waiting";

  function timeLabel(milliseconds) {
    if (!finite(milliseconds)) return "00:00.000";
    const value = Math.max(0, Math.round(milliseconds));
    const minutes = Math.floor(value / 60000);
    const seconds = Math.floor(value / 1000) % 60;
    return `${String(minutes).padStart(2, "0")}:${String(seconds).padStart(2, "0")}.${String(value % 1000).padStart(3, "0")}`;
  }

  function setError(message) {
    const banner = byId("error-banner");
    banner.textContent = message || "";
    banner.hidden = !message;
  }

  function note(message, detail = "") {
    const element = byId("action-note");
    element.textContent = message;
    element.title = detail;
  }

  function connection(connected) {
    const element = byId("connection-label");
    element.textContent = connected ? "Connected" : "Reconnecting…";
    element.parentElement.classList.toggle("offline", !connected);
  }

  function modeFields() {
    const saved = controls.mode.value === "recorded";
    byId("run-field").hidden = !saved;
    byId("video-field").hidden = saved;
    byId("backend-field").hidden = saved;
    controls.mode.title = saved
      ? "Replays the saved detections and selection. No model runs."
      : "Runs the model on this video as it plays. Pause, then click a target on the right. Seeking resets tracking; playback speed depends on processing time.";
    refreshDeviceOptions();
  }

  function populate(select, entries, label, empty) {
    select.replaceChildren();
    for (const item of entries) {
      const option = document.createElement("option");
      option.value = item.id;
      option.textContent = label(item);
      select.append(option);
    }
    if (!entries.length) {
      const option = document.createElement("option");
      option.value = "";
      option.textContent = empty;
      select.append(option);
      select.disabled = true;
    }
  }

  function backendInfo(session) {
    return catalog.backends.find((item) => item.id === session.backend_id) || {};
  }

  function deviceFamily(value) {
    return /^\d+$/.test(String(value)) ? "cuda" : value;
  }

  function deviceLabel(value) {
    const normalized = String(value ?? "").toLowerCase();
    if (normalized === "cpu") return "CPU";
    if (normalized === "mps") return "Apple GPU · MPS";
    if (normalized === "auto") return "Auto";
    const cuda = normalized.match(/^(?:cuda[:\s]*)?(\d+)$/);
    return cuda ? `CUDA GPU ${cuda[1]}` : value || "Unknown";
  }

  function fallbackDevices(reason) {
    return [
      {value: "auto", label: "Auto", available: true},
      {value: "cpu", label: "CPU", available: true},
      {value: "0", label: "CUDA GPU", available: false, reason},
      {value: "mps", label: "Apple GPU · MPS", available: false, reason},
    ];
  }

  function setDeviceOptions(devices, preferred) {
    controls.device.replaceChildren();
    for (const device of devices) {
      const option = document.createElement("option");
      option.value = device.value;
      option.textContent = `${device.label}${device.available ? "" : " (unavailable)"}`;
      option.disabled = !device.available;
      if (device.reason) option.title = device.reason;
      controls.device.append(option);
    }
    const selected = devices.find((item) => item.value === preferred && item.available)
      || devices.find((item) => item.value === "auto" && item.available)
      || devices.find((item) => item.available);
    if (selected) controls.device.value = selected.value;
    controls.device.disabled = !selected;
  }

  function discoverDevices() {
    if (!deviceDiscovery) {
      deviceDiscovery = request("/api/devices").then((result) => {
        if (!Array.isArray(result.devices) || !result.devices.length) throw new Error("The server returned no device choices");
        deviceCatalog = result;
      }).catch((error) => {
        deviceCatalog = {devices: fallbackDevices("Device discovery could not complete"), error: error.message};
      });
    }
    return deviceDiscovery;
  }

  function refreshDeviceOptions() {
    const generation = ++deviceOptionsGeneration;
    const help = controls.device;
    if (controls.mode.value === "recorded") {
      const run = catalog.runs.find((item) => item.id === controls.run.value);
      const session = packet?.session?.run_id === controls.run.value ? packet.session : {};
      const device = run?.device || session.device || "Unknown";
      setDeviceOptions([{value: String(device), label: deviceLabel(device), available: true}], String(device));
      controls.device.disabled = true;
      help.title = "Saved runs keep their recorded device. No model runs during replay.";
      return;
    }
    const backend = backendInfo({backend_id: controls.backend.value});
    const supported = backend.supported_devices || (backend.label === "face" ? ["cpu"] : ["auto", "cpu", "cuda", "mps"]);
    if (!backend.id || supported.every((item) => item === "cpu")) {
      setDeviceOptions([{value: "cpu", label: "CPU", available: true}], "cpu");
      controls.device.disabled = true;
      help.title = backend.id ? "This face model runs on CPU. Load restarts tracking." : "Choose a model to see its devices.";
      return;
    }
    const preferred = preferredInferenceDevice ?? deviceChoices.get(backend.id) ?? backend.default_device ?? "auto";
    const devices = (deviceCatalog?.devices || fallbackDevices("Checking local accelerator availability"))
      .filter((item) => supported.includes(deviceFamily(item.value)));
    setDeviceOptions(devices, preferred);
    let message = "Applies on Load and restarts tracking. Auto prefers CUDA, then Apple MPS, then CPU.";
    if (!deviceCatalog) message += " Checking available devices…";
    else if (deviceCatalog.error) message += ` Device check: ${deviceCatalog.error}`;
    else {
      const unavailable = devices.filter((item) => !item.available && item.reason);
      if (unavailable.length) message += ` ${unavailable.map((item) => `${item.label}: ${item.reason}`).join(". ")}`;
    }
    help.title = message;
    if (!deviceCatalog) {
      discoverDevices().then(() => {
        if (generation === deviceOptionsGeneration && controls.mode.value === "inference" && controls.backend.value === backend.id) refreshDeviceOptions();
      });
    }
  }

  function applySession(session) {
    const saved = session.mode === "recorded";
    const key = [session.mode, session.run_id, session.video_id, session.backend_id, session.requested_device].join("|");
    if (key !== sessionKey) {
      sessionKey = key;
      if (session.mode) controls.mode.value = session.mode;
      if (session.run_id && [...controls.run.options].some((item) => item.value === session.run_id)) controls.run.value = session.run_id;
      if (session.video_id && [...controls.video.options].some((item) => item.value === session.video_id)) controls.video.value = session.video_id;
      if (session.backend_id && [...controls.backend.options].some((item) => item.value === session.backend_id)) controls.backend.value = session.backend_id;
      if (!saved && session.backend_id && session.requested_device != null) {
        deviceChoices.set(session.backend_id, session.requested_device);
        if (backendInfo(session).supported_devices?.some((item) => item !== "cpu")) preferredInferenceDevice = session.requested_device;
      }
      modeFields();
    }
    const active = Boolean(session.width && session.height && session.status !== "empty");
    const loading = session.status === "loading";
    const error = session.status === "error";
    const maximum = Math.max(0, (saved ? session.coverage_frames : session.total_frames) - 1 || 0);
    controls.timeline.max = String(maximum);
    for (const element of [controls.play, controls.previous, controls.next, controls.timeline, controls.speed]) element.disabled = !active || loading || error;
    controls.clear.hidden = saved;
    controls.clear.disabled = !active || loading || error;
    controls.load.disabled = commandPending || loading;
    controls.speed.value = String(session.speed || 1);
    const playing = Boolean(session.playing);
    byId("play-symbol").textContent = playing ? "Ⅱ" : "▶";
    byId("play-label").textContent = playing ? "Pause" : "Play";
    controls.play.setAttribute("aria-label", playing ? "Pause" : "Play");
    byId("canvas-stage").classList.toggle("selectable", !saved && active && !loading);
    byId("selection-hint").textContent = saved ? "Read-only" : playing ? "Pause to select" : "Click to select";
    const backend = backendInfo(session);
    byId("backend-name").textContent = session.backend_name || backend.name || "—";
    byId("requested-device").textContent = deviceLabel(session.requested_device ?? backend.default_device);
    byId("backend-device").textContent = deviceLabel(session.device || backend.device);
    const sourceFrames = session.total_frames || 0;
    const fps = session.fps;
    const coverage = session.coverage_frames || 0;
    const coverageNote = byId("coverage-note");
    coverageNote.textContent = active && saved ? `Saved ${coverage} / ${sourceFrames} frames` : "";
    coverageNote.title = active && saved && finite(fps) && fps > 0
      ? `Only the saved part is available: ${number(coverage / fps, 2)} s of ${number(sourceFrames / fps, 2)} s`
      : "";
    const overlay = byId("loading-overlay");
    overlay.hidden = !loading && active && !error && Boolean(packet?.frame);
    byId("loading-label").textContent = loading ? "Loading…" : error ? "Cannot process this source" : "Choose a source";
    if (session.tracking_reset_reason) note("Tracking reset", session.tracking_reset_reason);
  }

  function renderCandidates(frame, session) {
    const container = byId("detection-list");
    container.replaceChildren();
    const detections = frame.detections || [];
    if (!detections.length) {
      const empty = document.createElement("p");
      empty.className = "empty-list";
      empty.textContent = "None";
      container.append(empty);
      return;
    }
    for (const detection of detections) {
      const row = document.createElement("button");
      row.type = "button";
      row.className = "candidate";
      const interactive = session.mode === "inference";
      const selected = matchesSelected(detection, frame.selected);
      row.classList.toggle("chosen", Boolean(selected));
      row.classList.toggle("selectable", interactive);
      row.disabled = !interactive;
      const track = detection.track_id == null ? "T—" : `T${detection.track_id}`;
      const id = detection.identity_id == null ? track : `${track} · P${detection.identity_id}`;
      row.setAttribute("aria-label", `${interactive ? "Select" : "Recorded"} ${detection.label} ${id}, score ${number(detection.confidence, 3)}`);
      for (const value of [id, detection.label || "target", number(detection.confidence, 3)]) {
        const span = document.createElement("span");
        span.textContent = value;
        row.append(span);
      }
      if (interactive && detection.center_px) row.addEventListener("click", () => selectTarget(detection.center_px));
      container.append(row);
    }
  }

  function renderMotion(frame, session) {
    const motion = frame?.motion;
    const states = {
      unavailable: "Unavailable", warming_up: "Warming up", observed: "Observed",
      predicted: "Predicted / not detected", expired: "Expired",
    };
    const active = Boolean(frame) && !["empty", "loading", "error"].includes(session.status);
    const status = active && Object.hasOwn(states, motion?.status) ? motion.status : "unavailable";
    byId("motion-readout").dataset.status = status;
    const statusLabel = byId("motion-status");
    if (statusLabel.textContent !== states[status]) statusLabel.textContent = states[status];
    for (const id of ["motion-speed", "motion-vx", "motion-vy", "motion-age"]) byId(id).textContent = "—";
    const direction = byId("motion-direction");
    const arrow = byId("motion-direction-arrow");
    arrow.setAttribute("hidden", "");
    arrow.removeAttribute("transform");
    direction.setAttribute("aria-label", "Direction unavailable");
    byId("motion-direction-label").textContent = "—";

    const vector = motion?.velocity_px_s;
    const hasVelocity = ["observed", "predicted"].includes(status)
      && Array.isArray(vector) && vector.length === 2 && vector.every(finite)
      && finite(motion.speed_px_s) && motion.speed_px_s >= 0;
    if (hasVelocity) {
      const [vx, vy] = vector;
      const signed = (value) => `${value > 0 ? "+" : ""}${number(value, 1)}`;
      byId("motion-speed").textContent = number(motion.speed_px_s, 1);
      byId("motion-vx").textContent = signed(vx);
      byId("motion-vy").textContent = signed(vy);
      if (Math.hypot(vx, vy) > 0) {
        arrow.removeAttribute("hidden");
        arrow.setAttribute("transform", `rotate(${Math.atan2(vy, vx) * 180 / Math.PI} 32 32)`);
        const horizontal = vx > 0 ? "Right" : vx < 0 ? "Left" : "";
        const vertical = vy > 0 ? "down" : vy < 0 ? "up" : "";
        const label = [horizontal, vertical].filter(Boolean).join(" / ");
        byId("motion-direction-label").textContent = label.charAt(0).toUpperCase() + label.slice(1);
        direction.setAttribute("aria-label", `Estimated image direction: ${label.toLowerCase()}. vx ${signed(vx)}, vy ${signed(vy)} pixels per source-video second.`);
      } else {
        byId("motion-direction-label").textContent = "Stationary";
        direction.setAttribute("aria-label", "Stationary image-velocity estimate; no direction.");
      }
    }
    if (status !== "unavailable" && finite(motion?.age_ms) && motion.age_ms >= 0) {
      byId("motion-age").textContent = `${number(motion.age_ms, 0)} ms`;
    }
    const notes = {
      unavailable: "No selected-target motion estimate is available in this frame.",
      warming_up: "Collecting at least three observations before displaying a velocity estimate.",
      observed: "Selected target detected. Velocity is an estimate of its motion in the source image.",
      predicted: "Selected target not detected. The model estimates its position during this gap; target output and yaw are withheld.",
      expired: "The short prediction window has ended. No predicted position or current velocity is available.",
    };
    const reasons = {
      no_selected_target: "Select one target to begin estimating its image velocity.",
      insufficient_observations: notes.warming_up,
      observation: notes.observed,
      short_gap_prediction: notes.predicted,
      prediction_requires_sports_ball: "Selected target not detected. Gap prediction is available only for sports balls.",
      observation_gap_exceeded: "The detection gap exceeded 0.5 s. No prediction or current velocity is available.",
      predicted_center_outside_frame: "Prediction stopped because the estimated center left the source image.",
      target_changed: "The selected target changed. A new motion estimate needs at least three observations.",
      timestamp_reversed: "The source-video timestamp moved backward. The motion estimate has been reset.",
      frame_size_changed: "The source-image size changed. The motion estimate has been reset.",
      measurement_jump: "The observed position changed abruptly. A new motion estimate needs at least three observations.",
      missing_target_identity: "No stable selected trajectory is available for a motion estimate.",
    };
    let description = reasons[motion?.reason] || notes[status];
    if (!active) {
      description = session.status === "loading" ? "Loading a new frame; motion estimates are cleared."
        : session.status === "error" ? "Motion is unavailable while the source cannot be processed."
        : "Load a recording to inspect selected-target motion.";
    } else if (!motion && session.mode === "recorded") {
      description = "The original saved log has no motion data. Use Run model to estimate image velocity.";
    }
    statusLabel.title = description;
  }

  function matchesSelected(detection, selected) {
    return Boolean(selected) && detection.label === selected.label && detection.track_id === selected.track_id
      && Array.isArray(detection.bbox) && detection.bbox.every((value, index) => value === selected.bbox?.[index]);
  }

  function renderFrame(frame, session) {
    renderMotion(frame, session);
    renderAngular(frame, session);
    if (!frame) {
      byId("target-state").textContent = session.status === "error" ? "Error" : session.status === "loading" ? "Loading" : "Waiting";
      byId("target-state-dot").className = `target-dot ${session.status === "error" ? "error" : ""}`;
      byId("target-state").title = "A matching source frame and its results will appear together.";
      for (const id of ["detection-count", "selected-id", "backend-time", "frame-badge", "identity-id"]) byId(id).textContent = "—";
      byId("yaw-value").textContent = "Uncalibrated";
      byId("yaw-value").title = "Measured camera intrinsics are required to convert pixels into angles.";
      byId("position-time").textContent = "00:00.000";
      byId("position-frame").textContent = "—";
      byId("detection-list").replaceChildren();
      return;
    }
    const singleBall = session.target_selection?.mode === "single_ball";
    const predictionGap = ["predicted", "expired"].includes(frame.motion?.status);
    const state = predictionGap ? "lost" : frame.state || "waiting";
    byId("target-state").textContent = title(state);
    byId("target-state-dot").className = `target-dot ${state}`;
    const descriptions = {
      tracking: singleBall ? "A confidence-qualified observation is assigned to the continuous single-ball target B1."
        : frame.selected?.identity_id != null ? "The selected appearance association is present on this trajectory." : "The selected short trajectory is present in this frame.",
      ambiguous: "Several candidates are available. Choose one in Run model.",
      lost: singleBall ? "No ball observation meets the single-ball confidence threshold. Target and yaw output are withheld."
        : "Selected ID missing. Automatic target and yaw output are withheld.",
      waiting: singleBall ? "Waiting for a confidence-qualified ball observation." : "No associated target has been selected yet.",
    };
    byId("target-state").title = descriptions[state] || "Inspect the detections and selected target below.";
    const detections = frame.detections || [];
    byId("detection-count").textContent = String(detections.length);
    const label = session.label || backendInfo(session).label;
    byId("task-label").textContent = label === "sports ball" ? "ball" : label || "";
    const rawTrack = frame.selected?.track_id != null ? `T${frame.selected.track_id}` : "T—";
    byId("selected-id").dataset.logicalTarget = Boolean(frame.selected?.logical_target_id);
    byId("selected-id").textContent = frame.selected?.logical_target_id
      ? `${frame.selected.logical_target_id} · ${rawTrack}` : frame.selected?.track_id != null ? rawTrack : "—";
    byId("selected-id").title = frame.selected?.logical_target_id
      ? "Single-ball scene assumption: B1 continues across tracker ID changes. T is the current backend trajectory; identity is not independently verified."
      : "Current selected backend trajectory.";
    const identityId = frame.selected?.identity_id;
    byId("identity-id").textContent = identityId != null ? `P${identityId}` : "—";
    byId("identity-id").title = session.backend_id === "yunet_sface"
      ? "Experimental face-similarity association within this continuous session. A new track can reuse this appearance ID; ambiguity or loss withholds the target. Seeking resets the gallery."
      : "This model reports short trajectories without persistent appearance reassociation. A returning subject may receive a new track number.";
    byId("selection-source").textContent = session.mode === "recorded" ? "Saved"
      : singleBall ? `Single ball ≥${number(session.target_selection.min_confidence, 2)}`
      : session.selection_mode === "interactive" ? "Clicked" : "Auto";
    byId("selection-source").title = singleBall
      ? "The highest-confidence sports-ball observation at or above this threshold is assigned to B1. Missing or lower-score observations supply no selected target."
      : "Target acquisition mode.";
    const timings = frame.timings || {};
    byId("backend-time").textContent = finite(timings.backend_ms) ? `${number(timings.backend_ms, 2)} ms` : "—";
    byId("backend-time").title = `${timings.source || (session.mode === "recorded" ? "Saved benchmark" : "Current viewer")}. Backend time covers inference and tracking; physical camera-to-result latency is unmeasured.${frame.warmup ? " This is a warmup frame, excluded from steady benchmark timing." : ""}`;
    const angle = frame.target_found === false || state === "lost" ? null : frame.yaw_error_rad;
    const approximateYaw = String(frame.calibration_status || "").startsWith("approximate");
    const calibrated = approximateYaw || String(frame.calibration_status || "").startsWith("measured");
    byId("yaw-value").textContent = predictionGap ? "Unavailable" : finite(angle) ? `${approximateYaw ? "≈ " : ""}${angle >= 0 ? "+" : ""}${angle.toFixed(4)} rad` : calibrated ? "No target" : "Uncalibrated";
    byId("yaw-value").title = predictionGap ? "The selected target is not detected. Prediction is display-only and supplies no usable target angle."
      : finite(angle)
      ? approximateYaw ? "Approximate camera-relative angle from a photo fit and an assumed video mapping; no zoom compensation."
        : "Camera-relative angle from this run's measured calibration. Motor direction remains a separate hardware measurement."
      : calibrated ? "This run has measured calibration, but no usable target angle in this frame."
      : "Measured camera intrinsics are required to convert pixels into angles.";
    byId("position-time").textContent = timeLabel(frame.timestamp_ms);
    byId("position-frame").textContent = `${frame.frame_id} / ${controls.timeline.max}`;
    byId("frame-badge").textContent = `#${frame.frame_id}`;
    if (!draggingTimeline) controls.timeline.value = String(frame.frame_id);
    renderCandidates(frame, session);
  }

  async function applyPacket(next) {
    if (!next || typeof next.revision !== "number" || next.revision < lastRevision) return;
    if (next.revision === lastRevision && packet) return;
    let image = null;
    if (next.image_base64) {
      image = new Image();
      image.src = `data:image/jpeg;base64,${next.image_base64}`;
      await image.decode();
      if (next.revision < lastRevision) return;
    }
    packet = next;
    lastRevision = next.revision;
    if (image) {
      if (canvas.width !== image.naturalWidth || canvas.height !== image.naturalHeight) {
        canvas.width = image.naturalWidth;
        canvas.height = image.naturalHeight;
        canvas.style.aspectRatio = `${image.naturalWidth} / ${image.naturalHeight}`;
      }
      context.drawImage(image, 0, 0);
    } else context.clearRect(0, 0, canvas.width, canvas.height);
    applySession(next.session || {});
    renderFrame(next.frame, next.session || {});
    setError(next.error || null);
  }

  function renderAngular(frame, session) {
    const angular = frame?.angular_motion;
    const active = Boolean(frame) && !["empty", "loading", "error"].includes(session.status);
    const observed = frame?.state === "tracking" && Boolean(frame?.selected) && frame?.target_found !== false
      && !["predicted", "expired"].includes(frame?.motion?.status);
    const valid = active && observed && angular?.status === "available"
      && angular.reference_frame === "camera_relative" && angular.timestamp_ms === frame.timestamp_ms
      && finite(angular.yaw_rate_rad_s) && finite(angular.yaw_rate_deg_s);
    const reasons = {
      calibration_unavailable: "Load matching video-mode calibration. Pixel motion remains available.",
      saved_log_has_no_angular_motion: "This saved log has no angular velocity. Use Run model with matching calibration.",
      warming_up: "Collecting three actual observations for a consistent filtered velocity.",
      prediction_only: "The target is not detected. Ball forecasts do not supply angular velocity.",
      no_selected_observation: "No actual selected target is available in this frame.",
      motion_unavailable: "No observed velocity estimate is available.",
      target_mismatch: "The motion estimate belongs to another target.",
      geometry_mismatch: "Motion and calibration use different image coordinates.",
      stale_motion_state: "The motion estimate does not belong to this frame's video time.",
      motion_state_unavailable: "This log has no matching filtered position and velocity.",
      motion_state_outside_frame: "The filtered position is outside the calibrated image.",
      invalid_numeric_geometry: "The calibrated ray mapping could not be inverted reliably.",
      zoom_unvalidated: "Angular velocity is unavailable during unvalidated zoom.",
      processing_error: "Processing failed; the previous angular velocity was cleared.",
    };
    const reason = !active ? session.status === "error" ? reasons.processing_error : "Load a recording to inspect angular velocity."
      : !observed && angular?.status === "available" ? reasons.no_selected_observation
      : angular?.reason === "calibration_unavailable" && session.calibration_notice ? session.calibration_notice
      : reasons[angular?.reason] || "No usable calibrated angular velocity is available.";
    const approximate = angular?.approximate === true;
    const info = session.calibration;
    const label = valid ? approximate ? "Approximate" : "Observed" : active && angular?.reason === "calibration_unavailable" ? "Uncalibrated"
      : active && angular?.reason === "warming_up" ? "Warming up" : "Unavailable";
    byId("angular-readout").dataset.status = valid ? approximate ? "approximate" : "available" : "unavailable";
    byId("angular-overlay").dataset.status = byId("angular-readout").dataset.status;
    byId("angular-status").textContent = label;
    const prefix = approximate ? "≈ " : "";
    byId("angular-degrees").textContent = valid ? `${prefix}${angular.yaw_rate_deg_s >= 0 ? "+" : ""}${number(angular.yaw_rate_deg_s, 2)}` : "—";
    byId("angular-radians").textContent = valid ? `${prefix}${angular.yaw_rate_rad_s >= 0 ? "+" : ""}${number(angular.yaw_rate_rad_s, 4)}` : "—";
    byId("angular-reason").textContent = valid ? approximate
      ? `Fixed ${number(info?.focal_mm ?? frame?.focal_mm, 0)} mm assumed · ${info?.interpolated ? "endpoint interpolation · " : ""}photo-to-video mapping unverified · no zoom compensation.`
      : "Camera-relative · + right / − left" : reason;
    byId("angular-overlay").textContent = valid
      ? `${approximate ? "Approx yaw rate" : "Yaw rate"} ${angular.yaw_rate_deg_s >= 0 ? "+" : ""}${number(angular.yaw_rate_deg_s, 2)} deg/s`
      : `Yaw rate: ${label}`;
    byId("angular-overlay").title = valid ? approximate ? byId("angular-reason").textContent
      : "Camera-relative bearing rate at this frame's source-video time." : reason;
    byId("angular-status").title = byId("angular-overlay").title;
    const key = `${session.mode}:${session.video_id}`;
    if (key !== calibrationSourceKey) {
      byId("calibration-confirm").checked = false;
      calibrationSourceKey = key;
    }
    const editable = session.mode === "inference" && active;
    byId("apply-calibration").disabled = !editable || commandPending;
    byId("apply-photo-estimate").disabled = !editable || commandPending || !(catalog.photo_calibrations || []).length;
    byId("clear-calibration").disabled = !editable || !session.calibration || commandPending;
    if (info?.profile_id && info.sha256 !== calibrationGeometryKey) {
      byId("photo-profile").value = info.profile_id;
      byId("photo-mapping").value = info.mapping;
    }
    calibrationGeometryKey = info?.sha256 || null;
    byId("calibration-summary").textContent = info
      ? info.approximate ? info.interpolated ? `Approximate · ${info.focal_mm} mm interpolated`
        : `Approximate · ${info.focal_mm} mm · ${info.usable_image_count} photo views`
        : `${info.name} · ${info.focal_mm} mm` : session.mode === "recorded" ? "Saved run is read-only" : "Not loaded";
    byId("calibration-summary").title = info ? info.approximate
      ? `${info.mapping} assumed; crop [${info.assumed_crop.join(", ")}]; ${info.interpolated ? `0 direct views at ${info.focal_mm} mm; endpoint view counts ${info.endpoint_view_counts.join(" + ")}; ` : ""}fixed focal length assumed; no zoom compensation.`
      : `${info.capture_mode}; operator-confirmed fixed capture state`
      : session.calibration_notice || "Apply a measured artifact to the currently loaded video in Run model.";
  }

  byId("photo-estimate-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    if (!packet?.session?.video_id) return;
    const result = await command({action: "set_photo_estimate", video_id: packet.session.video_id,
      profile_id: byId("photo-profile").value, mapping: byId("photo-mapping").value});
    if (result) note("Approximate photo calibration applied; motion warmup restarted");
  });

  byId("calibration-file").addEventListener("change", async (event) => {
    calibrationData = null;
    byId("calibration-confirm").checked = false;
    const file = event.target.files[0];
    if (!file) return;
    try {
      if (file.size > 60000) throw new Error("Choose a calibration JSON smaller than 60 kB.");
      const data = JSON.parse(await file.text());
      if (!data || data.schema_version !== 1 || data.distortion_model !== "opencv_pinhole") {
        throw new Error("Choose a repository-format measured calibration JSON (schema_version 1).");
      }
      calibrationData = data;
      byId("calibration-focal").value = data.focal_mm ?? "";
      byId("calibration-mode").value = data.capture_mode ?? "";
      setError(null);
    } catch (error) { setError(error.message); }
  });
  byId("calibration-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    if (!calibrationData || !packet?.session?.video_id) { setError("Choose measured calibration and load a video first."); return; }
    const result = await command({action: "set_calibration", video_id: packet.session.video_id,
      calibration: calibrationData, name: byId("calibration-file").files[0]?.name || "Calibration",
      focal_mm: Number(byId("calibration-focal").value), capture_mode: byId("calibration-mode").value.trim(),
      capture_match_confirmed: byId("calibration-confirm").checked});
    if (result) note("Calibration applied; motion warmup restarted");
  });
  byId("clear-calibration").addEventListener("click", async () => {
    if (!packet?.session?.video_id) return;
    await command({action: "clear_calibration", video_id: packet.session.video_id});
  });

  async function request(path, options = {}) {
    const response = await fetch(path, {cache: "no-store", ...options});
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || result.message || `Request failed (${response.status})`);
    return result;
  }

  async function command(payload) {
    if (commandPending) return null;
    commandPending = true;
    controls.load.disabled = true;
    try {
      const response = await request("/api/control", {
        method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(payload),
      });
      if (response && typeof response.revision === "number") await applyPacket(response);
      setError(null);
      return response;
    } catch (error) {
      setError(error.message);
      return null;
    } finally {
      commandPending = false;
      controls.load.disabled = packet?.session?.status === "loading";
      renderAngular(packet?.frame, packet?.session || {});
    }
  }

  async function selectTarget(point) {
    if (!packet || packet.session.mode !== "inference") return;
    if (packet.session.playing) {
      await command({action: "pause"});
      note("Paused. Click again to select.");
      return;
    }
    const result = await command({action: "select_target", point, frame_id: packet.frame?.frame_id});
    if (result) note(`Clicked (${number(point[0], 0)}, ${number(point[1], 0)}) px`, "Selection point in original source pixels");
  }

  async function loadCatalog() {
    catalog = await request("/api/catalog");
    populate(controls.run, catalog.runs || [], (item) => item.name || item.id, "No saved runs");
    populate(controls.video, catalog.videos || [], (item) => item.name || item.id, "No videos");
    populate(controls.backend, catalog.backends || [], (item) => `${item.name || item.id} · ${item.label || "target"}`, "No models");
    populate(byId("photo-profile"), catalog.photo_calibrations || [], (item) => item.name, "No local photo fits");
    if (!(catalog.runs || []).length && (catalog.videos || []).length) controls.mode.value = "inference";
    modeFields();
  }

  async function poll() {
    while (!stopped) {
      frameRequest = new AbortController();
      try {
        const result = await request(`/api/frame?after=${lastRevision}`, {signal: frameRequest.signal});
        connection(true);
        const unchanged = !result || result.revision === lastRevision;
        await applyPacket(result);
        if (unchanged) await new Promise((resolve) => setTimeout(resolve, 75));
      } catch (error) {
        if (stopped || error.name === "AbortError") break;
        connection(false);
        setError(`Connection lost: ${error.message}. Retrying…`);
        await new Promise((resolve) => setTimeout(resolve, 1500));
      }
    }
  }

  controls.mode.addEventListener("change", modeFields);
  controls.backend.addEventListener("change", refreshDeviceOptions);
  controls.run.addEventListener("change", refreshDeviceOptions);
  controls.device.addEventListener("change", () => {
    if (controls.mode.value !== "inference" || controls.device.disabled) return;
    deviceChoices.set(controls.backend.value, controls.device.value);
    preferredInferenceDevice = controls.device.value;
    note("Click Load to apply");
  });
  byId("session-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    const mode = controls.mode.value;
    const payload = mode === "recorded" ? {action: "load", mode, run_id: controls.run.value}
      : {action: "load", mode, video_id: controls.video.value, backend_id: controls.backend.value, device: controls.device.value};
    if (mode === "recorded" && !payload.run_id || mode === "inference" && (!payload.video_id || !payload.backend_id)) {
      setError("Choose a video and model first.");
      return;
    }
    note("Loading…");
    await command(payload);
    note("");
  });
  controls.play.addEventListener("click", () => command({action: packet?.session?.playing ? "pause" : "play"}));
  controls.previous.addEventListener("click", () => command({action: "step", delta: -1}));
  controls.next.addEventListener("click", () => command({action: "step", delta: 1}));
  controls.speed.addEventListener("change", () => command({action: "speed", value: Number(controls.speed.value)}));
  controls.clear.addEventListener("click", async () => {
    await command({action: "clear_target"});
    note("Target reset", "Automatic acquisition requires one associated candidate.");
  });
  controls.timeline.addEventListener("pointerdown", () => { draggingTimeline = true; });
  controls.timeline.addEventListener("input", () => { draggingTimeline = true; byId("position-frame").textContent = `→ ${controls.timeline.value}`; });
  controls.timeline.addEventListener("change", async () => {
    const frameId = Number(controls.timeline.value);
    draggingTimeline = false;
    await command({action: "seek", frame_id: frameId});
  });
  window.addEventListener("pointerup", () => { draggingTimeline = false; });
  canvas.addEventListener("click", (event) => {
    if (!packet?.frame || !packet.session?.width || packet.session.status === "loading") return;
    if (packet.session.mode !== "inference") {
      note("Read-only. Use Run model to select.");
      return;
    }
    const rect = canvas.getBoundingClientRect();
    const x = (event.clientX - rect.left) / rect.width;
    const y = (event.clientY - rect.top) / rect.height;
    if (x < 0.5 || x >= 1 || y < 0 || y >= 1) {
      note("Click in the right view");
      return;
    }
    selectTarget([(x - 0.5) * 2 * packet.session.width, y * packet.session.height]);
  });
  window.addEventListener("keydown", (event) => {
    const target = event.target;
    if (target instanceof HTMLElement && (target.isContentEditable || target.closest("input, select, textarea, button, summary, a"))) return;
    if (event.code === "Space" && !controls.play.disabled) {
      event.preventDefault();
      controls.play.click();
    } else if (event.code === "ArrowRight" && !controls.next.disabled) {
      event.preventDefault();
      controls.next.click();
    } else if (event.code === "ArrowLeft" && !controls.previous.disabled) {
      event.preventDefault();
      controls.previous.click();
    }
  });
  window.addEventListener("pagehide", () => { stopped = true; frameRequest?.abort(); });

  for (const control of [controls.play, controls.previous, controls.next, controls.timeline, controls.speed]) control.disabled = true;
  (async () => {
    try {
      await loadCatalog();
      await applyPacket(await request("/api/state"));
      connection(true);
      await poll();
    } catch (error) {
      connection(false);
      setError(`Viewer failed to start: ${error.message}. Check the local server, then refresh.`);
      byId("loading-label").textContent = "Cannot connect";
    }
  })();
})();
