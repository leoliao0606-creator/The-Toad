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

  function note(message) {
    byId("action-note").textContent = message;
  }

  function connection(connected) {
    const element = byId("connection-label");
    element.textContent = connected ? "Local server connected" : "Reconnecting to local server";
    element.parentElement.classList.toggle("offline", !connected);
  }

  function modeFields() {
    const saved = controls.mode.value === "recorded";
    byId("run-field").hidden = !saved;
    byId("video-field").hidden = saved;
    byId("backend-field").hidden = saved;
    byId("mode-note").textContent = saved
      ? "Saved results replay the original detections and selection. They do not run a model again."
      : "Process this recording locally as it plays. Pause, then click a target on the right. Seeking resets tracking; achievable playback speed depends on processing time.";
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
    const help = byId("device-note");
    if (controls.mode.value === "recorded") {
      const run = catalog.runs.find((item) => item.id === controls.run.value);
      const session = packet?.session?.run_id === controls.run.value ? packet.session : {};
      const device = run?.device || session.device || "Unknown";
      setDeviceOptions([{value: String(device), label: deviceLabel(device), available: true}], String(device));
      controls.device.disabled = true;
      help.textContent = "Saved results retain their recorded device. No inference runs during replay.";
      return;
    }
    const backend = backendInfo({backend_id: controls.backend.value});
    const supported = backend.supported_devices || (backend.label === "face" ? ["cpu"] : ["auto", "cpu", "cuda", "mps"]);
    if (!backend.id || supported.every((item) => item === "cpu")) {
      setDeviceOptions([{value: "cpu", label: "CPU", available: true}], "cpu");
      controls.device.disabled = true;
      help.textContent = backend.id ? "This face backend runs on CPU. Loading a comparison restarts tracking." : "Choose a backend to see its supported devices.";
      return;
    }
    const preferred = preferredInferenceDevice ?? deviceChoices.get(backend.id) ?? backend.default_device ?? "auto";
    const devices = (deviceCatalog?.devices || fallbackDevices("Checking local accelerator availability"))
      .filter((item) => supported.includes(deviceFamily(item.value)));
    setDeviceOptions(devices, preferred);
    let message = "Click Load comparison to apply; this restarts tracking. Auto prefers CUDA, then Apple MPS, then CPU.";
    if (!deviceCatalog) message += " Checking available devices…";
    else if (deviceCatalog.error) message += ` Device check: ${deviceCatalog.error}`;
    else {
      const unavailable = devices.filter((item) => !item.available && item.reason);
      if (unavailable.length) message += ` ${unavailable.map((item) => `${item.label}: ${item.reason}`).join(". ")}`;
    }
    help.textContent = message;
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
    byId("result-mode-tag").textContent = saved ? "SAVED" : "FRESH";
    byId("canvas-stage").classList.toggle("selectable", !saved && active && !loading);
    byId("selection-hint").textContent = saved ? "Saved selection is read-only" : playing ? "Pause to select precisely" : "Click a candidate to select";
    const backend = backendInfo(session);
    byId("backend-name").textContent = session.backend_name || backend.name || "—";
    byId("requested-device").textContent = deviceLabel(session.requested_device ?? backend.default_device);
    byId("backend-device").textContent = deviceLabel(session.device || backend.device);
    const sourceFrames = session.total_frames || 0;
    const fps = session.fps;
    const coverage = session.coverage_frames || 0;
    if (active && finite(fps) && fps > 0) {
      byId("coverage-note").textContent = saved
        ? `Saved analysis: ${coverage} of ${sourceFrames} frames · ${number(coverage / fps, 2)} s of ${number(sourceFrames / fps, 2)} s`
        : `Recording: ${sourceFrames} frames · ${number(sourceFrames / fps, 2)} s · Seeking resets tracking`;
    } else byId("coverage-note").textContent = active ? `${sourceFrames} source frames` : "Waiting for a source";
    const overlay = byId("loading-overlay");
    overlay.hidden = !loading && active && !error && Boolean(packet?.frame);
    byId("loading-label").textContent = loading ? "Loading the requested frame…" : error ? "The current source could not be processed" : "Choose a saved run or a source recording";
    if (session.tracking_reset_reason) note(session.tracking_reset_reason);
  }

  function renderCandidates(frame, session) {
    const container = byId("detection-list");
    container.replaceChildren();
    const detections = frame.detections || [];
    if (!detections.length) {
      const empty = document.createElement("p");
      empty.className = "empty-list";
      empty.textContent = "No detections in this frame.";
      container.append(empty);
      return;
    }
    for (const detection of detections) {
      const row = document.createElement("button");
      row.type = "button";
      row.className = "candidate";
      const interactive = session.mode === "inference";
      const selected = frame.selected && detection.track_id != null && detection.track_id === frame.selected.track_id;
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

  function renderFrame(frame, session) {
    if (!frame) {
      byId("target-state").textContent = session.status === "error" ? "Error" : session.status === "loading" ? "Loading" : "Waiting";
      byId("target-state-dot").className = `target-dot ${session.status === "error" ? "error" : ""}`;
      byId("target-state-description").textContent = "A matching source frame and its results will appear together.";
      for (const id of ["detection-count", "selected-id", "backend-time", "frame-badge"]) byId(id).textContent = "—";
      byId("identity-id").textContent = "Unavailable";
      byId("yaw-value").textContent = "Uncalibrated";
      byId("yaw-note").textContent = "Measured camera intrinsics are required to convert pixels into angles.";
      byId("position-time").textContent = "00:00.000";
      byId("position-frame").textContent = "FRAME —";
      byId("detection-list").replaceChildren();
      return;
    }
    const state = frame.state || "waiting";
    byId("target-state").textContent = title(state);
    byId("target-state-dot").className = `target-dot ${state}`;
    const descriptions = {
      tracking: frame.selected?.identity_id != null ? "The selected appearance association is present on this trajectory." : "The selected short trajectory is present in this frame.",
      ambiguous: "Several candidates are available. Choose one in Process video now.",
      lost: "Selected ID missing. Automatic target and yaw output are withheld.",
      waiting: "No associated target has been selected yet.",
    };
    byId("target-state-description").textContent = descriptions[state] || "Inspect the detections and selected target below.";
    const detections = frame.detections || [];
    byId("detection-count").textContent = String(detections.length);
    const label = session.label || backendInfo(session).label;
    byId("task-label").textContent = label === "face" ? "Face detections" : label === "person" ? "Person detections" : label === "sports ball" ? "Sports-ball detections" : "Detected candidates";
    byId("selected-id").textContent = frame.selected && frame.selected.track_id != null ? `T${frame.selected.track_id}` : "—";
    const identityId = frame.selected?.identity_id;
    byId("identity-id").textContent = identityId != null ? `P${identityId}` : "Unavailable";
    byId("identity-note").textContent = session.backend_id === "yunet_sface"
      ? "Experimental face-similarity association within this continuous session. A new track can reuse this appearance ID; ambiguity or loss withholds the target. Seeking resets the gallery."
      : "This backend reports short trajectories without persistent appearance reassociation. A returning subject may receive a new track number.";
    byId("selection-source").textContent = session.mode === "recorded" ? "Saved selection" : session.selection_mode === "interactive" ? "Point selection" : "Automatic selection";
    const timings = frame.timings || {};
    byId("backend-time").textContent = finite(timings.backend_ms) ? `${number(timings.backend_ms, 2)} ms` : "Unavailable";
    byId("timing-source").textContent = `${timings.source || (session.mode === "recorded" ? "Saved benchmark" : "Current viewer")}. Backend time covers inference and tracking; physical camera-to-result latency is unmeasured.${frame.warmup ? " This is a warmup frame, excluded from steady benchmark timing." : ""}`;
    const angle = frame.yaw_error_rad;
    const calibrated = String(frame.calibration_status || "").startsWith("measured");
    byId("yaw-value").textContent = finite(angle) ? `${angle >= 0 ? "+" : ""}${angle.toFixed(4)} rad` : calibrated ? "No selected target" : "Uncalibrated";
    byId("yaw-note").textContent = finite(angle)
      ? "Camera-relative angle from this run's measured calibration. Motor direction remains a separate hardware measurement."
      : calibrated ? "This run has measured calibration, but no usable target angle in this frame."
      : "Measured camera intrinsics are required to convert pixels into angles.";
    byId("position-time").textContent = timeLabel(frame.timestamp_ms);
    byId("position-frame").textContent = `FRAME ${frame.frame_id} / ${controls.timeline.max}`;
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
    }
  }

  async function selectTarget(point) {
    if (!packet || packet.session.mode !== "inference") return;
    if (packet.session.playing) {
      await command({action: "pause"});
      note("Playback paused. Click the target again in this frame to select it precisely.");
      return;
    }
    const result = await command({action: "select_target", point, frame_id: packet.frame?.frame_id});
    if (result) note(`Selection point: (${number(point[0], 1)}, ${number(point[1], 1)}) in original source pixels.`);
  }

  async function loadCatalog() {
    catalog = await request("/api/catalog");
    populate(controls.run, catalog.runs || [], (item) => item.name || item.id, "No saved runs found");
    populate(controls.video, catalog.videos || [], (item) => item.name || item.id, "No recordings found");
    populate(controls.backend, catalog.backends || [], (item) => `${item.name || item.id} · ${item.label || "target"}`, "No backend configurations found");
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
        setError(`Local viewer connection interrupted: ${error.message}. Retrying…`);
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
    note("Device choice is pending. Click Load comparison to apply it and restart tracking.");
  });
  byId("session-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    const mode = controls.mode.value;
    const payload = mode === "recorded" ? {action: "load", mode, run_id: controls.run.value}
      : {action: "load", mode, video_id: controls.video.value, backend_id: controls.backend.value, device: controls.device.value};
    if (mode === "recorded" && !payload.run_id || mode === "inference" && (!payload.video_id || !payload.backend_id)) {
      setError("Choose an available recording and backend before loading.");
      return;
    }
    note(mode === "recorded" ? "Loading saved detections and their original selection." : "Preparing fresh local processing of this recording. Playback starts paused.");
    await command(payload);
  });
  controls.play.addEventListener("click", () => command({action: packet?.session?.playing ? "pause" : "play"}));
  controls.previous.addEventListener("click", () => command({action: "step", delta: -1}));
  controls.next.addEventListener("click", () => command({action: "step", delta: 1}));
  controls.speed.addEventListener("change", () => command({action: "speed", value: Number(controls.speed.value)}));
  controls.clear.addEventListener("click", async () => {
    await command({action: "clear_target"});
    note("Target selection reset. Automatic acquisition requires one associated candidate.");
  });
  controls.timeline.addEventListener("pointerdown", () => { draggingTimeline = true; });
  controls.timeline.addEventListener("input", () => { draggingTimeline = true; byId("position-frame").textContent = `SEEK TO FRAME ${controls.timeline.value}`; });
  controls.timeline.addEventListener("change", async () => {
    const frameId = Number(controls.timeline.value);
    draggingTimeline = false;
    await command({action: "seek", frame_id: frameId});
  });
  window.addEventListener("pointerup", () => { draggingTimeline = false; });
  canvas.addEventListener("click", (event) => {
    if (!packet?.frame || !packet.session?.width || packet.session.status === "loading") return;
    if (packet.session.mode !== "inference") {
      note("Saved selection is read-only. Switch to Process video now, load a recording, and click a target on the right.");
      return;
    }
    const rect = canvas.getBoundingClientRect();
    const x = (event.clientX - rect.left) / rect.width;
    const y = (event.clientY - rect.top) / rect.height;
    if (x < 0.5 || x >= 1 || y < 0 || y >= 1) {
      note("Choose a candidate in the detection view on the right.");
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
      setError(`Viewer initialization failed: ${error.message}. Refresh after checking the local server.`);
      byId("loading-label").textContent = "The viewer could not connect";
    }
  })();
})();
