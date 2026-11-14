#!/bin/bash
# Capture parameters from the 2026-11-03 laptop handoff; verify the Nano node.
set -euo pipefail
cd "$(dirname "$0")"
if [ "$#" -gt 1 ]; then
  echo "Usage: bash start_gh5_live.sh [auto|/dev/videoX]" >&2
  echo "Choose the UGREEN image node (sysfs index=0); its Nano number may differ." >&2
  exit 2
fi
mkdir -p results
run_stamp=$(date -u +%Y%m%dT%H%M%SZ)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
model="${TOAD_MODEL:-yolo26s}"
# Detector input (TensorRT engine models/<model>_<WxH>.engine) and capture size. The photo calibration
# adapts to the capture size; re-measure lead and bearing scale after changing it.
engine_size="${TOAD_ENGINE_SIZE:-640x384}"
capture_size="${TOAD_CAPTURE_SIZE:-1920x1080}"
case "$engine_size" in *[!0-9x]*|x*|*x) echo "TOAD_ENGINE_SIZE must look like 512x288" >&2; exit 2 ;; esac
case "$capture_size" in 1920x1080|1280x720) ;; *) echo "TOAD_CAPTURE_SIZE must be 1920x1080 or 1280x720" >&2; exit 2 ;; esac
if [ ! -f "models/${model}_${engine_size}.engine" ]; then echo "missing models/${model}_${engine_size}.engine" >&2; exit 2; fi
tracker="${TOAD_TRACKER:-botsort}"
case "$model" in yolo26s|yolo26n) ;; *) echo "TOAD_MODEL must be yolo26s or yolo26n" >&2; exit 2 ;; esac
case "$tracker" in botsort|bytetrack) ;; *) echo "TOAD_TRACKER must be botsort or bytetrack" >&2; exit 2 ;; esac
# V4L2 driver buffers. The Nano decodes 1080p MJPG at about 28 FPS, so the default four buffers stay full
# and each read returns a queued frame: screen-to-arrival median 234.6 ms with 4, 169.9 ms with 2 (28.9 FPS),
# 160.9 ms with 1 (20.1 FPS), measured 2026-11-11 with scripts/measure_timer_latency.py. 0 keeps the driver default.
capture_buffers="${TOAD_CAPTURE_BUFFERS:-2}"
case "$capture_buffers" in
  0) capture_args=() ;;
  [1-9]) capture_args=(--capture-buffers "$capture_buffers") ;;
  *) echo "TOAD_CAPTURE_BUFFERS must be 0 (driver default) or 1-9" >&2; exit 2 ;;
esac
case "${TOAD_PIPELINE:-0}" in
  0) pipeline_args=() ;;
  1) pipeline_args=(--pipeline-inference) ;;
  *) echo "TOAD_PIPELINE must be 0 or 1" >&2; exit 2 ;;
esac
flow_args=()
case "${TOAD_FLOW_ROI:-0}" in
  0) ;;
  1) flow_args=(--flow-roi) ;;
  *) echo "TOAD_FLOW_ROI must be 0 or 1" >&2; exit 2 ;;
esac
# TOAD_GIMBAL: off | dry-run (plan only, no serial) | observe (read the pan angle; axis disabled,
# ESTOP latched) | serial (ENABLE and send the active path). serial requires an explicit
# TOAD_PAN_SIGN, measured first with observe.
# Pan defaults measured on this rig on 2026-11-11 (GH5 II 12 mm video mode, lens O.I.S. off, two capture
# buffers): capture lead 130 ms and bearing scale 0.84 from a static ball and a hand-turned pan in observe
# mode; kalman + current feed-forward + ramp set point + gain 0.5 gave the steadiest pan (0.28 deg RMS
# with a still ball). Re-measure lead and scale if the camera, lens, mode, buffers or computer change.
# TOAD_PAN_SIGN and TOAD_MOTOR_ALLOW_WEAK stay explicit.
gimbal_args=()
case "${TOAD_GIMBAL:-off}" in
  off) ;;
  dry-run|observe|serial)
    if [ "$TOAD_GIMBAL" = serial ] && [ -z "${TOAD_PAN_SIGN:-}" ]; then
      echo "TOAD_GIMBAL=serial requires TOAD_PAN_SIGN=1 or -1 (measure it with TOAD_GIMBAL=observe)" >&2; exit 2
    fi
    gimbal_args=(--gimbal "$TOAD_GIMBAL" --pan-path "${TOAD_PAN_PATH:-position}" --pan-axis "${TOAD_PAN_AXIS:-1}"
                 --pan-capture-lead-ms "${TOAD_PAN_CAPTURE_LEAD_MS:-130}" --pan-capture-time "${TOAD_PAN_CAPTURE_TIME:-host}"
                 --pan-smooth-ms "${TOAD_PAN_SMOOTH_MS:-0}" --pan-velocity-gain "${TOAD_PAN_VELOCITY_GAIN:-2}"
                 --pan-max-step-deg "${TOAD_PAN_MAX_STEP_DEG:-10}" --pan-max-rate-deg-s "${TOAD_PAN_MAX_RATE_DEG_S:-120}"
                 --pan-rate-mode "${TOAD_PAN_RATE_MODE:-kalman}" --pan-correction-gain "${TOAD_PAN_CORRECTION_GAIN:-0.5}"
                 --pan-kalman-tau-ms "${TOAD_PAN_KALMAN_TAU_MS:-120}" --pan-kalman-sigma-deg "${TOAD_PAN_KALMAN_SIGMA_DEG:-0.2}"
                 --pan-kalman-accel "${TOAD_PAN_KALMAN_ACCEL:-10}" --pan-kalman-feed-forward "${TOAD_PAN_KALMAN_FEED_FORWARD:-current}"
                 --pan-kalman-ff-deadband-deg-s "${TOAD_PAN_KALMAN_FF_DEADBAND_DEG_S:-0}" --pan-bearing-scale "${TOAD_PAN_BEARING_SCALE:-0.84}"
                 --pan-kalman-stop-sigma "${TOAD_PAN_KALMAN_STOP_SIGMA:-0}" --pan-kalman-stop-keep "${TOAD_PAN_KALMAN_STOP_KEEP:-0.3}"
                 --pan-setpoint-mode "${TOAD_PAN_SETPOINT_MODE:-ramp}" --pan-ramp-hold-ms "${TOAD_PAN_RAMP_HOLD_MS:-250}" --pan-ramp-refresh-ms "${TOAD_PAN_RAMP_REFRESH_MS:-40}"
                 --pan-still-window-ms "${TOAD_PAN_STILL_WINDOW_MS:-0}" --pan-still-band-deg "${TOAD_PAN_STILL_BAND_DEG:-2}" --pan-correction-deadband-deg "${TOAD_PAN_CORRECTION_DEADBAND_DEG:-0}"
                 --pan-limit-deg "${TOAD_PAN_LIMIT_DEG:-85}")
    if [ -n "${TOAD_PAN_SIGN:-}" ]; then gimbal_args+=(--pan-sign "$TOAD_PAN_SIGN"); fi
    if [ "$TOAD_GIMBAL" != dry-run ]; then
      gimbal_args+=(--gimbal-port "${TOAD_GIMBAL_PORT:-auto}" --motor-supply-v "${TOAD_MOTOR_SUPPLY_V:-12}"
                    --motor-pos-p "${TOAD_MOTOR_POS_P:-20}" --motor-vel-p "${TOAD_MOTOR_VEL_P:-1.0}"
                    --motor-vel-i "${TOAD_MOTOR_VEL_I:-1}" --motor-speed-rad-s "${TOAD_MOTOR_SPEED_RAD_S:-3}"
                    --motor-poll-hz "${TOAD_MOTOR_POLL_HZ:-30}")
      if [ "${TOAD_MOTOR_ALLOW_WEAK:-0}" = 1 ]; then gimbal_args+=(--motor-allow-weak); fi
    fi
    if [ "${TOAD_GIMBAL_PRINT:-0}" = 1 ]; then gimbal_args+=(--gimbal-print); fi ;;
  *) echo "TOAD_GIMBAL must be off, dry-run, observe or serial" >&2; exit 2 ;;
esac
exec python3 -u realtime.py --engine "models/${model}_${engine_size}.engine" \
  --tracker-config "${tracker}_realtime.json" --roi "${flow_args[@]}" --device "${1:-auto}" \
  --fourcc MJPG --size "$capture_size" --fps 60 "${capture_args[@]}" --threshold 0.5 \
  --opencv-threads "${TOAD_OPENCV_THREADS:-3}" \
  "${pipeline_args[@]}" \
  --detector-blur-sigma "${TOAD_DETECTOR_BLUR_SIGMA:-0}" \
  --photo-profile calibrations/photo_estimates/photo_12mm.json \
  --photo-mapping center_crop --focal-mm 12 \
  --capture-mode gh5ii_hdmi_1080p60_video_mode_fixed12mm \
  --records "results/gh5-live-${run_stamp}.jsonl" "${gimbal_args[@]}"
