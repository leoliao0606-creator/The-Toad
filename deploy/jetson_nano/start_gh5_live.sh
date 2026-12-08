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
# The record name's time. The Nano's clock resets on every boot, so scripts/nano_live.sh passes the laptop's time
# (TOAD_RUN_STAMP, UTC, YYYYMMDDTHHMMSSZ); without it the Nano's own clock is used.
run_stamp=$(date -u +%Y%m%dT%H%M%SZ)
if [ -n "${TOAD_RUN_STAMP:-}" ]; then
  case "$TOAD_RUN_STAMP" in
    [0-9][0-9][0-9][0-9][0-1][0-9][0-3][0-9]T[0-2][0-9][0-5][0-9][0-5][0-9]Z) run_stamp="$TOAD_RUN_STAMP" ;;
    *) echo "TOAD_RUN_STAMP must look like 20261116T220000Z" >&2; exit 2 ;;
  esac
  if [ -e "results/gh5-live-${run_stamp}.jsonl" ]; then run_stamp=$(date -u +%Y%m%dT%H%M%SZ); fi  # never overwrite
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
model="${TOAD_MODEL:-yolo26s}"
# Detector input (TensorRT engine models/<model>_<WxH>.engine) and capture size. The photo calibration
# adapts to the capture size; re-measure lead and bearing scale after changing it.
# Default since 2026-11-14 is the fast path: 720p capture, 448x256 engine, pipelined inference and
# ByteTrack (Nano live runs 2026-11-05: about 23 results/s, read-to-result median 87 ms; the 1080p,
# 640x384, sequential, BoT-SORT chain gave 8.7 results/s and 125 ms). TOAD_CAPTURE_SIZE=1920x1080
# TOAD_ENGINE_SIZE=640x384 TOAD_PIPELINE=0 TOAD_TRACKER=botsort restores the old chain.
engine_size="${TOAD_ENGINE_SIZE:-448x256}"
capture_size="${TOAD_CAPTURE_SIZE:-1280x720}"
case "$engine_size" in *[!0-9x]*|x*|*x) echo "TOAD_ENGINE_SIZE must look like 512x288" >&2; exit 2 ;; esac
case "$capture_size" in 1920x1080|1280x720) ;; *) echo "TOAD_CAPTURE_SIZE must be 1920x1080 or 1280x720" >&2; exit 2 ;; esac
if [ ! -f "models/${model}_${engine_size}.engine" ]; then echo "missing models/${model}_${engine_size}.engine" >&2; exit 2; fi
tracker="${TOAD_TRACKER:-bytetrack}"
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
case "${TOAD_PIPELINE:-1}" in
  0) pipeline_args=() ;;
  1) pipeline_args=(--pipeline-inference) ;;
  *) echo "TOAD_PIPELINE must be 0 or 1" >&2; exit 2 ;;
esac
# Resize/letterbox on the GPU (gpu_preprocess.py): same pixels as cv2.resize INTER_AREA within one grey
# level; saves about 15 ms of CPU per frame at 720p. Not combinable with TOAD_DETECTOR_BLUR_SIGMA.
case "${TOAD_GPU_PREPROCESS:-1}" in
  0) gpu_args=() ;;
  1) gpu_args=(--gpu-preprocess) ;;
  *) echo "TOAD_GPU_PREPROCESS must be 0 or 1" >&2; exit 2 ;;
esac
# Between-detection tracking (ball_tracker.py): follow the ball in every camera frame with a template
# from the newest detection while the GPU detects; rows at up to the camera rate, read-to-row in a few ms.
# Needs TOAD_PIPELINE=1. Opt-in until checked on the rig (benchmark_ball_tracker.py on a recorded clip).
case "${TOAD_TRACK_BETWEEN:-0}" in
  0) track_args=() ;;
  1) if [ "${TOAD_PIPELINE:-1}" != 1 ] || [ "${TOAD_FLOW_ROI:-0}" != 0 ]; then
       echo "TOAD_TRACK_BETWEEN=1 needs TOAD_PIPELINE=1 and TOAD_FLOW_ROI=0" >&2; exit 2
     fi
     track_args=(--track-between --track-template-px "${TOAD_TRACK_TEMPLATE_PX:-40}"
                 --track-min-score "${TOAD_TRACK_MIN_SCORE:-0.6}" --track-max-age-ms "${TOAD_TRACK_MAX_AGE_MS:-200}")
     if [ "${TOAD_TRACK_GRAY:-0}" = 1 ]; then track_args+=(--track-gray); fi ;;
  *) echo "TOAD_TRACK_BETWEEN must be 0 or 1" >&2; exit 2 ;;
esac
# Crop detector: a smaller engine (models/<model>_<SIZE>.engine, e.g. 256x256) runs on a square crop of
# TOAD_CROP_SCALE x the ball size around the predicted ball; the main engine scans the full frame at least
# every TOAD_CROP_FULL_SCAN_MS and whenever the ball was lost. Needs TOAD_GPU_PREPROCESS=1. Off when empty.
crop_args=()
if [ -n "${TOAD_CROP_ENGINE_SIZE:-}" ]; then
  if [ ! -f "models/${model}_${TOAD_CROP_ENGINE_SIZE}.engine" ]; then
    echo "missing models/${model}_${TOAD_CROP_ENGINE_SIZE}.engine (build it with build_engine.py)" >&2; exit 2
  fi
  if [ "${#gpu_args[@]}" -eq 0 ]; then echo "TOAD_CROP_ENGINE_SIZE needs TOAD_GPU_PREPROCESS=1" >&2; exit 2; fi
  crop_args=(--crop-engine "models/${model}_${TOAD_CROP_ENGINE_SIZE}.engine" --crop-scale "${TOAD_CROP_SCALE:-2.5}"
             --crop-full-scan-ms "${TOAD_CROP_FULL_SCAN_MS:-750}")
fi
if [ "${TOAD_DETECTOR_BLUR_SIGMA:-0}" != 0 ] && [ "${#gpu_args[@]}" -gt 0 ]; then
  echo "TOAD_DETECTOR_BLUR_SIGMA runs on the CPU: also set TOAD_GPU_PREPROCESS=0" >&2; exit 2
fi
# Pan timing measured per capture chain: lead = exposure to the frame time stamp, bearing scale from a
# static ball and a hand-turned pan (observe mode). 720p uses the V4L2 driver time stamp (85 ms, 0.80,
# 2026-11-11); 1080p the host read time (130 ms, 0.84). The TOAD_PAN_* variables override them.
case "$capture_size" in
  1280x720) default_lead_ms=85 default_capture_time=driver default_bearing_scale=0.80 ;;
  *) default_lead_ms=130 default_capture_time=host default_bearing_scale=0.84 ;;
esac
flow_args=()
case "${TOAD_FLOW_ROI:-0}" in
  0) ;;
  1) flow_args=(--flow-roi) ;;
  *) echo "TOAD_FLOW_ROI must be 0 or 1" >&2; exit 2 ;;
esac
case "${TOAD_TOUCH_SELECT:-0}" in
  0) touch_args=() ;;
  1) touch_args=(--touch-select --touch-ui "${TOAD_TOUCH_UI:-browser}") ;;
  *) echo "TOAD_TOUCH_SELECT must be 0 or 1" >&2; exit 2 ;;
esac
# TOAD_GIMBAL: off | dry-run (plan only, no serial) | observe (read the pan angle; axis disabled,
# ESTOP latched) | serial (ENABLE and send the active path). serial requires an explicit
# TOAD_PAN_SIGN, measured first with observe.
# Pan defaults measured on this rig on 2026-11-11 (GH5 II 12 mm video mode, lens O.I.S. off, two capture
# buffers): capture lead and bearing scale per capture size (above) from a static ball and a hand-turned pan
# in observe mode; kalman + current feed-forward + ramp set point + gain 0.5 gave the steadiest pan (0.28 deg RMS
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
                 --pan-capture-lead-ms "${TOAD_PAN_CAPTURE_LEAD_MS:-$default_lead_ms}" --pan-lead-detect "${TOAD_PAN_LEAD_DETECT:-on}" --pan-capture-time "${TOAD_PAN_CAPTURE_TIME:-$default_capture_time}"
                 --pan-smooth-ms "${TOAD_PAN_SMOOTH_MS:-0}" --pan-velocity-gain "${TOAD_PAN_VELOCITY_GAIN:-2}"
                 --pan-max-step-deg "${TOAD_PAN_MAX_STEP_DEG:-10}" --pan-max-rate-deg-s "${TOAD_PAN_MAX_RATE_DEG_S:-120}"
                 --pan-rate-mode "${TOAD_PAN_RATE_MODE:-kalman}" --pan-correction-gain "${TOAD_PAN_CORRECTION_GAIN:-0.5}"
                 --pan-kalman-tau-ms "${TOAD_PAN_KALMAN_TAU_MS:-120}" --pan-kalman-sigma-deg "${TOAD_PAN_KALMAN_SIGMA_DEG:-0.2}"
                 --pan-kalman-accel "${TOAD_PAN_KALMAN_ACCEL:-10}" --pan-kalman-feed-forward "${TOAD_PAN_KALMAN_FEED_FORWARD:-current}"
                 --pan-kalman-ff-deadband-deg-s "${TOAD_PAN_KALMAN_FF_DEADBAND_DEG_S:-0}" --pan-bearing-scale "${TOAD_PAN_BEARING_SCALE:-$default_bearing_scale}"
                 --pan-kalman-stop-sigma "${TOAD_PAN_KALMAN_STOP_SIGMA:-0}" --pan-kalman-stop-keep "${TOAD_PAN_KALMAN_STOP_KEEP:-0.3}" --pan-kalman-min-updates "${TOAD_PAN_KALMAN_MIN_UPDATES:-0}"
                 --pan-setpoint-mode "${TOAD_PAN_SETPOINT_MODE:-ramp}" --pan-ramp-hold-ms "${TOAD_PAN_RAMP_HOLD_MS:-250}" --pan-ramp-refresh-ms "${TOAD_PAN_RAMP_REFRESH_MS:-40}"
                 --pan-still-window-ms "${TOAD_PAN_STILL_WINDOW_MS:-0}" --pan-still-band-deg "${TOAD_PAN_STILL_BAND_DEG:-2}" --pan-correction-deadband-deg "${TOAD_PAN_CORRECTION_DEADBAND_DEG:-0}" --pan-correction-deadband-gain "${TOAD_PAN_CORRECTION_DEADBAND_GAIN:-0}"
                 --pan-limit-deg "${TOAD_PAN_LIMIT_DEG:-85}")
    if [ -n "${TOAD_PAN_SIGN:-}" ]; then gimbal_args+=(--pan-sign "$TOAD_PAN_SIGN"); fi
    if [ "${TOAD_PAN_RAMP_HOLD_ON_LOSS:-0}" = 1 ]; then gimbal_args+=(--pan-ramp-hold-on-loss); fi
    if [ -n "${TOAD_PAN_GAIN_SCHEDULE:-}" ]; then  # gain sweep, scored by gain_sweep.py
      gimbal_args+=(--pan-gain-schedule "$TOAD_PAN_GAIN_SCHEDULE" --pan-gain-step-s "${TOAD_PAN_GAIN_STEP_S:-20}"); fi
    # TOAD_PAN_SETPOINT_MODE=smooth: set-point generator (gimbal_bridge.SmoothSetpoint); run_live.sh smooth sets it up.
    gimbal_args+=(--pan-smooth-response-ms "${TOAD_PAN_SMOOTH_RESPONSE_MS:-170}" --pan-smooth-lead "${TOAD_PAN_SMOOTH_LEAD:-1}"
                  --pan-smooth-play-deg "${TOAD_PAN_SMOOTH_PLAY_DEG:-0.5}" --pan-smooth-relax-ms "${TOAD_PAN_SMOOTH_RELAX_MS:-1000}"
                  --pan-smooth-max-rate-deg-s "${TOAD_PAN_SMOOTH_MAX_RATE_DEG_S:-90}" --pan-smooth-rate-fade "${TOAD_PAN_SMOOTH_RATE_FADE:-10}"
                  --pan-smooth-predict "${TOAD_PAN_SMOOTH_PREDICT:-0.7}" --pan-smooth-refresh-ms "${TOAD_PAN_SMOOTH_REFRESH_MS:-20}"
                  --pan-smooth-loss-coast-ms "${TOAD_PAN_SMOOTH_LOSS_COAST_MS:-150}" --pan-smooth-steady-ms "${TOAD_PAN_SMOOTH_STEADY_MS:-50}")
    if [ -n "${TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE:-}" ]; then  # response sweep (ms), scored by gain_sweep.py
      gimbal_args+=(--pan-smooth-response-schedule "$TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE" --pan-gain-step-s "${TOAD_PAN_GAIN_STEP_S:-20}"); fi
    if [ "$TOAD_GIMBAL" != dry-run ]; then
      gimbal_args+=(--gimbal-port "${TOAD_GIMBAL_PORT:-auto}" --motor-supply-v "${TOAD_MOTOR_SUPPLY_V:-12}"
                    --motor-pos-p "${TOAD_MOTOR_POS_P:-20}" --motor-vel-p "${TOAD_MOTOR_VEL_P:-1.0}"
                    --motor-vel-i "${TOAD_MOTOR_VEL_I:-1}" --motor-speed-rad-s "${TOAD_MOTOR_SPEED_RAD_S:-3}"
                    --motor-poll-hz "${TOAD_MOTOR_POLL_HZ:-50}")
      if [ "${TOAD_MOTOR_ALLOW_WEAK:-0}" = 1 ]; then gimbal_args+=(--motor-allow-weak); fi
    fi
    if [ "${TOAD_GIMBAL_PRINT:-0}" = 1 ]; then gimbal_args+=(--gimbal-print); fi ;;
  *) echo "TOAD_GIMBAL must be off, dry-run, observe or serial" >&2; exit 2 ;;
esac
# TOAD_ARM: off | dry-run | observe | serial: the three-axis Teensy arm (arm_tracking.py).
arm_args=()
case "${TOAD_ARM:-off}" in
  off) ;;
  dry-run|observe|serial)
    arm_args=(--arm "$TOAD_ARM" --arm-port "${TOAD_ARM_PORT:-auto}" --arm-cone-deg "${TOAD_ARM_CONE_DEG:-30}" --arm-neutral "${TOAD_ARM_NEUTRAL:-level}"
              --arm-capture-time "${TOAD_ARM_CAPTURE_TIME:-$default_capture_time}"
              --arm-capture-lead-ms "${TOAD_ARM_CAPTURE_LEAD_MS:-$default_lead_ms}"
              --arm-predict-extra-ms "${TOAD_ARM_PREDICT_EXTRA_MS:-40}" --arm-ray-scale "${TOAD_ARM_RAY_SCALE:-$default_bearing_scale}"
              --arm-kalman-sigma-deg "${TOAD_ARM_KALMAN_SIGMA_DEG:-0.4}" --arm-kalman-accel "${TOAD_ARM_KALMAN_ACCEL:-1}"
              --arm-kalman-tau-ms "${TOAD_ARM_KALMAN_TAU_MS:-150}" --arm-play-deg "${TOAD_ARM_PLAY_DEG:-0.6}"
              --arm-follow-omega "${TOAD_ARM_FOLLOW_OMEGA:-10}" --arm-follow-speed "${TOAD_ARM_FOLLOW_SPEED:-90}"
              --arm-follow-accel "${TOAD_ARM_FOLLOW_ACCEL:-400}" --arm-speed "${TOAD_ARM_SPEED:-1}"
              --arm-lost "${TOAD_ARM_LOST:-hold}" --arm-lost-hold-s "${TOAD_ARM_LOST_HOLD_S:-3}" --arm-idle "${TOAD_ARM_IDLE:-hold}"
              --arm-image-rotation "${TOAD_ARM_IMAGE_ROTATION:-0}" --arm-feed-forward "${TOAD_ARM_FEED_FORWARD:-current}" --arm-m3-speed "${TOAD_ARM_M3_SPEED:-1}")
    if [ "${TOAD_ARM_WAIT_FOR_TARGET:-0}" = 1 ]; then arm_args+=(--arm-wait-for-target); fi
    if [ "${TOAD_ARM_IMAGE_MIRROR:-0}" = 1 ]; then arm_args+=(--arm-image-mirror); fi
    if [ -n "${TOAD_ARM_SUPPLY_V:-}" ]; then arm_args+=(--arm-supply-v "$TOAD_ARM_SUPPLY_V"); fi
    if [ "${TOAD_ARM_PRINT:-1}" = 1 ]; then arm_args+=(--arm-print); fi ;;
  *) echo "TOAD_ARM must be off, dry-run, observe or serial" >&2; exit 2 ;;
esac
exec python3 -u realtime.py --engine "models/${model}_${engine_size}.engine" \
  --tracker-config "${tracker}_realtime.json" --roi "${flow_args[@]}" --device "${1:-auto}" \
  --fourcc MJPG --size "$capture_size" --fps 60 "${capture_args[@]}" --threshold "${TOAD_THRESHOLD:-0.5}" --status-interval-s "${TOAD_STATUS_S:-1}" \
  --pan-figure "${TOAD_PAN_FIGURE:-on}" \
  --opencv-threads "${TOAD_OPENCV_THREADS:-3}" \
  "${pipeline_args[@]}" "${gpu_args[@]}" "${track_args[@]}" "${crop_args[@]}" "${touch_args[@]}" \
  --detector-blur-sigma "${TOAD_DETECTOR_BLUR_SIGMA:-0}" \
  --photo-profile calibrations/photo_estimates/photo_12mm.json \
  --photo-mapping center_crop --focal-mm 12 \
  --capture-mode gh5ii_hdmi_1080p60_video_mode_fixed12mm \
  --records "results/gh5-live-${run_stamp}.jsonl" "${gimbal_args[@]}" "${arm_args[@]}"
