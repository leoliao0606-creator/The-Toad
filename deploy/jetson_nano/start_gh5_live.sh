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
tracker="${TOAD_TRACKER:-botsort}"
case "$model" in yolo26s|yolo26n) ;; *) echo "TOAD_MODEL must be yolo26s or yolo26n" >&2; exit 2 ;; esac
case "$tracker" in botsort|bytetrack) ;; *) echo "TOAD_TRACKER must be botsort or bytetrack" >&2; exit 2 ;; esac
flow_args=()
case "${TOAD_FLOW_ROI:-0}" in
  0) ;;
  1) flow_args=(--flow-roi) ;;
  *) echo "TOAD_FLOW_ROI must be 0 or 1" >&2; exit 2 ;;
esac
# TOAD_GIMBAL: off | dry-run (plan only, no serial) | observe (read the pan angle; axis disabled,
# ESTOP latched) | serial (ENABLE and send the active path). serial requires an explicit
# TOAD_PAN_SIGN, measured first with observe.
gimbal_args=()
case "${TOAD_GIMBAL:-off}" in
  off) ;;
  dry-run|observe|serial)
    if [ "$TOAD_GIMBAL" = serial ] && [ -z "${TOAD_PAN_SIGN:-}" ]; then
      echo "TOAD_GIMBAL=serial requires TOAD_PAN_SIGN=1 or -1 (measure it with TOAD_GIMBAL=observe)" >&2; exit 2
    fi
    gimbal_args=(--gimbal "$TOAD_GIMBAL" --pan-path "${TOAD_PAN_PATH:-position}" --pan-axis "${TOAD_PAN_AXIS:-1}"
                 --pan-capture-lead-ms "${TOAD_PAN_CAPTURE_LEAD_MS:-0}"
                 --pan-smooth-ms "${TOAD_PAN_SMOOTH_MS:-0}" --pan-velocity-gain "${TOAD_PAN_VELOCITY_GAIN:-2}"
                 --pan-max-step-deg "${TOAD_PAN_MAX_STEP_DEG:-20}" --pan-max-rate-deg-s "${TOAD_PAN_MAX_RATE_DEG_S:-343}"
                 --pan-rate-mode "${TOAD_PAN_RATE_MODE:-full}" --pan-correction-gain "${TOAD_PAN_CORRECTION_GAIN:-1}"
                 --pan-limit-deg "${TOAD_PAN_LIMIT_DEG:-85}")
    if [ -n "${TOAD_PAN_SIGN:-}" ]; then gimbal_args+=(--pan-sign "$TOAD_PAN_SIGN"); fi
    if [ "$TOAD_GIMBAL" != dry-run ]; then
      gimbal_args+=(--gimbal-port "${TOAD_GIMBAL_PORT:-auto}" --motor-supply-v "${TOAD_MOTOR_SUPPLY_V:-12}"
                    --motor-pos-p "${TOAD_MOTOR_POS_P:-20}" --motor-vel-p "${TOAD_MOTOR_VEL_P:-0.4}"
                    --motor-vel-i "${TOAD_MOTOR_VEL_I:-1}" --motor-speed-rad-s "${TOAD_MOTOR_SPEED_RAD_S:-8}")
      if [ "${TOAD_MOTOR_ALLOW_WEAK:-0}" = 1 ]; then gimbal_args+=(--motor-allow-weak); fi
    fi
    if [ "${TOAD_GIMBAL_PRINT:-0}" = 1 ]; then gimbal_args+=(--gimbal-print); fi ;;
  *) echo "TOAD_GIMBAL must be off, dry-run, observe or serial" >&2; exit 2 ;;
esac
exec python3 -u realtime.py --engine "models/${model}_640x384.engine" \
  --tracker-config "${tracker}_realtime.json" --roi "${flow_args[@]}" --device "${1:-auto}" \
  --fourcc MJPG --size 1920x1080 --fps 60 --threshold 0.5 \
  --opencv-threads "${TOAD_OPENCV_THREADS:-3}" \
  --detector-blur-sigma "${TOAD_DETECTOR_BLUR_SIGMA:-0}" \
  --photo-profile calibrations/photo_estimates/photo_12mm.json \
  --photo-mapping center_crop --focal-mm 12 \
  --capture-mode gh5ii_hdmi_1080p60_video_mode_fixed12mm \
  --records "results/gh5-live-${run_stamp}.jsonl" "${gimbal_args[@]}"
