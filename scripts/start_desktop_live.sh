#!/bin/bash
# Live pipeline on this computer instead of the Nano: the UGREEN capture card is
# plugged in here, detection is PyTorch YOLO26s + BoT-SORT (desktop_processor.py),
# and capture, preview, pan planner and STM32 link are the same realtime.py code.
#
#   bash scripts/start_desktop_live.sh [auto|/dev/videoX]
#   TOAD_SIMULATE_VIDEO=../test_footage_1/P1014364.MP4 bash scripts/start_desktop_live.sh
#
# Preview: http://127.0.0.1:8878 (local, no tunnel). Records: results/desktop-live/.
# TOAD_GIMBAL / TOAD_PAN_* / TOAD_MOTOR_* mean the same as in
# deploy/jetson_nano/start_gh5_live.sh; keep the block below in step with it.
set -euo pipefail
cd "$(dirname "$0")/.."
if [ "$#" -gt 1 ]; then
  echo "Usage: bash scripts/start_desktop_live.sh [auto|/dev/videoX]" >&2
  exit 2
fi
mkdir -p results/desktop-live
run_stamp=$(date -u +%Y%m%dT%H%M%SZ)
python="${TOAD_PYTHON:-.venv/bin/python}"
# gimbal_link.py imports the teammate's stm32h7_driver / usb_control (observe and serial modes).
export PYTHONPATH="$PWD/Stm32H7Driver${PYTHONPATH:+:$PYTHONPATH}"
if [ -n "${TOAD_SIMULATE_VIDEO:-}" ]; then
  source_args=(--simulate-video "$TOAD_SIMULATE_VIDEO")
else
  source_args=(--device "${1:-auto}" --fourcc MJPG --size 1920x1080 --fps 60)
fi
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
exec "$python" -u deploy/jetson_nano/realtime.py --backend desktop \
  --desktop-device "${TOAD_DESKTOP_DEVICE:-0}" "${source_args[@]}" --threshold 0.5 \
  --opencv-threads "${TOAD_OPENCV_THREADS:-3}" \
  --detector-blur-sigma "${TOAD_DETECTOR_BLUR_SIGMA:-0}" \
  --photo-profile calibrations/photo_estimates/photo_12mm.json \
  --photo-mapping center_crop --focal-mm 12 \
  --capture-mode gh5ii_hdmi_1080p60_video_mode_fixed12mm \
  --records "results/desktop-live/gh5-live-${run_stamp}.jsonl" "${gimbal_args[@]}"
