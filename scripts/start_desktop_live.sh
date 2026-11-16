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
# Pan defaults measured with this laptop on 2026-11-11 (GH5 II 12 mm video mode, lens O.I.S. off,
# capture card on this computer, driver-default buffers, about 58 results/s): capture lead 80 ms and
# bearing scale 0.81 from a static ball and a hand-turned pan in observe mode; kalman + current
# feed-forward + ramp set point + gain 0.5 tracked without the Nano's stepwise motion. Re-measure lead and
# scale if the camera, lens, mode or computer change. TOAD_PAN_SIGN and TOAD_MOTOR_ALLOW_WEAK stay explicit.
gimbal_args=()
case "${TOAD_GIMBAL:-off}" in
  off) ;;
  dry-run|observe|serial)
    if [ "$TOAD_GIMBAL" = serial ] && [ -z "${TOAD_PAN_SIGN:-}" ]; then
      echo "TOAD_GIMBAL=serial requires TOAD_PAN_SIGN=1 or -1 (measure it with TOAD_GIMBAL=observe)" >&2; exit 2
    fi
    gimbal_args=(--gimbal "$TOAD_GIMBAL" --pan-path "${TOAD_PAN_PATH:-position}" --pan-axis "${TOAD_PAN_AXIS:-1}"
                 --pan-capture-lead-ms "${TOAD_PAN_CAPTURE_LEAD_MS:-80}" --pan-lead-detect "${TOAD_PAN_LEAD_DETECT:-on}" --pan-capture-time "${TOAD_PAN_CAPTURE_TIME:-host}"
                 --pan-smooth-ms "${TOAD_PAN_SMOOTH_MS:-0}" --pan-velocity-gain "${TOAD_PAN_VELOCITY_GAIN:-2}"
                 --pan-max-step-deg "${TOAD_PAN_MAX_STEP_DEG:-10}" --pan-max-rate-deg-s "${TOAD_PAN_MAX_RATE_DEG_S:-120}"
                 --pan-rate-mode "${TOAD_PAN_RATE_MODE:-kalman}" --pan-correction-gain "${TOAD_PAN_CORRECTION_GAIN:-0.5}"
                 --pan-kalman-tau-ms "${TOAD_PAN_KALMAN_TAU_MS:-120}" --pan-kalman-sigma-deg "${TOAD_PAN_KALMAN_SIGMA_DEG:-0.2}"
                 --pan-kalman-accel "${TOAD_PAN_KALMAN_ACCEL:-10}" --pan-kalman-feed-forward "${TOAD_PAN_KALMAN_FEED_FORWARD:-current}"
                 --pan-kalman-ff-deadband-deg-s "${TOAD_PAN_KALMAN_FF_DEADBAND_DEG_S:-0}" --pan-bearing-scale "${TOAD_PAN_BEARING_SCALE:-0.81}"
                 --pan-kalman-stop-sigma "${TOAD_PAN_KALMAN_STOP_SIGMA:-0}" --pan-kalman-stop-keep "${TOAD_PAN_KALMAN_STOP_KEEP:-0.3}" --pan-kalman-min-updates "${TOAD_PAN_KALMAN_MIN_UPDATES:-0}"
                 --pan-setpoint-mode "${TOAD_PAN_SETPOINT_MODE:-ramp}" --pan-ramp-hold-ms "${TOAD_PAN_RAMP_HOLD_MS:-250}" --pan-ramp-refresh-ms "${TOAD_PAN_RAMP_REFRESH_MS:-40}"
                 --pan-still-window-ms "${TOAD_PAN_STILL_WINDOW_MS:-0}" --pan-still-band-deg "${TOAD_PAN_STILL_BAND_DEG:-2}" --pan-correction-deadband-deg "${TOAD_PAN_CORRECTION_DEADBAND_DEG:-0}" --pan-correction-deadband-gain "${TOAD_PAN_CORRECTION_DEADBAND_GAIN:-0}"
                 --pan-limit-deg "${TOAD_PAN_LIMIT_DEG:-85}")
    if [ -n "${TOAD_PAN_SIGN:-}" ]; then gimbal_args+=(--pan-sign "$TOAD_PAN_SIGN"); fi
    if [ "${TOAD_PAN_RAMP_HOLD_ON_LOSS:-0}" = 1 ]; then gimbal_args+=(--pan-ramp-hold-on-loss); fi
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
exec "$python" -u deploy/jetson_nano/realtime.py --backend desktop \
  --desktop-device "${TOAD_DESKTOP_DEVICE:-0}" "${source_args[@]}" --threshold "${TOAD_THRESHOLD:-0.5}" --status-interval-s "${TOAD_STATUS_S:-1}" \
  --pan-figure "${TOAD_PAN_FIGURE:-on}" \
  --opencv-threads "${TOAD_OPENCV_THREADS:-3}" \
  --detector-blur-sigma "${TOAD_DETECTOR_BLUR_SIGMA:-0}" \
  --photo-profile calibrations/photo_estimates/photo_12mm.json \
  --photo-mapping center_crop --focal-mm 12 \
  --capture-mode gh5ii_hdmi_1080p60_video_mode_fixed12mm \
  --records "results/desktop-live/gh5-live-${run_stamp}.jsonl" "${gimbal_args[@]}"
