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
exec python3 -u realtime.py --engine "models/${model}_640x384.engine" \
  --tracker-config "${tracker}_realtime.json" --roi "${flow_args[@]}" --device "${1:-auto}" \
  --fourcc MJPG --size 1920x1080 --fps 60 --threshold 0.5 \
  --opencv-threads "${TOAD_OPENCV_THREADS:-3}" \
  --detector-blur-sigma "${TOAD_DETECTOR_BLUR_SIGMA:-0}" \
  --photo-profile calibrations/photo_estimates/photo_12mm.json \
  --photo-mapping center_crop --focal-mm 12 \
  --capture-mode gh5ii_hdmi_1080p60_video_mode_fixed12mm \
  --records "results/gh5-live-${run_stamp}.jsonl"
