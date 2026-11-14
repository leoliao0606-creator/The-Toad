#!/bin/bash
# Record the capture card's MJPEG stream as it arrives (no decoding, every frame, buffer time stamps).
#
#   bash record_capture.sh SECONDS [OUTPUT.mkv] [auto|/dev/videoX]
#
# For offline studies such as benchmark_ball_tracker.py: move the ball by hand in front of the camera
# (slow, fast, sudden stops, partly hidden by the hand); the motor is not used. Nothing else may use
# the capture card meanwhile. TOAD_CAPTURE_SIZE=1920x1080 records 1080p instead of 720p.
set -euo pipefail
cd "$(dirname "$0")"
if [ "$#" -lt 1 ] || [ "$#" -gt 3 ]; then sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//' >&2; exit 2; fi
seconds="$1"
case "$seconds" in ''|*[!0-9]*) echo "SECONDS must be a whole number" >&2; exit 2 ;; esac
mkdir -p results
output="${2:-results/rig-clip-$(date -u +%Y%m%dT%H%M%SZ).mkv}"
device="${3:-auto}"
size="${TOAD_CAPTURE_SIZE:-1280x720}"
case "$size" in 1280x720|1920x1080) ;; *) echo "TOAD_CAPTURE_SIZE must be 1280x720 or 1920x1080" >&2; exit 2 ;; esac
if [ -e "$output" ]; then echo "$output exists; choose a new name" >&2; exit 2; fi
if [ "$device" = auto ]; then device=$(python3 capture_devices.py --select-ugreen); fi
# Match process names, not command lines: a shell whose command merely mentions these must not count.
busy=$( (pgrep -a -x gst-launch-1.0; pgrep -a -x python3 | grep -E 'realtime\.py|record_capture') || true)
if [ -n "$busy" ]; then echo "The capture card may be in use:" >&2; echo "$busy" | sed 's/^/  /' >&2; exit 1; fi
echo "Recording ${seconds} s of ${size} MJPEG from ${device} to ${output}"
# -e: an interrupt (timeout or Ctrl+C) sends end-of-stream, so the file is finalised.
timeout -s INT "$((seconds + 3))" gst-launch-1.0 -q -e v4l2src device="$device" num-buffers="$((seconds * 60))" \
  ! "image/jpeg,width=${size%x*},height=${size#*x},framerate=60/1" ! queue ! matroskamux ! filesink location="$output" \
  || [ -s "$output" ]
ls -l "$output"
