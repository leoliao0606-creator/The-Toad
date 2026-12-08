#!/bin/bash
# One-word live runs on the Nano:   bash run_live.sh PRESET [auto|/dev/videoX] [--calibrate|--saved-pid] [--print]
#
#   tuned    the standard (since 2026-11-16): low-latency vision (GPU letterbox, tracking between
#            detections, 256x256 crop engine) on the fast path, correction gain 0.45 (chosen for the
#            least shaking and reversals in the 2026-11-16 gain sweeps, docs/gain-sweep-2026-11-16.md),
#            1.5 deg dead zone with gain 0.05, stop cut, rate withheld for 5 updates after a filter
#            restart, hold on loss, threshold 0.35, capture lead detected from the run (85 ms until
#            clear), motor PID 1.0 / 1.0 / 20
#   tuned-nov14  the standard before 2026-11-16: tuned with the plain fast-path vision (CPU letterbox,
#            no tracking between detections) and gain 0.7
#   smooth   tuned with the smooth set-point generator instead of the per-frame ramp: one velocity hump
#            per correction, 170 ms response (live sweep 2026-11-16), Kalman 0.4 deg / 5
#            (docs/smooth-setpoint-2026-11-16.md)
#   fast     the fast path exactly as run before 2026-11-14 (threshold 0.50, no fixes, fixed 85 ms
#            lead, motor PID 1.0 / 1.0 / 20): the baseline for A/B comparisons
#   1080p    the original 1080p chain: 640x384 engine, sequential, BoT-SORT, host timestamps, 130 ms
#   observe  tuned, but the motor stays disabled and only the pan angle is read (calibration)
#   detect   tuned vision with no motor and no serial port (check detection and the status line)
#   touch    live touchscreen object selection and tracking, with no motor or serial port
#   arm      the three-axis Teensy arm (camera looking down) follows the sports ball (arm_tracking.py)
#   arm-touch  select with the camera facing down; the arm enables after target confirmation
#   arm-touch-level  touchscreen arm tracking; rests camera level while waiting or after target loss
#   arm-dry  arm-touch with a simulated arm: no serial port; the preview shows where it would point
#   arm-observe  reads the arm's joints with the motors off: move the camera by hand over a still
#            object; the mapping check says whether the picture's orientation matches the arm model
# nano_live.sh on the laptop runs a preset over SSH and copies the results; with no preset it runs tuned.
#
#   --calibrate   first tune the motor PID with the camera mounted (pid_calibrate.py, about a minute of
#                 steps up to 12 deg), save it to calibrations/pid_axis1.json and run with it
#   --saved-pid   run with the gains saved by the last --calibrate, without moving to calibrate
#   --print       show the settings and the equivalent full command without running anything
# For most settings, a variable you set yourself wins:  TOAD_THRESHOLD=0.5 bash run_live.sh tuned
set -euo pipefail
script="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
cd "$(dirname "$script")"
usage() { sed -n '2,27p' "$script" | sed 's/^# \{0,1\}//' >&2; exit 2; }
preset="${1:-}"
[ -n "$preset" ] || usage
shift
device=auto print=0 pid=preset
for arg in "$@"; do
  case "$arg" in
    --print) print=1 ;;
    --calibrate) pid=calibrate ;;
    --saved-pid) pid=saved ;;
    -*) usage ;;
    *) device="$arg" ;;
  esac
done
pid_file=calibrations/pid_axis1.json
# Motor gains the caller set explicitly are never replaced, not even by a calibration.
user_gains=" $(env | grep -E '^TOAD_MOTOR_(POS_P|VEL_P|VEL_I)=' | cut -d= -f1 | tr '\n' ' ' || true) "

# Set only what the caller did not set already.
default() { if [ -z "${!1+x}" ]; then export "$1=$2"; fi; }
rig() { default TOAD_PAN_SIGN 1; default TOAD_MOTOR_ALLOW_WEAK 1; }
fast_path() {
  default TOAD_MODEL yolo26s; default TOAD_TRACKER bytetrack
  default TOAD_CAPTURE_SIZE 1280x720; default TOAD_ENGINE_SIZE 448x256; default TOAD_PIPELINE 1
  default TOAD_PAN_CAPTURE_TIME driver; default TOAD_PAN_CAPTURE_LEAD_MS 85; default TOAD_PAN_BEARING_SCALE 0.80
  default TOAD_MOTOR_POLL_HZ 50
  default TOAD_PAN_CORRECTION_GAIN 0.7; default TOAD_PAN_CORRECTION_DEADBAND_DEG 1.5; default TOAD_PAN_KALMAN_STOP_SIGMA 3
  # Presets keep the vision chain they were tested with; newer options are opt-in by variable.
  default TOAD_GPU_PREPROCESS 0; default TOAD_TRACK_BETWEEN 0
}
# The standard vision chain since 2026-11-16 (A/B with a hand-moved ball, motor off: frame read to ball
# position 79 -> 7 ms median, 26 -> 50 rows/s, tracker within 2.7 px p90 of each detection). Called before
# fast_path, so these win over its pins; a variable the caller set still wins over both.
low_latency() {
  default TOAD_GPU_PREPROCESS 1; default TOAD_TRACK_BETWEEN 1
  # The crop engine needs the GPU letterbox; without it (TOAD_GPU_PREPROCESS=0) run without crops.
  if [ "$TOAD_GPU_PREPROCESS" = 1 ]; then default TOAD_CROP_ENGINE_SIZE 256x256; fi
}
# The set-point generator (gimbal_bridge.SmoothSetpoint), chosen 2026-11-16 in pan_sim.py (closed-loop scenarios) and
# replays of four Nano runs: commanded moves with one velocity hump 15-30% -> 88-96% (the ball's own velocity:
# 92-100%), commanded acceleration p99 1200-2500 -> 280-350 deg/s^2, about 1-3 deg more rms off-centre.
# Its play band replaces the ramp's dead zone.
smooth_setpoint() {
  default TOAD_PAN_SETPOINT_MODE smooth; default TOAD_PAN_SMOOTH_RESPONSE_MS 170; default TOAD_PAN_SMOOTH_PREDICT 0.7
  default TOAD_PAN_KALMAN_SIGMA_DEG 0.4; default TOAD_PAN_KALMAN_ACCEL 5
}
fixes() {
  default TOAD_PAN_KALMAN_MIN_UPDATES 5; default TOAD_PAN_CORRECTION_DEADBAND_GAIN 0.05
  default TOAD_PAN_RAMP_HOLD_ON_LOSS 1; default TOAD_THRESHOLD 0.35; default TOAD_PAN_LEAD_DETECT on
}
# Motor PID measured with the camera on 2026-11-11. On 2026-11-14 a damped set (velocity P 1.3, I 0.3) did not
# reduce the overshoot after pushes (3.1 vs 3.0 deg) and centred worse (median 1.37 vs 0.42 deg off): the pan
# is friction-dominated (steps stop 0.3-1.3 deg short, never overshoot) and needs the integral. The ringing
# after a push comes from the planner chasing frames taken while the camera snaps back. --calibrate measures.
measured_pid() { default TOAD_MOTOR_VEL_P 1.0; default TOAD_MOTOR_VEL_I 1; default TOAD_MOTOR_POS_P 20; }

use_pid_file() {  # export the gains in $pid_file, except those the caller set
  local values
  values=$(python3 -c 'import json,sys; g=json.load(open(sys.argv[1]))["chosen"]; print(g["vel_p"], g["vel_i"], g["pos_p"])' "$pid_file")
  set -- $values
  [[ "$user_gains" == *" TOAD_MOTOR_VEL_P "* ]] || export TOAD_MOTOR_VEL_P="$1"
  [[ "$user_gains" == *" TOAD_MOTOR_VEL_I "* ]] || export TOAD_MOTOR_VEL_I="$2"
  [[ "$user_gains" == *" TOAD_MOTOR_POS_P "* ]] || export TOAD_MOTOR_POS_P="$3"
}

if [ "$pid" = saved ]; then
  [ -f "$pid_file" ] || { echo "No saved PID calibration in $pid_file; run with --calibrate first" >&2; exit 2; }
  use_pid_file
fi
case "$preset" in
  tuned)   default TOAD_GIMBAL serial; rig; low_latency; default TOAD_PAN_CORRECTION_GAIN 0.45
           fast_path; fixes; measured_pid ;;
  tuned-nov14) default TOAD_GIMBAL serial; rig; fast_path; fixes; measured_pid ;;
  smooth)  default TOAD_GIMBAL serial; rig; low_latency; smooth_setpoint; default TOAD_PAN_CORRECTION_GAIN 0.45
           fast_path; fixes; measured_pid ;;
  fast)    default TOAD_GIMBAL serial; rig; fast_path; measured_pid
           default TOAD_THRESHOLD 0.5; default TOAD_PAN_LEAD_DETECT off
           default TOAD_PAN_KALMAN_MIN_UPDATES 0; default TOAD_PAN_CORRECTION_DEADBAND_GAIN 0
           default TOAD_PAN_RAMP_HOLD_ON_LOSS 0 ;;
  1080p)   default TOAD_GIMBAL serial; rig; measured_pid
           default TOAD_MODEL yolo26s; default TOAD_TRACKER botsort; default TOAD_CAPTURE_SIZE 1920x1080
           default TOAD_ENGINE_SIZE 640x384; default TOAD_PIPELINE 0; default TOAD_PAN_CAPTURE_TIME host
           default TOAD_PAN_CAPTURE_LEAD_MS 130; default TOAD_PAN_BEARING_SCALE 0.84; default TOAD_PAN_CORRECTION_GAIN 0.5
           default TOAD_GPU_PREPROCESS 0; default TOAD_TRACK_BETWEEN 0 ;;
  observe) default TOAD_GIMBAL observe; rig; low_latency; default TOAD_PAN_CORRECTION_GAIN 0.45
           fast_path; fixes; measured_pid ;;
  detect)  default TOAD_GIMBAL off; low_latency; default TOAD_PAN_CORRECTION_GAIN 0.45; fast_path; fixes ;;
  touch)   export TOAD_GIMBAL=off TOAD_TOUCH_SELECT=1 TOAD_FLOW_ROI=0
           low_latency; default TOAD_PAN_CORRECTION_GAIN 0.45; fast_path; fixes ;;
  arm)     export TOAD_GIMBAL=off; default TOAD_ARM serial; low_latency; fast_path; fixes ;;
  arm-touch) export TOAD_GIMBAL=off TOAD_TOUCH_SELECT=1 TOAD_FLOW_ROI=0 TOAD_ARM_WAIT_FOR_TARGET=1
           default TOAD_ARM serial; default TOAD_ARM_NEUTRAL down
           low_latency; fast_path; fixes ;;
  arm-touch-level) export TOAD_GIMBAL=off TOAD_TOUCH_SELECT=1 TOAD_FLOW_ROI=0; default TOAD_ARM serial
           default TOAD_ARM_NEUTRAL level; default TOAD_ARM_IDLE rest; default TOAD_ARM_LOST rest
           default TOAD_ARM_IMAGE_MIRROR 1; default TOAD_ARM_SPEED 0.85; default TOAD_ARM_M3_SPEED 0.25
           low_latency; fast_path; fixes ;;
  arm-dry) export TOAD_GIMBAL=off TOAD_TOUCH_SELECT=1 TOAD_FLOW_ROI=0 TOAD_ARM=dry-run TOAD_ARM_WAIT_FOR_TARGET=1
           default TOAD_ARM_NEUTRAL down
           low_latency; fast_path; fixes ;;
  arm-observe) export TOAD_GIMBAL=off TOAD_ARM=observe; low_latency; fast_path; fixes ;;
  *) echo "Unknown preset '$preset'" >&2; usage ;;
esac
if [ "$pid" = calibrate ] && [ "$TOAD_GIMBAL" != serial ]; then
  echo "--calibrate moves the motor and needs a preset with the motor on (tuned, tuned-nov14, smooth, fast or 1080p)" >&2; exit 2
fi

show() {
  settings=$(env | grep '^TOAD_' | sort)
  echo "Preset $preset:"
  echo "$settings" | sed 's/^/  /'
}
show
if [ "$print" = 1 ]; then
  echo "Equivalent command:"
  echo "  $(echo "$settings" | tr '\n' ' ')bash start_gh5_live.sh $device"
  [ "$pid" = calibrate ] && echo "  (preceded by pid_calibrate.py; its result replaces the motor gains above)"
  exit 0
fi
# The 2 GB Nano cannot run a second TensorRT job, and the capture card and ST-LINK take one user:
# another one makes detector warmup time out ("TensorRT inference did not finish within 10.0 s").
busy=$(ps -eo pid,args | grep -E 'realtime\.py|pid_calibrate|verify_gpu|benchmark_|build_engine|trtexec|replay_preview|evaluate_viewer|run_video\.py' \
       | grep -v -E 'grep|run_live\.sh' || true)
if [ -n "$busy" ] && [ "${TOAD_IGNORE_BUSY:-0}" != 1 ]; then
  echo "Another GPU, camera or motor job is running on this Nano; stop it or wait for it first:" >&2
  echo "$busy" | sed 's/^/  /' >&2
  echo "(TOAD_IGNORE_BUSY=1 starts anyway.)" >&2
  exit 1
fi
if [ "$pid" = calibrate ]; then
  weak=(); [ "${TOAD_MOTOR_ALLOW_WEAK:-0}" = 1 ] && weak=(--allow-weak)
  status=0
  python3 -u pid_calibrate.py --port "${TOAD_GIMBAL_PORT:-auto}" --axis "${TOAD_PAN_AXIS:-1}" \
    --supply-v "${TOAD_MOTOR_SUPPLY_V:-12}" --speed-rad-s "${TOAD_MOTOR_SPEED_RAD_S:-3}" "${weak[@]}" \
    --vel-p "$TOAD_MOTOR_VEL_P" --vel-i "$TOAD_MOTOR_VEL_I" --pos-p "$TOAD_MOTOR_POS_P" --output "$pid_file" || status=$?
  case "$status" in
    0) use_pid_file; echo "Running with the calibrated gains." ;;
    2) echo "Calibration kept the preset gains." ;;
    *) echo "Calibration did not finish; not starting the live run." >&2; exit 1 ;;
  esac
  sleep 1  # the board has just been ESTOPped; give the serial port a moment before the run opens it
  show
fi
exec bash start_gh5_live.sh "$device"
