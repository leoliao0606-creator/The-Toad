#!/bin/bash
# Run the pan motor diagnosis on the Nano (deploy/jetson_nano/motor_test.py) and copy its report here.
#   bash scripts/nano_motor_test.sh                 # board + encoder checks, closed-loop steps of +/-5 deg
#   bash scripts/nano_motor_test.sh --hand          # first turn the camera by hand for 6 s (encoder check)
#   bash scripts/nano_motor_test.sh --spin          # also one full open-loop turn (360 deg): free the cables first
# The report (.json) and figure (.png) go to ~/Downloads/gh5_runs/motor_tests/YYMMDD_HHMM.* (Eastern time).
set -uo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in -h|--help) sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//' >&2; exit 2 ;; esac
config="$HOME/.ssh/toad_nano_config"
host=
for candidate in toad-nano toad-nano-cable; do
  if ssh -F "$config" -o ConnectTimeout=5 -o BatchMode=yes "$candidate" true 2>/dev/null; then host=$candidate; break; fi
done
[ -n "$host" ] || { echo "The Nano does not answer as toad-nano or toad-nano-cable." >&2; exit 1; }
if ssh -F "$config" -o BatchMode=yes "$host" 'ps -eo args | grep -q -E "python3 -u [r]ealtime.py|[p]id_calibrate|[p]an_smoke_test"'; then
  echo "A live run or another motor test is using the board; stop it first." >&2; exit 1
fi
name=$(TZ=America/New_York date +%y%m%d_%H%M)
remote="results/motor-test-$name"
arguments=$(printf '%q ' "$@")
ssh -F "$config" -t -o BatchMode=yes "$host" "cd ~/toad_desktop && python3 -u motor_test.py --report $remote $arguments"
status=$?
out="${TOAD_RUNS_DIR:-$HOME/Downloads/gh5_runs}/motor_tests"
mkdir -p "$out"
for ext in json png; do
  scp -q -F "$config" -o BatchMode=yes "$host:toad_desktop/$remote.$ext" "$out/$name.$ext" 2>/dev/null \
    && echo "Copied $(cd "$out" && pwd)/$name.$ext"
done
exit $status
