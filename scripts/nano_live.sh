#!/bin/bash
# Run a live test on the Nano from this computer, then copy its results here.
#   bash scripts/nano_live.sh                             # the standard: run_live.sh tuned
#   bash scripts/nano_live.sh tuned-nov14 --print         # any run_live.sh arguments
#   TOAD_TRACK_BETWEEN=1 bash scripts/nano_live.sh tuned  # TOAD_* variables set here are passed on
# Preview: http://127.0.0.1:8879 while it runs. Ctrl+C stops the run (the motor gets ESTOP), and
# the records, motor log, report and acceleration figure are then copied to ~/Downloads/gh5_runs
# (TOAD_RUNS_DIR overrides); the figure is named by the run's start, Eastern time: pngs/YYMMDD_HHMM.png.
set -uo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in -h|--help) sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//' >&2; exit 2 ;; esac
[ $# -ge 1 ] || set -- tuned
config="$HOME/.ssh/toad_nano_config"
host=
for candidate in toad-nano toad-nano-cable; do
  if ssh -F "$config" -o ConnectTimeout=5 -o BatchMode=yes "$candidate" true 2>/dev/null; then host=$candidate; break; fi
done
[ -n "$host" ] || { echo "The Nano does not answer as toad-nano or toad-nano-cable." >&2; exit 1; }
# The Nano's clock resets on every boot: name the run by this computer's clock (UTC), so records and figures carry
# the real start time (fetch_nano_runs.sh names the figures YYMMDD_HHMM in Eastern time from it).
export TOAD_RUN_STAMP="${TOAD_RUN_STAMP:-$(date -u +%Y%m%dT%H%M%SZ)}"
settings=$(env | grep -E '^TOAD_[A-Z0-9_]+=' | grep -v -E '^TOAD_(RUNS_DIR|NANO_)' | while IFS= read -r line; do
  printf '%q ' "$line"; done)
arguments=$(printf '%q ' "$@")
list='ls ~/toad_desktop/results/gh5-live-*.jsonl 2>/dev/null | grep -v -e motor -e metrics -e commands'
before=$(ssh -F "$config" -o BatchMode=yes "$host" "$list" 2>/dev/null)
trap '' INT  # Ctrl+C goes to the run on the Nano; this script continues to copy the results
ssh -F "$config" -t -o BatchMode=yes -L 8879:127.0.0.1:8878 "$host" \
  "cd ~/toad_desktop && env ${settings}bash run_live.sh $arguments"
status=$?
trap - INT
echo
after=$(ssh -F "$config" -o BatchMode=yes "$host" "$list" 2>/dev/null)
new=$(comm -13 <(sort <<<"$before") <(sort <<<"$after") | tail -1)
TOAD_FETCH_NEWEST="${new:-}" bash scripts/fetch_nano_runs.sh
exit $status
