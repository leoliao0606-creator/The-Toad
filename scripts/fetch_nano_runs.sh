#!/bin/bash
# Copy the Nano's live-run results (records, motor logs, reports, figures) to this computer.
#   bash scripts/fetch_nano_runs.sh            # into ~/Downloads/gh5_runs (TOAD_RUNS_DIR overrides)
#   bash scripts/fetch_nano_runs.sh DIR        # into DIR
# Only files not copied before are transferred. The Nano's clock resets on boot, so the time in a
# file name can be wrong; the newest run is the one this script reports last.
set -euo pipefail
dest="${1:-${TOAD_RUNS_DIR:-$HOME/Downloads/gh5_runs}}"
config="$HOME/.ssh/toad_nano_config"
host=
for candidate in toad-nano toad-nano-cable; do  # IPv4 first, then the direct-cable link-local address
  if ssh -F "$config" -o ConnectTimeout=5 -o BatchMode=yes "$candidate" true 2>/dev/null; then host=$candidate; break; fi
done
if [ -z "$host" ]; then
  echo "The Nano does not answer as toad-nano or toad-nano-cable; check its power and the Ethernet cable." >&2
  exit 1
fi
mkdir -p "$dest"
before=$(ls "$dest" | wc -l)
rsync -a -e "ssh -F $config -o BatchMode=yes" --include='gh5-live-*' --exclude='*' \
  "$host:toad_desktop/results/" "$dest/"
after=$(ls "$dest" | wc -l)
dest_abs="$(cd "$dest" && pwd)"
echo "Copied $((after - before)) new files to $dest_abs"
# File names and times overlap across boots: the newest run is the last one (by inode) whose header
# carries the hash of the realtime.py deployed now. nano_live.sh passes the run it just made instead.
newest="${TOAD_FETCH_NEWEST:-}"
if [ -z "$newest" ]; then
  newest=$(ssh -F "$config" -o BatchMode=yes "$host" 'cd ~/toad_desktop/results && h=$(sha256sum ../realtime.py | cut -c1-64)
    for f in $(ls -i gh5-live-*.jsonl | grep -v -e motor -e metrics | sort -n | awk "{print \$2}"); do
      head -1 "$f" | grep -q "$h" && last=$f; done; echo "${last:-}"' 2>/dev/null || true)
fi
if [ -n "$newest" ]; then
  name=$(basename "$newest")
  echo "Newest run: $dest_abs/$name"
  [ -f "$dest_abs/$name.accel.png" ] && echo "  figure:  $dest_abs/$name.accel.png"
  [ -f "$dest_abs/$name.metrics.json" ] && echo "  report:  $dest_abs/$name.metrics.json"
fi
exit 0
