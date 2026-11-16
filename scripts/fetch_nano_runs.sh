#!/bin/bash
# Copy the Nano's live-run results (records, motor logs, reports, figures) to this computer.
#   bash scripts/fetch_nano_runs.sh            # into ~/Downloads/gh5_runs (TOAD_RUNS_DIR overrides)
#   bash scripts/fetch_nano_runs.sh DIR        # into DIR
# Figures go to DIR/pngs named by when the run started, Eastern time: YYMMDD_HHMM.png (scripts/name_run_figures.py;
# DIR/pngs/.names.tsv says which run each is, DIR/pngs/.by_run/ keeps the Nano's names). Records, motor logs and
# reports (.jsonl, .json) go to DIR/records under the run's name. Only files not copied before are transferred.
# The Nano's clock resets on boot: runs started by nano_live.sh carry the laptop's time in their name, others are
# converted with the Nano-to-laptop clock offset when they are from the current boot.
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
pngs="$dest/pngs" records="$dest/records"
mkdir -p "$pngs/.by_run" "$records"
# Files an earlier version of this script copied straight into $dest move to the subfolders.
for f in "$dest"/gh5-live-*; do
  [ -f "$f" ] || continue
  case "$f" in *.png) mv -n "$f" "$pngs/.by_run/" ;; *) mv -n "$f" "$records/" ;; esac
done
for f in "$pngs"/gh5-live-*.png; do  # figures copied before 2026-11-16 under the Nano's names
  [ -f "$f" ] && mv -n "$f" "$pngs/.by_run/"
done
count() { find "$pngs/.by_run" "$records" -type f -name 'gh5-live-*' | wc -l; }
before=$(count)
ssh_cmd="ssh -F $config -o BatchMode=yes"
rsync -a -e "$ssh_cmd" --include='gh5-live-*.png' --exclude='*' "$host:toad_desktop/results/" "$pngs/.by_run/"
# the Nano's clock now, its boot time and each record's modification time, to date the figures
$ssh_cmd "$host" 'echo now $(date +%s); echo boot $(awk "/^btime/ {print \$2}" /proc/stat)
  cd ~/toad_desktop/results && stat -c "mtime %n %Y" gh5-live-*.jsonl 2>/dev/null' \
  | python3 "$(dirname "$0")/name_run_figures.py" "$pngs"
rsync -a -e "$ssh_cmd" --include='gh5-live-*.jsonl' --include='gh5-live-*.json' --exclude='*' \
  "$host:toad_desktop/results/" "$records/"
after=$(count)
pngs_abs="$(cd "$pngs" && pwd)" records_abs="$(cd "$records" && pwd)"
echo "Copied $((after - before)) new files: figures in $pngs_abs, records in $records_abs"
# File names and times overlap across boots: the newest run is the last one (by inode) whose header
# carries the hash of the realtime.py deployed now. nano_live.sh passes the run it just made instead.
newest="${TOAD_FETCH_NEWEST:-}"
if [ -z "$newest" ]; then
  newest=$(ssh -F "$config" -o BatchMode=yes "$host" 'cd ~/toad_desktop/results && h=$(sha256sum ../realtime.py | cut -c1-64)
    for f in $(ls -i gh5-live-*.jsonl | grep -v -e motor -e metrics -e commands | sort -n | awk "{print \$2}"); do
      head -1 "$f" | grep -q "$h" && last=$f; done; echo "${last:-}"' 2>/dev/null || true)
fi
if [ -n "$newest" ]; then
  name=$(basename "$newest")
  echo "Newest run: $records_abs/$name"
  figure=$(awk -F '\t' -v f="$name.accel.png" '$1 == f {print $2}' "$pngs_abs/.names.tsv" 2>/dev/null)
  [ -n "$figure" ] && [ -f "$pngs_abs/$figure" ] && echo "  figure:  $pngs_abs/$figure"
  [ -f "$records_abs/$name.metrics.json" ] && echo "  report:  $records_abs/$name.metrics.json"
fi
exit 0
