#!/bin/bash
# Bring the Nano's ~/toad_desktop up to date with this checkout for live tracking,
# then check it with the Nano's own Python 3.6. Only the runtime files listed below
# are compared (SHA-256). Files that differ are backed up on the Nano
# (~/toad_desktop/sync-backups/) and replaced. Models, the nano_desktop package and
# the other calibrations come from scripts/prepare_nano_desktop.py and are not touched.
#
#   bash scripts/sync_nano.sh           # compare, copy changed files, check
#   bash scripts/sync_nano.sh --check   # compare and check only, copy nothing
#
# Connection: host toad-nano in ~/.ssh/toad_nano_config (192.168.120.32); if that does
# not answer, the alias toad-nano-cable there, then the direct-cable IPv6 link-local
# address TOAD_NANO_LINK_LOCAL on TOAD_NANO_IFACE. Nothing here opens the camera or the
# STM32 serial port.
set -euo pipefail
cd "$(dirname "$0")/.."
mode=sync
case "${1:-}" in
  "") ;;
  --check) mode=check ;;
  *) echo "Usage: bash scripts/sync_nano.sh [--check]" >&2; exit 2 ;;
esac

local_paths=() remote_paths=()
add() { local_paths+=("$1"); remote_paths+=("$2"); }
for name in realtime.py gimbal_bridge.py gimbal_link.py pan_metrics.py pipeline_latency.py pan_smoothness.py pan_figure.py gain_sweep.py pan_sim.py pid_calibrate.py pan_smoke_test.py motor_test.py live_preview.py \
            live_preview.html touch_preview.html touch_selection.py native_preview.py replay_preview.py start_gh5_live.sh run_live.sh \
            capture_devices.py latency_probe.py arm_tracking.py \
            flow_roi.py tracking.py vision.py trt_runtime.py gpu_preprocess.py verify_gpu_preprocess.py \
            ball_tracker.py benchmark_ball_tracker.py benchmark_crop_engine.py record_capture.sh botsort_realtime.json bytetrack_realtime.json; do
  add "deploy/jetson_nano/$name" "$name"
done
for path in deploy/jetson_nano/nano_botsort/*.py; do add "$path" "nano_botsort/$(basename "$path")"; done
# gimbal_link.py imports the teammate's driver from the bundle root.
add Stm32H7Driver/stm32h7_driver.py stm32h7_driver.py
add Stm32H7Driver/usb_control.py usb_control.py
for name in gimbal_pointing.py pointing_ik.py motor_profiles.py; do add "Stm32H7Driver/$name" "$name"; done
add calibrations/photo_estimates/photo_12mm.json calibrations/photo_estimates/photo_12mm.json

ssh_opts=(-F "$HOME/.ssh/toad_nano_config" -o ConnectTimeout=5 -o BatchMode=yes)
host=toad-nano
if ssh "${ssh_opts[@]}" toad-nano true 2>/dev/null; then
  echo "Connected to the Nano over IPv4 (192.168.120.32)"
elif ssh "${ssh_opts[@]}" toad-nano-cable true 2>/dev/null; then
  host=toad-nano-cable  # the direct-cable alias in ~/.ssh/toad_nano_config (the laptop's USB Ethernet adapter)
  echo "Connected to the Nano over the direct cable (toad-nano-cable)"
else
  address="${TOAD_NANO_LINK_LOCAL:-fe80::9cad:f84b:6098:305e}" iface="${TOAD_NANO_IFACE:-enp0s31f6}"
  # ssh expands % in HostName, so the zone separator is written %%.
  ssh_opts+=(-o "HostName=$address%%$iface" -o HostKeyAlias=192.168.120.32)
  if ! ssh "${ssh_opts[@]}" toad-nano true; then
    echo "The Nano does not answer on 192.168.120.32 or $address%$iface." >&2
    echo "Check its power and the Ethernet cable, wait about a minute after power-on, then retry." >&2
    exit 1
  fi
  echo "Connected to the Nano over the direct-cable IPv6 link-local address"
fi
nano() { ssh "${ssh_opts[@]}" "$host" "$@"; }

remote_sums=$(nano "cd ~/toad_desktop && sha256sum ${remote_paths[*]} 2>/dev/null" || true)
changed=()
for i in "${!local_paths[@]}"; do
  ours=$(sha256sum "${local_paths[$i]}" | cut -d' ' -f1)
  theirs=$(awk -v f="${remote_paths[$i]}" '$2 == f {print $1}' <<<"$remote_sums")
  if [ "$ours" != "$theirs" ]; then
    changed+=("${remote_paths[$i]}")
    printf '  %-44s %s\n' "${remote_paths[$i]}" "$([ -n "$theirs" ] && echo differs || echo 'missing on the Nano')"
  fi
done
echo "${#changed[@]} of ${#local_paths[@]} runtime files differ from this checkout"

if [ "$mode" = sync ] && [ "${#changed[@]}" -gt 0 ]; then
  stage=$(mktemp -d)
  trap 'rm -rf "$stage"' EXIT
  for i in "${!local_paths[@]}"; do
    for name in "${changed[@]}"; do
      if [ "$name" = "${remote_paths[$i]}" ]; then
        mkdir -p "$stage/$(dirname "$name")"
        cp -p "${local_paths[$i]}" "$stage/$name"
      fi
    done
  done
  backup="sync-backups/before-$(date -u +%Y%m%dT%H%M%SZ).tgz"
  nano "cd ~/toad_desktop && mkdir -p sync-backups && existing=\$(ls -d ${changed[*]} 2>/dev/null || true) &&
        if [ -n \"\$existing\" ]; then tar -czf $backup \$existing && echo \"Backed up the replaced files to ~/toad_desktop/$backup\"; fi"
  # COPYFILE_DISABLE: macOS tar would otherwise add ._name AppleDouble files for extended attributes.
  COPYFILE_DISABLE=1 tar -C "$stage" -cf - "${changed[@]}" | nano "cd ~/toad_desktop && tar -xf -"
  echo "Copied ${#changed[@]} files to ~/toad_desktop"
fi

echo "Checks on the Nano:"
nano 'bash -s' <<'REMOTE'
cd ~/toad_desktop
pass() { echo "  OK    $*"; }
warn() { echo "  WARN  $*"; }
fail() { echo "  FAIL  $*"; failed=1; }
failed=0
err=$(mktemp)
show() { tail -n "$1" "$err" | awk '{print "        " $0}'; }
if python3 -m py_compile realtime.py gimbal_bridge.py gimbal_link.py pan_smoothness.py pan_metrics.py pan_smoke_test.py live_preview.py \
     touch_selection.py native_preview.py replay_preview.py capture_devices.py stm32h7_driver.py usb_control.py \
     arm_tracking.py gimbal_pointing.py pointing_ik.py motor_profiles.py 2>"$err"; then
  pass "$(python3 --version 2>&1) compiles the runtime files"
else fail "py_compile:"; show 5; fi
bash -n start_gh5_live.sh && pass "start_gh5_live.sh syntax" || fail "start_gh5_live.sh syntax"
if bash run_live.sh touch --print >/dev/null 2>"$err"; then pass "run_live.sh touch preset"
else fail "run_live.sh touch --print:"; show 3; fi
if python3 realtime.py --help >/dev/null 2>"$err" </dev/null; then pass "realtime.py --help runs"
else fail "realtime.py --help:"; show 3; fi
if python3 -c 'import gimbal_link, stm32h7_driver, serial' 2>"$err" </dev/null; then
  pass "gimbal_link, STM32 driver and pyserial import"
else fail "imports:"; show 3; fi
id -nG | grep -qw dialout && pass "user $(id -un) is in the dialout group" \
  || fail "user $(id -un) is not in the dialout group (serial port access)"
for model in yolo26s yolo26n; do
  [ -s "models/${model}_640x384.engine" ] && pass "models/${model}_640x384.engine" \
    || warn "models/${model}_640x384.engine missing (needed only for TOAD_MODEL=$model)"
done
[ -s models/yolo26s_448x256.engine ] && pass "models/yolo26s_448x256.engine (touch preset)" \
  || warn "models/yolo26s_448x256.engine missing (touch preset needs the fast-path YOLO26s engine)"
[ -s models/yolo26s_256x256.engine ] && pass "models/yolo26s_256x256.engine (touch tracking)" \
  || warn "models/yolo26s_256x256.engine missing (default touch preset needs the crop engine)"
[ -s calibrations/photo_estimates/photo_12mm.json ] && pass "12 mm photo calibration" \
  || fail "calibrations/photo_estimates/photo_12mm.json missing"
if node=$(python3 capture_devices.py --select-ugreen 2>&1 </dev/null); then pass "UGREEN capture card at $node"
else warn "capture card: $node"; fi
port=$(ls /dev/serial/by-id/ 2>/dev/null | grep -E 'STLINK|STMicro|ST-LINK' || true)
[ -n "$port" ] && pass "STM32 ST-LINK port /dev/serial/by-id/$port" \
  || warn "no STM32 ST-LINK serial port (plug in the Nucleo USB for observe/serial)"
running=$(pgrep -af 'realtime.py|pan_smoke_test.py' || true)
[ -z "$running" ] && pass "no tracking or smoke-test process running" \
  || warn "already running (stop it first; only one program can open the capture card): $running"
# Planner on Python 3.6: replay up to 5000 valid frames of the largest earlier record.
# Lines broken by a power cut (NUL bytes, truncated JSON) are skipped first.
sample=$(mktemp)
record=$(python3 - "$sample" <<'PY'
import glob, json, os, sys
paths = sorted(glob.glob('results/gh5-live-*Z.jsonl'), key=os.path.getsize, reverse=True)
if paths:
    kept = 0
    with open(sys.argv[1], 'w') as out, open(paths[0], errors='replace') as source:
        for line in source:
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if 'capture_monotonic_s' in row:
                out.write(line)
                kept += 1
                if kept == 5000:
                    break
    print(paths[0])
PY
)
if [ -z "$record" ]; then warn "no earlier results/gh5-live-*.jsonl record to replay the planner on"
elif timeout 120 python3 gimbal_bridge.py --replay "$sample" >/dev/null 2>"$err" </dev/null; then
  pass "planner replays $(grep -c '' "$sample") frames of $record"
else fail "planner replay of $record:"; show 3; fi
rm -f "$err" "$sample"
echo "  INFO  free space $(df -h ~ | awk 'NR==2 {print $4}'), clock $(date -u +%Y-%m-%dT%H:%MZ) (resets without network)"
exit $failed
REMOTE
