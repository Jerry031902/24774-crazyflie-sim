#!/usr/bin/env bash
# Host launcher: detached Docker execution survives closing this terminal.
set -euo pipefail
entry="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd -- "$entry/../.." && pwd)"
cd "$repo"
mkdir -p build/loaded_isaac_overnight
if [[ "${1:-start}" == status ]]; then
  name="$(cat build/loaded_isaac_overnight/LATEST)"
  printf 'Output: %s/build/loaded_isaac_overnight/%s\n' "$repo" "$name"
  if [[ -f "build/loaded_isaac_overnight/$name/REPORT_EN.md" ]]; then cat "build/loaded_isaac_overnight/$name/REPORT_EN.md"; elif [[ -f "build/loaded_isaac_overnight/$name/overnight.log" ]]; then tail -n 25 "build/loaded_isaac_overnight/$name/overnight.log"; else echo 'Queued; log not created yet.'; fi
  exit 0
fi
mode="${1:-start}"
[[ "$mode" == start || "$mode" == resume ]] || { echo 'Use start, resume [run-name], or status'; exit 2; }
extra=()
if [[ "$mode" == resume ]]; then
  previous="${2:-$(cat build/loaded_isaac_overnight/LATEST)}"
  [[ "$previous" == run-* && "$previous" != */* ]] || { echo 'Invalid previous run name'; exit 2; }
  [[ -f "build/loaded_isaac_overnight/$previous/COMPLETE" ]] || { echo 'Previous run is not finished; inspect status before resuming'; exit 1; }
  [[ -f "build/loaded_isaac_overnight/$previous/hover_render_check/capture.json" ]] || { echo 'Saved hover capture must be repaired/encoded before resuming'; exit 1; }
  extra=(--reuse-hover "/workspace/build/loaded_isaac_overnight/$previous/hover_render_check")
fi
name="$(date -u +run-%Y%m%dT%H%M%SZ)"
[[ ! -e "build/loaded_isaac_overnight/$name" ]] || { echo 'Run directory already exists; retry in a second'; exit 1; }
mkdir "build/loaded_isaac_overnight/$name"
sudo docker start cf_sim_dev >/dev/null
sudo docker exec -d cf_sim_dev bash /workspace/sim/hardware_alignment/run_loaded_overnight.sh "/workspace/build/loaded_isaac_overnight/$name" "${extra[@]}"
printf '%s\n' "$name" > build/loaded_isaac_overnight/LATEST
if command -v systemd-inhibit >/dev/null && command -v timeout >/dev/null; then
  host_output="$repo/build/loaded_isaac_overnight/$name"
  nohup systemd-inhibit --what=sleep:idle --mode=block --who='Crazyflie simulation' \
    --why='Overnight Isaac payload recording' timeout 8h bash -c \
    'until [[ -f "$1/COMPLETE" || -f "$1/LAUNCH_FAILED" ]]; do sleep 15; done' \
    _ "$host_output" >"$host_output/awake.log" 2>&1 </dev/null &
  printf '%s\n' "$!" > "$host_output/awake.pid"
fi
printf 'STARTED: %s/build/loaded_isaac_overnight/%s\n' "$repo" "$name"
printf 'Tomorrow: bash sim/hardware_alignment/start_loaded_overnight.sh status\n'
printf 'The terminal may close. Keep the computer awake and Docker running.\n'
