#!/usr/bin/env bash
# Simulation-only candidate transfer. A contrast is tested, never assumed.
set -euo pipefail
umask 022
entry="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_dir="$(cd -- "$entry/../.." && pwd)"
cd "$repository_dir"
isaac_python="${ISAAC_PYTHON:-/isaac-sim/python.sh}"
speed="${1:-0.8}"
gap="${2:-0.29}"
recovery="${3:-none}"
export PYTHONPATH="$repository_dir/build:$repository_dir/sim:$repository_dir${PYTHONPATH:+:$PYTHONPATH}"
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/crazyflie-matplotlib}"
"$isaac_python" -m py_compile "$entry/popup_case.py" "$entry/check_popup_pair.py"
"$isaac_python" - <<'PY'
import cffirmware
from actuators import validate_firmware_config
from sim.hardware_alignment.native_v5 import build
validate_firmware_config(cffirmware)
build()
PY
mkdir -p build/hardware_alignment_popup
output="$(mktemp -d "$repository_dir/build/hardware_alignment_popup/run-XXXXXX")"
trap 'chmod -R a+rX "$output"' EXIT
printf 'NATIVE_POPUP_OUTPUT=%s\n' "$output"
printf 'Simulation exploration: speed=%s m/s; initial body-envelope gap=%s m; no random noise.\n' "$speed" "$gap"
printf 'Recovery profile=%s; OFF retains original Jerry navigation.\n' "$recovery"
for method in off on; do
  schedule=()
  if [[ "$method" == on ]]; then
    if [[ ! -f "$output/off/popup_plan.json" ]]; then
      echo 'OFF did not create a world schedule; inspect off.log' >&2;exit 1
    fi
    schedule=(--schedule "$output/off/popup_plan.json")
  fi
  printf 'NATIVE_POPUP_START=%s\n' "$method"
  if ! "$isaac_python" "$entry/popup_case.py" --method "$method" --speed "$speed" --gap "$gap" --recovery "$recovery" \
      --output "$output/$method" "${schedule[@]}" > "$output/$method.log" 2>&1; then
    tail -n 35 "$output/$method.log";exit 1
  fi
  "$isaac_python" - "$output/$method/result.json" <<'PY'
import json,pathlib,sys
p=pathlib.Path(sys.argv[1])
if not p.is_file():raise SystemExit('Missing result manifest; inspect case log')
r=json.loads(p.read_text())
if r['status']!='measured':raise SystemExit(r.get('error'))
print(json.dumps({k:r[k] for k in ('method','arrived','collision','terminal_phase','nav_seconds',
    'min_geometric_body_gap_m','interventions_before_popup')},indent=2))
PY
done
"$isaac_python" "$entry/check_popup_pair.py" "$output" > "$output/comparison.log" 2>&1
cat "$output/comparison.log"
printf 'NATIVE_POPUP_COMPLETE=%s\n' "$output"
