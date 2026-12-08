#!/usr/bin/env bash
# Simulation only. Stage defaults to three baseline braking runs, not a sweep.
set -euo pipefail
umask 022
alignment_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_dir="$(cd -- "$alignment_dir/../.." && pwd)"
cd "$repository_dir"
stage="${1:-braking-truth}"
reference="${2:-$repository_dir/output/hardware_alignment_20261206/reference/reference.json}"
isaac_python="${ISAAC_PYTHON:-/isaac-sim/python.sh}"
speeds=(0.1 0.3 0.5)
case "$stage" in
  braking-truth) feedback=truth; noise=off;;
  braking-ekf) feedback=ekf; noise=on;;
  braking-ekf-noiseoff) feedback=ekf; noise=off; speeds=(0.3);;
  navigation-truth) feedback=truth; noise=off;;
  navigation-ekf-noiseoff) feedback=ekf; noise=off;;
  navigation-ekf) feedback=ekf; noise=on;;
  *) echo 'Use: bash sim/hardware_alignment/run_isaac.sh [braking-truth|braking-ekf|braking-ekf-noiseoff|navigation-truth|navigation-ekf-noiseoff|navigation-ekf] [reference.json]' >&2; exit 2;;
esac
if [[ ! -f "$reference" ]]; then
  echo "Missing prepared hardware reference: $reference" >&2; exit 2
fi
export PYTHONPATH="$repository_dir/build:$repository_dir/sim:$repository_dir${PYTHONPATH:+:$PYTHONPATH}"
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/crazyflie-matplotlib}"
# No Kit / GPU initialization in this preflight.
"$isaac_python" -m py_compile "$alignment_dir/isaac_case.py" "$alignment_dir/native_v5.py" "$alignment_dir/compare_isaac.py"
"$isaac_python" - <<'PY'
import cffirmware
from actuators import validate_firmware_config
from sim.hardware_alignment.native_v5 import build
validate_firmware_config(cffirmware)
_, manifest=build()
print('NATIVE_V5_SOURCE='+manifest['fingerprint'],flush=True)
PY
mkdir -p build/hardware_alignment_isaac
output="$(mktemp -d "$repository_dir/build/hardware_alignment_isaac/$stage-XXXXXX")"
trap 'chmod -R a+rX "$output"' EXIT
printf 'HARDWARE_ALIGNMENT_OUTPUT=%s\n' "$output"
cp -- "$reference" "$output/hardware_reference.json"
if [[ "$stage" == braking-* ]]; then
  for speed in "${speeds[@]}"; do
    printf 'HARDWARE_ALIGNMENT_START=%s m/s feedback=%s\n' "$speed" "$feedback"
    if ! "$isaac_python" "$alignment_dir/isaac_case.py" --scenario braking --speed "$speed" \
        --feedback "$feedback" --noise "$noise" --output "$output/v$speed" > "$output/v$speed.log" 2>&1; then
      tail -n 35 "$output/v$speed.log"; exit 1
    fi
    "$isaac_python" - "$output/v$speed/result.json" <<'PY'
import json,pathlib,sys
p=pathlib.Path(sys.argv[1])
if not p.is_file():raise SystemExit('Missing result manifest; inspect adjacent case log')
r=json.loads(p.read_text())
if r['status']!='measured' or not r.get('protocol_complete'):raise SystemExit(r.get('error') or 'Incomplete 3 s / 4 s protocol')
print(json.dumps({k:r[k] for k in ('speed_command_m_s','feedback','truth_metrics','estimate_metrics')},indent=2))
PY
  done
  "$isaac_python" "$alignment_dir/compare_isaac.py" "$output" --reference "$reference" --speeds "${speeds[@]}" > "$output/comparison.log" 2>&1
else
  for scenario in empty box; do
    for method in off on; do
      printf 'HARDWARE_ALIGNMENT_START=%s/%s feedback=%s\n' "$scenario" "$method" "$feedback"
      "$isaac_python" "$alignment_dir/isaac_case.py" --scenario "$scenario" --method "$method" --speed .1 \
          --feedback "$feedback" --noise "$noise" --output "$output/$scenario-$method" > "$output/$scenario-$method.log" 2>&1
      "$isaac_python" - "$output/$scenario-$method/result.json" <<'PY'
import json,pathlib,sys
p=pathlib.Path(sys.argv[1])
if not p.is_file():raise SystemExit('Missing result manifest; inspect adjacent case log')
r=json.loads(p.read_text())
if r['status']!='measured':raise SystemExit(r.get('error'))
print(json.dumps({k:r[k] for k in ('scenario','method','arrived','collision','nav_seconds','terminal_phase')},indent=2))
PY
    done
  done
fi
printf 'HARDWARE_ALIGNMENT_COMPLETE=%s\n' "$output"
