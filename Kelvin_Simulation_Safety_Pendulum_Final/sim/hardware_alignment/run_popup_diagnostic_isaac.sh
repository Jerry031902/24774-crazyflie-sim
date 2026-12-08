#!/usr/bin/env bash
# One ON-only diagnostic replay. Reuses the saved exposure; no policy change.
set -euo pipefail
umask 022
entry="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_dir="$(cd -- "$entry/../.." && pwd)"
cd "$repository_dir"
reference="${1:-$repository_dir/build/hardware_alignment_popup/run-OY5ZfP}"
isaac_python="${ISAAC_PYTHON:-/isaac-sim/python.sh}"
export PYTHONPATH="$repository_dir/build:$repository_dir/sim:$repository_dir${PYTHONPATH:+:$PYTHONPATH}"
"$isaac_python" -m py_compile "$entry/popup_case.py" "$entry/native_v5.py"
"$isaac_python" - "$reference" <<'PY'
import json,pathlib,sys
root=pathlib.Path(sys.argv[1]);plan=json.loads((root/'off/popup_plan.json').read_text())
result=json.loads((root/'on/result.json').read_text())
if result['status']!='measured':raise SystemExit('Reference ON was not measured')
if plan['protocol']['speed_m_s']!=.8 or plan['protocol']['gap_m']!=.29:
    raise SystemExit('This diagnostic entry expects the saved .8 m/s / .29 m case')
print('Reusing saved OFF world time and box geometry; original PID, navigator and v5 rules retained.')
PY
mkdir -p build/hardware_alignment_popup
output="$(mktemp -d "$repository_dir/build/hardware_alignment_popup/diagnostic-XXXXXX")"
trap 'chmod -R a+rX "$output"' EXIT
printf 'NATIVE_POPUP_DIAGNOSTIC_OUTPUT=%s\n' "$output"
if ! "$isaac_python" "$entry/popup_case.py" --method on --speed .8 --gap .29 \
    --schedule "$reference/off/popup_plan.json" --output "$output/on" > "$output/on.log" 2>&1; then
    tail -n 35 "$output/on.log";exit 1
fi
"$isaac_python" - "$output" "$reference" <<'PY'
import json,pathlib,sys
root,reference=map(pathlib.Path,sys.argv[1:]);r=json.loads((root/'on/result.json').read_text())
if r['status']!='measured':raise SystemExit(r.get('error'))
old=json.loads((reference/'on/result.json').read_text())
summary={k:r[k] for k in ('arrived','collision','terminal_phase','nav_seconds','min_geometric_body_gap_m','final_navigation')}
summary['original_on_pre_popup_prefix_matches']=r['pre_popup_state_motor_sha256']==old['pre_popup_state_motor_sha256']
summary['native_firmware_sources_match']=r['native_v5']['firmware_sha256']==old['native_v5']['firmware_sha256']
summary['scope']='ON-only observational replay, not a new OFF/ON effectiveness pair; original failed pair retained.'
(root/'diagnostic.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
print(json.dumps(summary,indent=2))
PY
printf 'NATIVE_POPUP_DIAGNOSTIC_COMPLETE=%s\n' "$output"
