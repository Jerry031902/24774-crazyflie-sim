#!/usr/bin/env bash
# Fresh closed-loop execution + actual Isaac viewport capture; no aircraft access.
set -euo pipefail
umask 022
entry="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_dir="$(cd -- "$entry/../.." && pwd)"
cd "$repository_dir"
isaac_python="${ISAAC_PYTHON:-/isaac-sim/python.sh}"
export PYTHONPATH="$repository_dir/build:$repository_dir/sim:$repository_dir${PYTHONPATH:+:$PYTHONPATH}"
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/crazyflie-matplotlib}"
ffmpeg="$repository_dir/build/video_tools/ffmpeg"
[[ -x "$ffmpeg" ]] || { echo "Missing encoder: $ffmpeg" >&2;exit 1; }
"$ffmpeg" -version >/dev/null
"$isaac_python" -m py_compile "$entry/popup_case.py" "$entry/viewport_recording.py" "$entry/compose_viewport_pair.py" "$entry/check_offscreen_render.py"
"$isaac_python" - <<'PY'
import cffirmware
from actuators import validate_firmware_config
from sim.hardware_alignment.native_v5 import build
from sim.hardware_alignment.compose_viewport_pair import font
validate_firmware_config(cffirmware);build();font(20);font(20,True)
print('VIEWPORT_FONTS_READY: project-bundled regular and bold fonts',flush=True)
PY
mkdir -p build/hardware_alignment_popup_video
output="$(mktemp -d "$repository_dir/build/hardware_alignment_popup_video/run-XXXXXX")"
trap 'chmod -R a+rX "$output"' EXIT
printf 'ISAAC_POPUP_VIDEO_OUTPUT=%s\n' "$output"
printf 'Fresh OFF/ON, .8m/s, .29m gap; headless Isaac RTX camera capture at 20fps. No desktop window or X authorization required.\n'
printf 'ISAAC_OFFSCREEN_RENDER_CHECK: three frames, no flight; full experiment starts only if this passes.\n'
if ! "$isaac_python" "$entry/check_offscreen_render.py" --output "$output/render_check" 2>&1 \
    | tee "$output/render_check.log" | sed -u -n '/ISAAC_OFFSCREEN_RENDER_READY/p;/Traceback/p;/Error:/p'; then
  tail -n 40 "$output/render_check.log";exit 1
fi
"$isaac_python" - "$output/render_check/render_check.json" <<'PY'
import json,pathlib,sys
r=json.loads(pathlib.Path(sys.argv[1]).read_text())
if r['status']!='passed':raise SystemExit('Offscreen render check failed: '+r.get('error','unknown'))
PY
for method in off on; do
  schedule=()
  [[ "$method" == off ]] || schedule=(--schedule "$output/off/popup_plan.json")
  printf 'ISAAC_POPUP_VIDEO_START=%s\n' "$method"
  if ! "$isaac_python" "$entry/popup_case.py" --method "$method" --speed .8 --gap .29 --recovery retreat \
      --record --record-fps 20 --ffmpeg "$ffmpeg" --output "$output/$method" "${schedule[@]}" 2>&1 \
      | tee "$output/$method.log" | sed -u -n '/VIEWPORT_CAPTURE/p;/NATIVE_POPUP_RESULT/p;/Traceback/p;/Error:/p'; then
    tail -n 40 "$output/$method.log";exit 1
  fi
  "$isaac_python" - "$output/$method" <<'PY'
import json,pathlib,sys
p=pathlib.Path(sys.argv[1]);r=json.loads((p/'result.json').read_text())
if r['status']!='measured':raise SystemExit(r.get('error','Incomplete physics case'))
if r.get('viewport_capture',{}).get('status')!='encoded':raise SystemExit('Viewport capture incomplete; inspect '+str(p/'result.json'))
print(json.dumps({k:r[k] for k in ('method','arrived','collision','nav_seconds')},indent=2))
PY
done
"$isaac_python" "$entry/check_popup_pair.py" "$output" > "$output/comparison.log" 2>&1 || { cat "$output/comparison.log";exit 1; }
"$isaac_python" - "$output" "$repository_dir/build/hardware_alignment_popup/run-adKC9G" <<'PY'
import json,pathlib,sys
new,old=map(pathlib.Path,sys.argv[1:]);checks={}
for m in ('off','on'):
 r=json.loads((new/m/'result.json').read_text());p=old/m/'result.json'
 if p.is_file():
  o=json.loads(p.read_text());checks[m]={
   'original_pre_popup_state_motor_prefix':r['pre_popup_state_motor_sha256']==o['pre_popup_state_motor_sha256'],
   'same_outcome':all(r[k]==o[k] for k in ('arrived','collision','terminal_phase')),
   'same_native_sources':r['native_v5']['firmware_sha256']==o['native_v5']['firmware_sha256'],
   'same_model':r['model']==o['model']}
report=dict(checks=checks,all_available_checks_passed=bool(checks) and all(all(x.values()) for x in checks.values()),
 scope='Old archived baseline retained. A changed prefix/outcome requires review; recording is not assumed to reproduce it.')
(new/'reference_reproduction.json').write_text(json.dumps(report,indent=2)+'\n')
print('REFERENCE_REPRODUCTION='+str(report['all_available_checks_passed']))
print(json.dumps(json.loads((new/'comparison.json').read_text())['outcomes'],indent=2))
PY
"$isaac_python" "$entry/compose_viewport_pair.py" "$output" --ffmpeg "$ffmpeg"
printf 'ISAAC_POPUP_VIDEO_COMPLETE=%s\n' "$output"
