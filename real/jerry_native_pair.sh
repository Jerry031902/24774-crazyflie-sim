#!/usr/bin/env bash
# Original Jerry mission owner on the aircraft, no host control loop.
set -euo pipefail
entry=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(cd -- "$entry/.." && pwd)
python="$entry/.venv/bin/python"
uri=${CF_URI:-radio://0/80/2M/E7E7E7E701}
task=${1:-help};rep=${2:-1}
case "$task" in
  build) exec bash "$entry/jerry_native_pair/build_firmware.sh" ;;
  flash)
    [[ -f "$root/build/jerry_native_pair/cf2.bin" ]] || { echo 'Run build first' >&2;exit 1; }
    echo 'FLASH ONLY: remove propellers; close cfclient and other radio clients.'
    exec "$entry/.venv/bin/cfloader" flash "$root/build/jerry_native_pair/cf2.bin" stm32-fw -w "$uri" ;;
  connect) exec "$python" "$entry/jerry_native_pair/check_firmware.py" --uri "$uri" ;;
  dry)
    exec "$python" "$entry/run_jerry_native_pair.py" --uri "$uri" --safety off --name native_dry ;;
  clear)
    echo 'FLIGHT after Enter: clear area, 0.5m goal, height .3m, native Safety ON.'
    exec "$python" "$entry/run_jerry_native_pair.py" --uri "$uri" --safety on --mission clear --name native_clear_on --fly ;;
  off|on|fan-off|fan-on|freeze-on)
    [[ "$rep" =~ ^[1-9][0-9]*$ ]] || { echo 'Repetition must be a positive integer' >&2;exit 2; }
    safety=$task;extra=()
    case "$task" in
      fan-off|fan-on)
        safety=${task#fan-};extra=(--fan-note "${3:-fixed fan setting; operator must record position and speed}") ;;
      freeze-on) safety=on;extra=(--freeze) ;;
    esac
    echo "FLIGHT after Enter: Jerry onboard; Safety=$safety; dSweep=.3m; height=.3m; speed=.1m/s; goal=3m."
    exec "$python" "$entry/run_jerry_native_pair.py" --uri "$uri" --safety "$safety" \
      --name "native_${task//-/_}_r$rep" --fly "${extra[@]}" ;;
  *) echo 'Commands: build; flash; connect; dry; clear; off 1; on 1; fan-off 1 "note"; fan-on 1 "same note"; freeze-on 1'
     [[ "$task" == help ]] || exit 2 ;;
esac
