#!/usr/bin/env bash
# Container entry. No radio access, firmware flashing, or destructive cleanup.
set -euo pipefail
umask 022
entry="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd -- "$entry/../.." && pwd)"
output="${1:?Give an output directory}"
shift
mkdir -p "$output"
exec >"$output/overnight.log" 2>&1
trap 'chmod -R a+rX "$output" 2>/dev/null || true; if [[ ! -f "$output/COMPLETE" ]]; then printf "Launcher failed; inspect overnight.log\n" > "$output/LAUNCH_FAILED"; fi' EXIT
exec 9>"$repo/build/loaded_isaac_overnight/RUN.lock"
flock -n 9 || { echo 'Another loaded overnight job is already active'; exit 1; }
cd "$repo"
export PYTHONPATH="$repo/build:$repo/sim:$repo${PYTHONPATH:+:$PYTHONPATH}"
export MPLCONFIGDIR=/tmp/crazyflie-matplotlib
printf 'LOADED_OVERNIGHT_OUTPUT=%s\n' "$output"
/isaac-sim/python.sh -m py_compile "$entry"/loaded_isaac/*.py
/isaac-sim/python.sh -m unittest sim.hardware_alignment.loaded_isaac.test_offline -q
timeout --signal=TERM --kill-after=30s 8h /isaac-sim/python.sh -m sim.hardware_alignment.loaded_isaac.overnight --output "$output" "$@"
