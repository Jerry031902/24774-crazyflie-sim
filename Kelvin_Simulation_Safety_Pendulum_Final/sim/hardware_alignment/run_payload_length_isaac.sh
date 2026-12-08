#!/usr/bin/env bash
# Simulation only. Preserve hardware v5 and all prior recordings.
set -euo pipefail
entry="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd -- "$entry/../.." && pwd)"
cd "$repo"
table="$repo/output/payload_length_final_20261207/CALIBRATION.json"
[[ -f "$table" ]] || { echo 'Complete the MATLAB length campaign first'; exit 1; }
mkdir -p "$repo/build/payload_length_isaac"
output="$(mktemp -d "$repo/build/payload_length_isaac/run-XXXXXX")"
# Orchestrator creates its own directory and refuses to overwrite an existing run.
rmdir "$output"
printf 'PAYLOAD_LENGTH_ISAAC_OUTPUT=%s\n' "$output"
export PYTHONPATH="$repo/build:$repo/sim:$repo${PYTHONPATH:+:$PYTHONPATH}"
export MPLCONFIGDIR=/tmp/crazyflie-matplotlib
/isaac-sim/python.sh -m unittest sim.hardware_alignment.loaded_isaac.test_offline sim.hardware_alignment.test_payload_length_safety -q
/isaac-sim/python.sh -m sim.hardware_alignment.payload_length_isaac_suite --output "$output" --table "$table"
