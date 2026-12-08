#!/usr/bin/env bash
# Run INSIDE the Isaac container. Simulation only; no radio or hardware calls.
set -euo pipefail
cd /workspace
mkdir -p build/unloaded_cbf_isaac
output="$(mktemp -d /workspace/build/unloaded_cbf_isaac/run-XXXXXX)"
echo "ISAAC_UNLOADED_OUTPUT=$output"
for method in supervisor cbf_scalar cbf_vector; do
  /isaac-sim/python.sh sim/run_sim.py \
    --headless --steps 180000 --mode firmware_pid \
    --mission single_obstacle --navigator firmware --nav-speed 0.1 --target-z 0.3 \
    --noise off --ranger on --ranger-noise on --seed 917 \
    --safety on --safety-filter "$method" \
    --safety-motion-coverage on --safety-preserve-plan on \
    --csv "$output/$method.csv" > "$output/$method.log" 2>&1
done
echo "ISAAC_UNLOADED_COMPARISON_COMPLETE=$output"
