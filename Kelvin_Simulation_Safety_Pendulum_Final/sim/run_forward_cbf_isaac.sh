#!/usr/bin/env bash
# At most 9 isolated PID/EKF cases. Simulation only, never connects a radio.
set -euo pipefail
cd /workspace
umask 022
mkdir -p build/forward_cbf_isaac
output="$(mktemp -d /workspace/build/forward_cbf_isaac/run-XXXXXX)"
chmod a+rx "$output"
echo "ISAAC_FORWARD_OUTPUT=$output"
# Exercise serialization with the container's actual Python/NumPy before Kit.
if ! /isaac-sim/python.sh -m unittest discover -s sim/tests -p test_forward_output.py \
  > "$output/output_preflight.log" 2>&1
then
  cat "$output/output_preflight.log"
  echo 'ISAAC_FORWARD_OUTPUT_PREFLIGHT_FAILED; no simulation started'
  exit 1
fi
for scenario in empty wall remove; do
  for method in off rule cbf; do
    if ! /isaac-sim/python.sh sim/forward_safety_experiment.py \
      --backend isaac --scenario "$scenario" --method "$method" --seed 1226 \
      --output "$output/${scenario}_${method}" > "$output/${scenario}_${method}.log" 2>&1
    then
      tail -n 25 "$output/${scenario}_${method}.log"
      echo "ISAAC_FORWARD_RUNTIME_FAILED=$scenario/$method; remaining cases skipped"
      exit 1
    fi
    if ! /isaac-sim/python.sh - "$output" "$scenario" "$method" <<'PY'
import json,pathlib,sys
p=pathlib.Path(sys.argv[1]);scenario,method=sys.argv[2:]
f=p/f'{scenario}_{method}/result.json'
if not f.is_file():
    raise SystemExit(f'Missing result manifest; inspect {p}/{scenario}_{method}.log')
r=json.loads(f.read_text())
if r.get('error') or ((scenario=='empty' or method!='off') and not r['success']):
    raise SystemExit(f'Gate failed: {scenario}/{method}: {r.get("error") or r.get("reasons") or "mission incomplete"}')
print(f'{scenario}/{method}: result recorded; gate passed')
PY
    then
      tail -n 25 "$output/${scenario}_${method}.log"
      echo "ISAAC_FORWARD_GATE_FAILED=$scenario/$method; remaining cases skipped"
      exit 1
    fi
  done
done
echo "ISAAC_FORWARD_COMPLETE=$output"
