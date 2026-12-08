#!/usr/bin/env bash
# Offline only. Builds isolated host bindings; no docker, USB or radio access.
set -euo pipefail
cd "$(dirname "$0")/.."
.venv/bin/python bindings/setup.py build_ext \
  --build-lib build/cbf_host312 --build-temp build/cbf_host312/temp
PYTHONPATH=build/cbf_host312:build:sim .venv/bin/python sim/cpu_pid_cbf.py --campaign "$@"
