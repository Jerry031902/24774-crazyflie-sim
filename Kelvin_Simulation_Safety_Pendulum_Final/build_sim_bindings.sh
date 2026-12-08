#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
bash prepare_submission.sh
sim_python="${SIM_PYTHON:-.venv/bin/python}"
swig -python -Isrc/modules/interface -Isrc/hal/interface -Isrc/utils/interface \
 -Isrc/modules/interface/controller -Isrc/platform/interface \
 -Isrc/modules/interface/outlierfilter -Isrc/modules/interface/kalman_core \
 -o build/cffirmware_wrap.c bindings/cffirmware.i
"$sim_python" bindings/setup.py build_ext --inplace
