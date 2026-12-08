#!/usr/bin/env bash
# Explicit new simulation-only ON recovery candidate; original v5 stays available.
set -euo pipefail
entry="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$entry/run_popup_isaac.sh" 0.8 0.29 retreat
