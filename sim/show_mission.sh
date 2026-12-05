#!/usr/bin/env bash
# Replay a logged mission flight in the Isaac Sim window, to watch it or screen-record it. Run on the host.
#
#   sim/show_mission.sh MISSION SEED   # the batch flight build/missions/MISSION_ekf_closed_loop_seedSEED.csv
#   sim/show_mission.sh one_box 1
#   sim/show_mission.sh RUN.csv        # any run_sim.py --mission flight CSV inside the repo
#
# The window opens paused at the start of the flight: frame the view if you like (the wheel
# zooms, the middle button pans, Alt + left button orbits), start your screen recorder, then press
# Play (the triangle on the left toolbar). The replay is the logged flight at exactly 1x, with the
# drone app's whole sequence (preflight on the floor, takeoff, navigate, hold, land); see
# sim/replay_mission.py. Pause holds it, Stop goes back to the start, and the window stays open
# until closed.
set -euo pipefail
usage="usage: $0 MISSION SEED | $0 RUN.csv"
container=${CF_SIM_CONTAINER:-cf_sim_dev}
repo=$(cd "$(dirname "$0")/.." && pwd)
if [[ $# -eq 1 && $1 == *.csv ]]; then
  run=$(realpath -m "$1")
  [[ $run == "$repo"/* ]] || { echo "$1 is not inside $repo, which the container sees as /workspace" >&2; exit 2; }
  run=${run#"$repo"/}
elif [[ $# -eq 2 ]]; then
  run=build/missions/${1}_ekf_closed_loop_seed${2}.csv
else
  echo "$usage" >&2
  exit 2
fi
cd "$repo"
if [[ ! -f $run ]]; then
  echo "No flight log $run. Fly it headless first, e.g." >&2
  echo "  docker exec -w /workspace $container /isaac-sim/python.sh sim/run_sim.py --headless" \
       "--mode ekf_closed_loop --mission real/missions/MISSION.json --seed SEED --csv /workspace/$run" >&2
  exit 1
fi

# The container runs as its own user, which your X server refuses (xhost lets only you in).
# Hand the container a copy of this session's display cookie, readable only by that user.
cookie=$(mktemp)
trap 'rm -f "$cookie"' EXIT
xauth nlist "$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f "$cookie" nmerge -
docker cp "$cookie" "$container:/tmp/.cf_sim.xauth"
docker exec -u root "$container" sh -c \
  "chown \$(id -u isaac-sim):\$(id -g isaac-sim) /tmp/.cf_sim.xauth && chmod 600 /tmp/.cf_sim.xauth"

cat <<'EOF'
The window may stay frozen for up to a minute while Isaac Sim loads (longest on a first launch,
while it compiles shaders). If Ubuntu says it is not responding, click Wait, not Force Quit.
When the terminal prints "Paused: press Play", start your recorder and press Play.
EOF
tty=-i
[[ -t 0 ]] && tty=-it
exec docker exec $tty -e DISPLAY="$DISPLAY" -e XAUTHORITY=/tmp/.cf_sim.xauth -w /workspace "$container" \
  /isaac-sim/python.sh sim/replay_mission.py "$run"
