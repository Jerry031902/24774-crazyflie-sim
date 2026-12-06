"""Replay a logged mission run in the Isaac Sim window at real time, to watch or screen-record it.

  /isaac-sim/python.sh sim/replay_mission.py build/missions/one_box_ekf_closed_loop_seed1.csv

Takes the flight CSV of a run_sim.py --mission run (headless or not); its .summary.json names the
mission. The scene, drone and camera are the ones run_sim.py shows. The window opens paused at the
start: start a screen recorder, then press Play (or pass --play). The drone follows the logged
truth pose (logged every 1 ms) against the wall clock, so the replay is the logged flight at exactly
1x and as smooth as the window can draw. The live simulation is slower than real time: each 1 ms
step takes about 1.2 ms. Pause holds the replay; Stop goes back to the start.
"""

import argparse
import csv
import json
from pathlib import Path
import sys
import time

import numpy as np

SIM_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SIM_DIR))
import run_sim  # noqa: E402  (imports Isaac only once the app has started)
from actuators import MOTOR_POSITIONS_BODY_M  # noqa: E402
from navigation.missions import load_mission  # noqa: E402

POSE_COLUMNS = ("x_m", "y_m", "z_m", "qw", "qx", "qy", "qz")


def load_run(csv_path):
    """Times [s], body poses (x, y, z, qw, qx, qy, qz) and mission phases of a flight CSV."""
    times, poses, phases = [], [], []
    with open(csv_path, newline="") as f:
        for row in csv.DictReader(f):
            times.append(float(row["time_s"]))
            poses.append([float(row[k]) for k in POSE_COLUMNS])
            phases.append(row["phase"])
    if not times:
        raise ValueError(f"{csv_path} has no rows")
    return np.array(times), np.array(poses), phases


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv", type=Path,
                        help="Flight CSV of a run_sim.py --mission run, e.g. build/missions/one_box_ekf_closed_loop_seed1.csv")
    parser.add_argument("--play", action="store_true", help="Start at once instead of waiting for Play")
    args = parser.parse_args()
    summary_path = args.csv.with_suffix(".summary.json")
    if not args.csv.is_file() or not summary_path.is_file():
        parser.error(f"Needs {args.csv} and {summary_path} from a run_sim.py --mission run")
    mission_file = Path(json.loads(summary_path.read_text())["mission_file"])
    mission = load_mission(mission_file if mission_file.is_absolute() else SIM_DIR.parent / mission_file)
    scene = SIM_DIR / "scenes" / mission.scene
    if not scene.is_file():
        parser.error(f"Missing {scene}; build it with /isaac-sim/python.sh sim/build_mission_scene.py")
    times, poses, phases = load_run(args.csv)

    from isaacsim import SimulationApp

    app = SimulationApp(run_sim.GUI_CONFIG)
    import carb
    import omni.timeline
    from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage, open_stage
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, UsdGeom

    # Play drives the replay; nothing is simulated.
    carb.settings.get_settings().set("/app/player/playSimulations", False)
    if not open_stage(str(scene)):
        raise RuntimeError(f"Could not open {scene}")
    stage = get_current_stage()
    root = add_reference_to_stage(str(run_sim.CRAZYFLIE_USD_PATH), run_sim.DRONE_PRIM_PATH)
    body = stage.GetPrimAtPath(run_sim.BODY_PRIM_PATH)
    run_sim._use_single_body(stage, root, body, MOTOR_POSITIONS_BODY_M)  # as the flight saw it
    eye, target = run_sim.mission_camera(mission)
    set_camera_view(eye=list(eye), target=list(target))

    # The log holds the body's world pose; write it as the body's transform under the drone's root.
    cache = UsdGeom.XformCache()
    parent_inverse = cache.GetLocalToWorldTransform(root).GetInverse()
    scale = Gf.Matrix4d().SetScale(Gf.Transform(cache.GetLocalToWorldTransform(body)).GetScale())
    body_transform = UsdGeom.Xformable(body).MakeMatrixXform()

    def show(i):
        x, y, z, qw, qx, qy, qz = poses[i]
        world = scale * Gf.Matrix4d(Gf.Rotation(Gf.Quatd(qw, qx, qy, qz)), Gf.Vec3d(x, y, z))
        body_transform.Set(world * parent_inverse)

    timeline = omni.timeline.get_timeline_interface()
    timeline.set_end_time(1e9)  # never stops on its own: the replay keeps its own clock
    show(0)
    print(f"Replay of {args.csv}: {mission.name}, {times[-1]:.1f} s", flush=True)
    if args.play:
        timeline.play()
    else:
        print("Paused: press Play in the Isaac Sim window to start", flush=True)
    origin = None    # wall-clock time of replay time 0 while playing
    t = 0.0          # replay time [s]
    phase = None
    finished = False
    while app.is_running():
        if timeline.is_playing():
            now = time.perf_counter()
            origin = now - t if origin is None else origin
            t = now - origin
        else:
            origin = None
            if timeline.is_stopped():
                t, finished = 0.0, False
        i = max(0, int(np.searchsorted(times, t, side="right")) - 1)
        show(i)
        if phases[i] != phase:
            phase = phases[i]
            print(f"t={times[i]:6.2f} s  {phase}", flush=True)
        if t >= times[-1] and not finished:
            finished = True
            print(f"Replay finished at {times[-1]:.1f} s; close the window to exit", flush=True)
        app.update()
    app.close()


if __name__ == "__main__":
    main()
