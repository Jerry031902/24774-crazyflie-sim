#!/usr/bin/env python3
"""Compare one mission flown on the drone, in Isaac Sim, in MATLAB and in the 2-D sim.

    python3 real/compare_runs.py real/missions/one_box.json        # every run found for it
    python3 real/compare_runs.py real/missions/one_box.json --real real/data/<run> \\
        --isaac build/missions/one_box_ekf_closed_loop_seed1.csv --matlab build/missions/one_box_matlab.csv

    python3 real/compare_runs.py real/missions/one_box.json --only drone,isaac   # Isaac against the drone

Runs are found by default (a category given on the command line is not searched):
  drone      real/data/*_wedgebug_*/ whose meta.json flew this mission with the file's
             height and "nav" settings (--any-settings: every one); dry runs skipped
             (real/wedgebug_mission.py real/missions/<name>.json)
  Isaac Sim  build/missions/<name>_<mode>[_baseline][_safety]_seed<N>.csv
             (sim/run_sim.py --mode ekf_closed_loop --mission real/missions/<name>.json --headless)
  MATLAB     build/missions/<name>_matlab.csv   (run_json_mission('<name>') in matlab-trajectory-sim)
  2-D        build/missions/<name>_2d*.csv      (sim/navigation/sim2d.py --mission ... --csv ...)

Writes build/compare/<name>.png (paths; navigator mode and front range against
time from the start of navigation), build/compare/<name>_summary.csv (one row
per run) and build/compare/<name>_groups.csv (per group: every drone run, every
Isaac seed of one mode, ...: n, how many reached the goal and collided, and
mean / sd / min / max of each measure), and prints both.

Per run: reached the goal; collided (drone: its supervisor reported a tumble or
crash, or an emergency stop; sims: truth inside an obstacle); time to goal;
sweeps; x where it first stopped for an obstacle; widest swing left and right;
path length; end error; closest obstacle clearance (estimate on the drone);
closest side-ranger reading while navigating (a real, measured gap, also on the
drone; it counts anything beside the drone, people included) and closest front
reading.

Positions are what each navigator used: the drone's Flow-deck ESTIMATE (it
drifts, so its "end error" and clearance are only as good as the estimate),
the EKF estimate in Isaac Sim's ekf_closed_loop (truth dotted), and ground
truth in MATLAB and 2-D. Measure where the drone really landed with a tape.
Needs numpy and matplotlib.
"""

import argparse
import csv
import json
import math
from pathlib import Path
import re
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))
from navigation.geometry import Environment, obstacle_distance  # noqa: E402
from navigation.missions import load_mission  # noqa: E402

STATE_NAVIGATE, STATE_ARRIVE = 4, 5      # wedgebug.state on the drone
REASON_SUPERVISOR = 14                   # wedgebug.reason: tumbled / crashed / locked / emergency stop
MODE_NAMES = {0: "-", 1: "GO_TO_GOAL", 2: "AVOID", 3: "DONE"}
MODE_AVOID, MODE_DONE = 2, 3
PHASE_SWEEP = 1
INVALID_MM = 32766  # no return: the driver writes 32767 mm, range.c logs uint16(32.767f * 1000) = 32766
TIMESTAMP_MODULUS = 1 << 24              # cflib log timestamps: 24-bit milliseconds
ISAAC_STRIDE = 20                        # Isaac rows are 1 ms; keep 50 Hz like the others
COLORS = {"isaac": "tab:blue", "matlab": "tab:orange", "2d": "tab:green"}


def read_columns(path, wanted):
    """{column: float array} for the wanted columns the CSV has."""
    with open(path, newline="") as file:
        reader = csv.reader(file)
        header = next(reader)
        index = {name: header.index(name) for name in wanted if name in header}
        rows = [[row[i] for i in index.values()] for row in reader if row]
    data = np.array(rows, dtype=float) if rows else np.zeros((0, len(index)))
    return {name: data[:, k] for k, name in enumerate(index)}


def first_index(mask):
    hits = np.flatnonzero(mask)
    return int(hits[0]) if len(hits) else None


def count_sweeps(phase):
    """Entries into the sweep phase (two back-to-back sweeps count once)."""
    sweeping = np.asarray(phase) == PHASE_SWEEP
    return int(np.count_nonzero(sweeping[1:] & ~sweeping[:-1]) + (1 if len(sweeping) and sweeping[0] else 0))


def run(label, source, file, t, x, y, mode, t_r, front, left, right, sweeps, result="", true_xy=None,
        dashed=False, group=None, collided=None):
    return dict(label=label, source=source, file=str(file), t=np.asarray(t), x=np.asarray(x), y=np.asarray(y),
                mode=np.asarray(mode), t_r=np.asarray(t_r), front=np.asarray(front), left=np.asarray(left),
                right=np.asarray(right), sweeps=sweeps, result=result, true_xy=true_xy, dashed=dashed,
                group=group or label, collided=collided)


def same_settings(meta, mission):
    """Did this drone run fly the mission file's height and nav settings?"""
    flown = meta.get("mission") or {}
    if not math.isclose(float(flown.get("height", 0.5)), float(mission.height or 0.5), abs_tol=1e-6):
        return False
    a, b = flown.get("nav") or {}, mission.nav or {}
    return set(a) == set(b) and all(math.isclose(float(a[k]), float(b[k]), abs_tol=1e-6) for k in a)


def load_drone(folder):
    meta = json.loads((folder / "meta.json").read_text())
    s = read_columns(folder / "wb_state.csv", ["timestamp_ms", "wedgebug.state", "wedgebug.mode",
                                                "wedgebug.x", "wedgebug.y", "wedgebug.sweeps"])
    c = read_columns(folder / "wb_cmd.csv", ["timestamp_ms", "range.front", "range.left", "range.right"])
    state = s.get("wedgebug.state", np.zeros(0))
    i0 = first_index(state == STATE_NAVIGATE)
    if i0 is None:
        print(f"  skipped {folder.name}: it never started navigating ({meta.get('status')})", file=sys.stderr)
        return None
    t0 = s["timestamp_ms"][i0]
    t = ((s["timestamp_ms"] - t0) % TIMESTAMP_MODULUS) / 1000
    flying = (state == STATE_NAVIGATE) | (state == STATE_ARRIVE)
    keep = flying & (np.arange(len(state)) >= i0)
    t_end = t[keep].max()
    tc = ((c["timestamp_ms"] - t0) % TIMESTAMP_MODULUS) / 1000
    window = tc <= t_end
    metres = lambda mm: np.where(mm >= INVALID_MM, math.inf, mm / 1000)  # noqa: E731
    params = meta.get("parameters", {})
    baseline = str(params.get("wedgebug", {}).get("tsRanges", "1")).strip() in ("0", "0.0")
    cruise = params.get("wbnav", {}).get("vCruise")
    group = "drone" + (" baseline" if baseline else "")
    if cruise is not None:
        group += f" v{float(cruise):.2g}"
    height = (meta.get("mission") or {}).get("height")
    if height is not None and not math.isclose(float(height), 0.5):
        group += f" h{float(height):.2g}"
    label = f"drone {folder.name.split('_wedgebug')[0]}" + group[len("drone"):]
    outcome = meta.get("result") or {}
    result = outcome.get("reason_text") or meta.get("status", "")
    # The supervisor's tumble/crash/emergency-stop ending; a double Ctrl+C (motors cut) has no reason code.
    collided = outcome.get("reason") == REASON_SUPERVISOR or result == "emergency stop"
    return run(label, "drone", folder, t[keep], s["wedgebug.x"][keep], s["wedgebug.y"][keep],
               s["wedgebug.mode"][keep], tc[window], metres(c["range.front"][window]),
               metres(c["range.left"][window]), metres(c["range.right"][window]),
               int(s["wedgebug.sweeps"][keep].max()), result, dashed=baseline, group=group, collided=collided)


def load_isaac(path, name):
    d = read_columns(path, ["time_s", "x_m", "y_m", "nav_mode", "nav_phase", "nav_x_m", "nav_y_m",
                            "range_front_m", "range_left_m", "range_right_m"])
    if "nav_mode" not in d:
        print(f"  skipped {path.name}: not a --mission flight log", file=sys.stderr)
        return None
    nav = d["nav_mode"] > 0
    i0 = first_index(nav)
    if i0 is None:
        print(f"  skipped {path.name}: it never started navigating", file=sys.stderr)
        return None
    rows = np.flatnonzero(nav)[::ISAAC_STRIDE]
    t = d["time_s"][rows] - d["time_s"][i0]
    summary_path = path.with_suffix(".summary.json")
    summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    sweeps = summary.get("sweeps", count_sweeps(d["nav_phase"][nav]))
    result = "arrived" if summary.get("arrived") else ("not arrived" if summary else "")
    variant = path.stem[len(name) + 1:]
    group = "Isaac " + re.sub(r"_seed\d+$", "", variant)       # every seed of one mode in one group
    return run(f"Isaac {variant}", "isaac", path, t, d["nav_x_m"][rows], d["nav_y_m"][rows], d["nav_mode"][rows],
               t, d["range_front_m"][rows], d["range_left_m"][rows], d["range_right_m"][rows], sweeps, result,
               true_xy=np.column_stack([d["x_m"][rows], d["y_m"][rows]]), dashed="baseline" in variant,
               group=group, collided=summary.get("collided"))


def load_table(path, source, name):
    """MATLAB run_json_mission.m or sim2d.py --csv: time from the start of navigation."""
    d = read_columns(path, ["t_s", "x_m", "y_m", "nav_mode", "nav_phase", "range_front_m", "range_left_m",
                            "range_right_m"])
    variant = path.stem[len(name) + 1:]
    variant = variant[len(source):].strip("_") if variant.startswith(source) else variant
    label = {"matlab": "MATLAB", "2d": "2-D"}[source] + (f" {variant}" if variant else "")
    return run(label, source, path, d["t_s"], d["x_m"], d["y_m"], d["nav_mode"], d["t_s"], d["range_front_m"],
               d["range_left_m"], d["range_right_m"], count_sweeps(d["nav_phase"]), dashed="baseline" in variant)


def find_runs(mission, args):
    name = mission.name
    found = {"drone": [Path(p) for p in args.real], "isaac": [Path(p) for p in args.isaac],
             "matlab": [Path(p) for p in args.matlab], "2d": [Path(p) for p in args.sim2d]}
    missions_dir = REPO / "build" / "missions"
    if not args.real and not args.no_auto:
        other = 0
        for folder in sorted((REPO / "real" / "data").glob("*_wedgebug_*")):
            meta_path = folder / "meta.json"
            if not meta_path.is_file() or folder.name.endswith("_dry"):
                continue
            meta = json.loads(meta_path.read_text())
            if (meta.get("mission") or {}).get("name") == name and meta.get("status") != "dry_run":
                if args.any_settings or same_settings(meta, mission):
                    found["drone"].append(folder)
                else:
                    other += 1
        if other:
            print(f"  left out {other} drone run(s) flown with another height or nav settings than "
                  f"{args.mission.name} (--any-settings includes them)", file=sys.stderr)
    if not args.isaac and not args.no_auto:
        for path in sorted(missions_dir.glob(f"{name}_*.csv")):
            rest = path.stem[len(name) + 1:]
            if (rest.split("_")[0] in ("firmware", "ekf") and not path.name.endswith(".ranger.csv")
                    and not path.name.endswith(".measurements.csv")):
                found["isaac"].append(path)
    if not args.matlab and not args.no_auto:
        found["matlab"] += sorted(missions_dir.glob(f"{name}_matlab*.csv"))
    if not args.sim2d and not args.no_auto:
        found["2d"] += sorted(missions_dir.glob(f"{name}_2d*.csv"))
    runs = []
    for folder in found["drone"]:
        if not (folder / "wb_state.csv").is_file():  # e.g. no radio: the runner failed before logging
            status = json.loads((folder / "meta.json").read_text()).get("status")
            print(f"  skipped {folder.name}: no telemetry ({status})", file=sys.stderr)
            continue
        runs.append(load_drone(folder))
    for path in found["isaac"]:
        runs.append(load_isaac(path, name))
    for source in ("matlab", "2d"):
        for path in found[source]:
            runs.append(load_table(path, source, name))
    return [r for r in runs if r is not None and (not args.only or r["source"] in args.only)]


def metrics(r, mission, obstacles_env):
    goal = np.asarray(mission.goal)
    i = first_index(r["mode"] == 3)
    end = len(r["t"]) - 1 if i is None else i
    xy = np.column_stack([r["x"], r["y"]])[: end + 1]
    xy = xy[np.all(np.isfinite(xy), axis=1)]
    truth = r["true_xy"][: end + 1] if r["true_xy"] is not None else None
    path_xy = truth if truth is not None else xy
    clearance = float(obstacle_distance(obstacles_env, path_xy).min()) if mission.obstacles and len(path_xy) else math.nan
    window = r["t_r"] <= r["t"][end]
    front = r["front"][window]
    front = front[np.isfinite(front)]
    side = np.concatenate([r["left"][window], r["right"][window]])
    side = side[np.isfinite(side)]
    end_xy = xy[-1] if len(xy) else np.full(2, math.nan)
    first_avoid = first_index(r["mode"][: end + 1] == MODE_AVOID)
    collided = r["collided"]
    if collided is None:   # MATLAB / 2-D: truth inside an obstacle
        collided = bool(clearance < 0) if math.isfinite(clearance) else False
    return {
        "run": r["label"], "group": r["group"], "source": r["source"], "arrived": i is not None,
        "collided": bool(collided),
        "t_goal_s": round(float(r["t"][i]), 2) if i is not None else math.nan,
        "sweeps": r["sweeps"],
        "x_first_avoid_m": round(float(r["x"][first_avoid]), 3) if first_avoid is not None else math.nan,
        "swing_left_m": round(float(max(0.0, xy[:, 1].max())), 3) if len(xy) else math.nan,
        "swing_right_m": round(float(max(0.0, -xy[:, 1].min())), 3) if len(xy) else math.nan,
        "end_x_m": round(float(end_xy[0]), 3), "end_y_m": round(float(end_xy[1]), 3),
        "end_error_m": round(float(np.linalg.norm(end_xy - goal)), 3),
        "path_m": round(float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1))), 2) if len(xy) > 1 else 0.0,
        "min_clearance_m": round(clearance, 3),
        "clearance_from": "truth" if r["source"] in ("matlab", "2d") or truth is not None else "estimate",
        "min_side_m": round(float(side.min()), 3) if len(side) else math.inf,
        "min_front_m": round(float(front.min()), 3) if len(front) else math.inf,
        "result": r["result"], "file": r["file"],
    }


GROUP_MEASURES = ("t_goal_s", "sweeps", "x_first_avoid_m", "swing_left_m", "swing_right_m", "path_m",
                  "end_error_m", "min_clearance_m", "min_side_m", "min_front_m")


def group_rows(rows):
    """Per group: n, reached / collided counts, and mean, sd, min, max of each measure over its runs."""
    out = []
    for group in dict.fromkeys(r["group"] for r in rows):
        members = [r for r in rows if r["group"] == group]
        g = {"group": group, "n": len(members), "reached": sum(r["arrived"] for r in members),
             "collided": sum(r["collided"] for r in members)}
        for k in GROUP_MEASURES:
            v = np.array([r[k] for r in members], dtype=float)
            v = v[np.isfinite(v)]
            g[f"{k}_mean"] = round(float(v.mean()), 3) if len(v) else math.nan
            g[f"{k}_sd"] = round(float(v.std(ddof=1)), 3) if len(v) > 1 else math.nan
            g[f"{k}_min"] = round(float(v.min()), 3) if len(v) else math.nan
            g[f"{k}_max"] = round(float(v.max()), 3) if len(v) else math.nan
        out.append(g)
    return out


def print_table(rows, columns):
    widths = {k: max(len(k), *(len(str(r[k])) for r in rows)) for k in columns}
    print("  ".join(k.ljust(widths[k]) for k in columns))
    for r in rows:
        print("  ".join(str(r[k]).ljust(widths[k]) for k in columns))


def mean_sd(g, k):
    m, s = g[f"{k}_mean"], g[f"{k}_sd"]
    if not math.isfinite(m):
        return "-"
    return f"{m:.2f}" + (f" ± {s:.2f}" if math.isfinite(s) else "")


def plot(mission, runs, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle

    fig = plt.figure(figsize=(15, 7.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1], hspace=0.3, wspace=0.18)
    ax, ax_mode, ax_front = fig.add_subplot(gs[:, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])
    fx0, fx1, fy0, fy1 = mission.fence
    ax.add_patch(Rectangle((fx0, fy0), fx1 - fx0, fy1 - fy0, fill=False, ls="--", color="0.5", label="fence"))
    for poly in mission.environment().obstacles:
        ax.add_patch(Polygon(poly["vertices"], fc="#c8a46a", ec="#6b4f22"))
    ax.plot(*mission.start, "ks", ms=7)
    ax.plot(*mission.goal, "k*", ms=14)
    ax.add_patch(Circle(mission.goal, 0.10, fill=False, ls=":", color="k"))

    greys = plt.get_cmap("Greys")
    drones = [r for r in runs if r["source"] == "drone"]
    for r in runs:
        if r["source"] == "drone":
            k = drones.index(r)
            color = greys(0.95 - 0.5 * k / max(1, len(drones) - 1)) if len(drones) > 1 else "k"
        else:
            color = COLORS[r["source"]]
        ls = "--" if r["dashed"] else "-"
        ax.plot(r["x"], r["y"], ls, color=color, lw=1.8, label=r["label"])
        if r["true_xy"] is not None:
            ax.plot(r["true_xy"][:, 0], r["true_xy"][:, 1], ":", color=color, lw=1)
        ax_mode.step(r["t"], r["mode"], ls, where="post", color=color, lw=1.4)
        front = np.where(np.isfinite(r["front"]), r["front"], np.nan)
        ax_front.plot(r["t_r"], np.minimum(front, 4.0), ls, color=color, lw=1.2)
    ax.set(aspect="equal", xlabel="x [m] (mission frame)", ylabel="y [m]", xlim=(fx0 - 0.3, fx1 + 0.3),
           ylim=(fy0 - 0.3, fy1 + 0.3), title=f"{mission.name}: navigator position (drone: estimate)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="best")
    ax_mode.set(yticks=[0, 1, 2, 3], yticklabels=[MODE_NAMES[k] for k in range(4)],
                title="navigator mode, from the start of navigation")
    ax_mode.grid(alpha=0.3)
    ax_front.set(xlabel="t [s]", ylabel="front range [m]", ylim=(0, 4.1))
    ax_front.grid(alpha=0.3)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=120, bbox_inches="tight")
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mission", type=Path, help="Mission file, e.g. real/missions/one_box.json")
    parser.add_argument("--real", action="append", default=[], metavar="DIR", help="Drone run folder; repeatable")
    parser.add_argument("--isaac", action="append", default=[], metavar="CSV", help="Isaac Sim flight CSV; repeatable")
    parser.add_argument("--matlab", action="append", default=[], metavar="CSV", help="MATLAB CSV; repeatable")
    parser.add_argument("--sim2d", action="append", default=[], metavar="CSV", help="2-D sim CSV; repeatable")
    parser.add_argument("--no-auto", action="store_true", help="Only the runs given; do not search")
    parser.add_argument("--only", type=lambda v: set(v.split(",")), default=set(), metavar="SOURCES",
                        help="Keep only these sources, comma-separated: drone, isaac, matlab, 2d")
    parser.add_argument("--any-settings", action="store_true",
                        help="Also find drone runs flown with another height or nav settings than the file's")
    parser.add_argument("--out", type=Path, default=REPO / "build" / "compare")
    args = parser.parse_args(argv)
    unknown = args.only - {"drone", "isaac", "matlab", "2d"}
    if unknown:
        parser.error(f"--only: unknown source(s) {', '.join(sorted(unknown))}")

    mission = load_mission(args.mission)
    runs = find_runs(mission, args)
    if not runs:
        print(f"No runs found for {mission.name}; see --help for where they are looked for.", file=sys.stderr)
        return 1
    polys = mission.environment().obstacles
    obstacles_env = Environment((-1e3, 1e3), (-1e3, 1e3), polys)  # obstacles only, no room walls
    rows = [metrics(r, mission, obstacles_env) for r in runs]

    args.out.mkdir(parents=True, exist_ok=True)
    out_csv = args.out / f"{mission.name}_summary.csv"
    with out_csv.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    groups = group_rows(rows)
    out_groups = args.out / f"{mission.name}_groups.csv"
    with out_groups.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(groups[0]))
        writer.writeheader()
        writer.writerows(groups)
    out_png = args.out / f"{mission.name}.png"
    plot(mission, runs, out_png)

    print_table(rows, ("run", "arrived", "collided", "t_goal_s", "sweeps", "x_first_avoid_m", "swing_left_m",
                       "swing_right_m", "path_m", "end_error_m", "min_clearance_m", "min_side_m", "min_front_m",
                       "result"))
    print("\nPer group, mean ± sd over its runs:")
    print_table([{"group": g["group"], "n": g["n"], "reached": f"{g['reached']}/{g['n']}",
                  "collided": f"{g['collided']}/{g['n']}",
                  **{k: mean_sd(g, k) for k in ("t_goal_s", "x_first_avoid_m", "swing_left_m", "swing_right_m",
                                                "path_m", "min_clearance_m", "min_side_m")}} for g in groups],
                ("group", "n", "reached", "collided", "t_goal_s", "x_first_avoid_m", "swing_left_m", "swing_right_m",
                 "path_m", "min_clearance_m", "min_side_m"))
    print(f"\nPlot: {out_png}\nSummary: {out_csv}\nGroups: {out_groups}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
