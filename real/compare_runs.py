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

Writes build/compare/<name>.png (left: each run's path until it reaches the
goal circle, the navigator's 10 cm "goal reached"; right: a close-up of where
each run landed around the goal, true landing x joined to where its own estimate
said o), build/compare/<name>_detail.png (navigator mode and front range against
time from the start of navigation), build/compare/<name>_summary.csv (one row
per run) and build/compare/<name>_groups.csv (per group: every drone run, every
Isaac seed of one mode, ...: n, how many reached the goal and collided, and
mean / sd / min / max of each measure), and prints both.

Per run: reached the goal; collided (drone: its supervisor reported a tumble or
crash, or an emergency stop; sims: the body edge inside an obstacle); time to goal;
sweeps; x where it first stopped for an obstacle; widest swing left and right;
path length; end error; where it really landed (drone: the tape measurement that
wedgebug_mission.py / record_landing.py save in meta.json; Isaac: the true
touchdown point in its summary) and where its estimate said it landed, both as
distance from the goal; closest obstacle clearance (gap from the body edge, as in
Isaac's summary: centre distance minus the 0.07 m body radius; estimate on the drone);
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
from navigation.params import default_params  # noqa: E402

STATE_NAVIGATE, STATE_ARRIVE = 4, 5      # wedgebug.state on the drone
REASON_SUPERVISOR = 14                   # wedgebug.reason: tumbled / crashed / locked / emergency stop
MODE_NAMES = {0: "-", 1: "GO_TO_GOAL", 2: "AVOID", 3: "DONE"}
MODE_AVOID, MODE_DONE = 2, 3
PHASE_SWEEP = 1
INVALID_MM = 32766  # no return: the driver writes 32767 mm, range.c logs uint16(32.767f * 1000) = 32766
TIMESTAMP_MODULUS = 1 << 24              # cflib log timestamps: 24-bit milliseconds
BODY_RADIUS_M = default_params().radius  # 0.07 m, propellers included
ISAAC_STRIDE = 20                        # Isaac rows are 1 ms; keep 50 Hz like the others
GOAL_TOL_M = default_params().nav.wp_tol  # 0.10 m: the navigator counts the goal reached within this
SOURCE_COLORS = {"drone": "#257de0", "isaac": "#f47230", "2d": "#00b894", "matlab": "#f2a600"}  # palette slots 1-4
REFERENCE_SOURCES = ("2d", "matlab")  # deterministic sims, drawn on top as the expected path
SOURCE_NAMES = {"drone": "Real drone", "isaac": "Isaac Sim", "2d": "2-D sim", "matlab": "MATLAB"}
TEXT, TEXT2, GRID, OBSTACLE = "#191919", "#666666", "#e6e6e6", "#d9d9d9"
STYLE = {"font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": TEXT2, "xtick.color": TEXT2,
         "ytick.color": TEXT2, "axes.titlecolor": TEXT, "axes.titlesize": 10, "axes.titleweight": "bold",
         "axes.titlelocation": "left", "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
         "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "legend.fontsize": 8.5,
         "figure.facecolor": "#ffffff", "axes.facecolor": "#ffffff"}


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
        dashed=False, group=None, collided=None, landed=None):
    """landed: {"xy": true touchdown (x, y) or None, "dist": true distance from the goal when only that is known,
    "est_xy": the estimate's touchdown (x, y) or None, "from": "tape" / "truth"}."""
    return dict(label=label, source=source, file=str(file), t=np.asarray(t), x=np.asarray(x), y=np.asarray(y),
                mode=np.asarray(mode), t_r=np.asarray(t_r), front=np.asarray(front), left=np.asarray(left),
                right=np.asarray(right), sweeps=sweeps, result=result, true_xy=true_xy, dashed=dashed,
                group=group or label, collided=collided, landed=landed or {})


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
    if meta.get("telemetry_stalled"):   # wedgebug_mission.py: the log stream stopped mid-run
        print(f"  skipped {folder.name}: its telemetry stopped during the flight", file=sys.stderr)
        return None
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
    fov = params.get("wbnav", {}).get("rangerFov")
    obstacles = (meta.get("mission") or {}).get("obstacles")
    if obstacles and fov is not None and abs(math.degrees(float(fov)) - 4.0) > 0.5:  # before the measured 4 deg view;
        # without obstacles the navigator never uses its cone, so the label would mean nothing
        group += f" fov{math.degrees(float(fov)):.0f}"
    height = (meta.get("mission") or {}).get("height")
    if height is not None and not math.isclose(float(height), 0.5):
        group += f" h{float(height):.2g}"
    label = f"drone {folder.name.split('_wedgebug')[0]}" + group[len("drone"):]
    outcome = meta.get("result") or {}
    result = outcome.get("reason_text") or meta.get("status", "")
    # The supervisor's tumble/crash/emergency-stop ending; a double Ctrl+C (motors cut) has no reason code.
    collided = outcome.get("reason") == REASON_SUPERVISOR or result == "emergency stop"
    aloft = np.flatnonzero(state >= STATE_NAVIGATE)          # NAVIGATE..LAND: the last is on the floor
    landed = {"est_xy": (s["wedgebug.x"][aloft[-1]], s["wedgebug.y"][aloft[-1]])}
    tape = meta.get("landing_measured")
    if tape:                                                  # real/record_landing.py
        landed["from"] = "tape"
        if tape.get("x_m") is not None:
            landed["xy"] = (tape["x_m"], tape["y_m"])
        else:
            landed["dist"] = tape.get("distance_m")
    return run(label, "drone", folder, t[keep], s["wedgebug.x"][keep], s["wedgebug.y"][keep],
               s["wedgebug.mode"][keep], tc[window], metres(c["range.front"][window]),
               metres(c["range.left"][window]), metres(c["range.right"][window]),
               int(s["wedgebug.sweeps"][keep].max()), result, dashed=baseline, group=group, collided=collided,
               landed=landed)


def load_isaac(path, name):
    d = read_columns(path, ["time_s", "x_m", "y_m", "nav_mode", "nav_phase", "nav_x_m", "nav_y_m",
                            "range_front_m", "range_left_m", "range_right_m", "est_x_m", "est_y_m"])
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
    landed = {}
    if summary.get("landed"):                                   # full sequence: it landed, as the drone
        landed = {"xy": tuple(summary["landed"]["position_m"][:2]), "from": "truth"}
        if "est_x_m" in d:
            landed["est_xy"] = (d["est_x_m"][-1], d["est_y_m"][-1])
    return run(f"Isaac {variant}", "isaac", path, t, d["nav_x_m"][rows], d["nav_y_m"][rows], d["nav_mode"][rows],
               t, d["range_front_m"][rows], d["range_left_m"][rows], d["range_right_m"][rows], sweeps, result,
               true_xy=np.column_stack([d["x_m"][rows], d["y_m"][rows]]), dashed="baseline" in variant,
               group=group, collided=summary.get("collided"), landed=landed)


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
    # body-edge gap, as mission_flight.py's summary: centre distance minus the body radius
    clearance = (float(obstacle_distance(obstacles_env, path_xy).min()) - BODY_RADIUS_M
                 if mission.obstacles and len(path_xy) else math.nan)
    window = r["t_r"] <= r["t"][end]
    front = r["front"][window]
    front = front[np.isfinite(front)]
    side = np.concatenate([r["left"][window], r["right"][window]])
    side = side[np.isfinite(side)]
    end_xy = xy[-1] if len(xy) else np.full(2, math.nan)
    first_avoid = first_index(r["mode"][: end + 1] == MODE_AVOID)
    landed = r["landed"] if i is not None else {}   # no landing error for a run that never reached the goal
    land_dx = land_dy = land_err = land_est = math.nan
    if landed.get("xy") is not None:
        land_dx, land_dy = (float(v) for v in np.asarray(landed["xy"], dtype=float) - goal)
        land_err = math.hypot(land_dx, land_dy)
    elif landed.get("dist") is not None:
        land_err = float(landed["dist"])
    if landed.get("est_xy") is not None:
        land_est = float(np.linalg.norm(np.asarray(landed["est_xy"], dtype=float) - goal))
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
        "landing_error_m": round(land_err, 3), "landing_past_m": round(land_dx, 3), "landing_right_m": round(-land_dy, 3),   # as the close-up
        "landing_from": landed.get("from", ""), "landing_est_error_m": round(land_est, 3),
        "path_m": round(float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1))), 2) if len(xy) > 1 else 0.0,
        "min_clearance_m": round(clearance, 3),
        "clearance_from": "truth" if r["source"] in ("matlab", "2d") or truth is not None else "estimate",
        "min_side_m": round(float(side.min()), 3) if len(side) else math.inf,
        "min_front_m": round(float(front.min()), 3) if len(front) else math.inf,
        "result": r["result"], "file": r["file"],
    }


GROUP_MEASURES = ("t_goal_s", "sweeps", "x_first_avoid_m", "swing_left_m", "swing_right_m", "path_m",
                  "end_error_m", "landing_error_m", "landing_past_m", "landing_right_m", "landing_est_error_m",
                  "min_clearance_m", "min_side_m", "min_front_m")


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


def _landing_cm(xy, goal):
    """(right, past) of the goal in cm: the close-up is drawn as seen from the start, looking toward the goal
    (the mission's +x), so left is on the left (negative) and past the goal is up."""
    if xy is None:
        return None
    past, left = (float(xy[0]) - goal[0]) * 100, (float(xy[1]) - goal[1]) * 100
    return -left, past


def plot(mission, runs, rows, out_png, out_detail):
    """<name>.png: flight paths until the goal is reached, and a close-up of where each run landed.
    <name>_detail.png: navigator mode and front range against time."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import patheffects
    from matplotlib.lines import Line2D
    from matplotlib.patches import Circle, Polygon, Rectangle

    groups = list(dict.fromkeys(r["group"] for r in runs))
    first = {g: next(r for r in runs if r["group"] == g) for g in groups}
    count = {g: sum(r["group"] == g for r in runs) for g in groups}
    sources = [first[g]["source"] for g in groups]
    def reference(g):  # a deterministic sim run: the path the navigator is expected to fly
        return first[g]["source"] in REFERENCE_SOURCES
    def style(g):
        color = SOURCE_COLORS[first[g]["source"]]
        if reference(g):  # one style per sim, however many paths (e.g. one each way round an obstacle)
            return color, "--"
        return color, "--" if first[g]["dashed"] else "-"
    def display(g):
        """The source's plain name, or the full group label when the source has several groups here."""
        source = first[g]["source"]
        return SOURCE_NAMES[source] if reference(g) or sources.count(source) == 1 else g
    def in_text(g):
        name = display(g)
        return name[0].lower() + name[1:] if name == SOURCE_NAMES["drone"] else name
    def runs_label(g):
        if reference(g):
            return f"{display(g)}: expected path"
        return f"{display(g)} ({count[g]} run{'s' if count[g] > 1 else ''})"
    halo = [patheffects.withStroke(linewidth=5, foreground="#ffffff")]  # keeps the reference readable on top
    goal = np.asarray(mission.goal, dtype=float)
    fx0, fx1, fy0, fy1 = mission.fence
    xlim, ylim = (fx0 - 0.3, fx1 + 0.3), (fy0 - 0.3, fy1 + 0.3)

    # Layout in inches. Both panels share their top and bottom edges, so the titles line up; the
    # title block and the legend start at the left panel's edge.
    plot_h = 4.6
    left_w = plot_h * min(max((xlim[1] - xlim[0]) / (ylim[1] - ylim[0]), 0.9), 2.4)
    right_w = plot_h                                        # the landing close-up is square
    m_left, gap, m_right, m_top, m_bottom = 0.9, 1.05, 0.3, 1.3, 1.6
    fig_w, fig_h = m_left + left_w + gap + right_w + m_right, m_top + plot_h + m_bottom

    # Headline numbers, from the per-run rows
    flown = [g for g in groups if not reference(g)]
    def of(g, key):
        return [row for row in rows if row["group"] == g and row.get(key)]
    reached = ", ".join(f"{in_text(g)} {len(of(g, 'arrived'))} of {count[g]}" for g in flown)
    collided = [f"{in_text(g)} {len(of(g, 'collided'))}" for g in flown if of(g, "collided")]
    landing = []
    for g in flown:
        errors = [row["landing_error_m"] * 100 for row in rows
                  if row["group"] == g and math.isfinite(row["landing_error_m"])]
        if errors:
            spread = f" ± {np.std(errors, ddof=1):.0f}" if len(errors) > 1 else ""
            taped = f" ({len(errors)} taped)" if first[g]["source"] == "drone" else ""
            landing.append(f"{in_text(g)} {np.mean(errors):.0f}{spread} cm{taped}")
    names = list(dict.fromkeys(in_text(g) for g in groups))
    title = (f"{mission.name.replace('_', ' ').capitalize()}: "
             + (", ".join(names[:-1]) + " and " + names[-1] if len(names) > 1 else names[0]))
    summary = [f"Reached the goal: {reached}; " + ("collisions: " + ", ".join(collided) if collided
                                                   else "no collisions") + "."]
    if landing:
        summary.append("Landed from the goal: " + ", ".join(landing) + ".")

    out_png.parent.mkdir(parents=True, exist_ok=True)
    with plt.rc_context(STYLE):
        fig = plt.figure(figsize=(fig_w, fig_h))
        ax = fig.add_axes([m_left / fig_w, m_bottom / fig_h, left_w / fig_w, plot_h / fig_h])
        axl = fig.add_axes([(m_left + left_w + gap) / fig_w, m_bottom / fig_h, right_w / fig_w, plot_h / fig_h])
        fig.text(m_left / fig_w, 1 - 0.2 / fig_h, title, fontsize=13, fontweight="bold", color=TEXT,
                 ha="left", va="top")
        fig.text(m_left / fig_w, 1 - 0.55 / fig_h, "\n".join(summary), fontsize=9.5, color=TEXT2,
                 ha="left", va="top", linespacing=1.5)

        # 1. Flight paths, each ending where it reached the goal circle (the navigator's DONE)
        ax.add_patch(Rectangle((fx0, fy0), fx1 - fx0, fy1 - fy0, fill=False, ls="--", lw=1, ec=TEXT2))
        ax.text(fx1 - 0.05, fy1 - 0.07, "fence", color=TEXT2, fontsize=8, ha="right", va="top")
        for poly in mission.environment().obstacles:
            ax.add_patch(Polygon(poly["vertices"], fc=OBSTACLE, ec=TEXT2, lw=0.8, zorder=1))
        ax.plot(*mission.start, "s", color=TEXT, ms=7, zorder=6)
        ax.text(mission.start[0], mission.start[1] - 0.12, "start", color=TEXT2, fontsize=8, ha="center", va="top")
        ax.add_patch(Circle(goal, GOAL_TOL_M, fill=False, ls=":", lw=1.2, ec=TEXT, zorder=6))
        ax.plot(*goal, "*", color=TEXT, ms=12, zorder=7)
        ax.text(goal[0] + GOAL_TOL_M + 0.06, goal[1], "goal", color=TEXT2, fontsize=8, ha="left",
                va="center")                                         # right of it: nothing flies there
        missed = False
        for r in runs:
            color, ls = style(r["group"])
            i = first_index(r["mode"] == MODE_DONE)
            end = len(r["x"]) if i is None else i + 1
            if reference(r["group"]):
                ax.plot(r["x"][:end], r["y"][:end], ls, color=color, lw=2.6, zorder=5, path_effects=halo)
            else:
                ax.plot(r["x"][:end], r["y"][:end], ls, color=color, lw=1.4, alpha=0.8, zorder=3)
            if i is None and end:                       # never reached the goal: where it stopped navigating
                ax.plot(r["x"][end - 1], r["y"][end - 1], "s", mfc="none", mec=color, ms=8, mew=1.5, zorder=4)
                missed = True
        ax.set(xlim=xlim, ylim=ylim, xlabel="x [m], toward the goal",
               ylabel="y [m]   (+ = left of the start heading)")
        ax.set_aspect("equal", adjustable="datalim")    # keeps the panel box, so the two panels stay aligned
        ax.set_title("Flight paths, each navigator's own position estimate")

        # 2. Where they landed, seen from the start: x = really landed, o = its own estimate said
        points, distance_only = [], 0
        arrived = [r for r in runs if first_index(r["mode"] == MODE_DONE) is not None]   # landing = after the goal
        for r in arrived:
            landed = r["landed"]
            for key in ("xy", "est_xy"):
                if landed.get(key) is not None:
                    points.append(_landing_cm(landed[key], goal))
            distance_only += landed.get("xy") is None and landed.get("dist") is not None
        far = max((max(abs(a), abs(b)) for a, b in points), default=0)
        step = 10 if far <= 55 else 20 if far <= 115 else 50
        reach = max(30, step * math.ceil((far + 5) / step))
        for k in sorted({10, *range(step, reach + 1, step)}):
            goal_ring = k == round(GOAL_TOL_M * 100)
            axl.add_patch(Circle((0, 0), k, fill=False, lw=1.2 if goal_ring else 0.8,
                                 ls=":" if goal_ring else "-", ec=TEXT if goal_ring else GRID, zorder=1))
            if k < reach:                                   # the outermost ring meets the axes' edge
                axl.text(0, -k, f"{k} cm", color=TEXT2, fontsize=7.5, ha="center", va="center", zorder=2,
                         bbox=dict(fc="white", ec="none", pad=0.6))  # short side: few landings there
        axl.plot(0, 0, "*", color=TEXT, ms=12, zorder=6)
        any_landing = False
        for r in arrived:
            color, _ = style(r["group"])
            est, true = (_landing_cm(r["landed"].get(k), goal) for k in ("est_xy", "xy"))
            if est is not None and true is not None:   # the estimate's error at landing
                axl.plot([est[0], true[0]], [est[1], true[1]], "-", color=color, lw=0.9, alpha=0.55, zorder=3)
            if est is not None:
                axl.plot(*est, "o", mfc="white", mec=color, ms=7, mew=1.4, zorder=4)
            if true is not None:
                axl.plot(*true, "x", color=color, ms=9, mew=2.2, zorder=5)
            any_landing = any_landing or est is not None or true is not None
        if not any_landing:
            axl.text(0, -reach * 0.6, "no landing positions in these runs", color=TEXT2, ha="center")
        if distance_only:
            axl.text(0.99, 0.01, f"{distance_only} run(s) taped as a distance only: in the mean, not drawn",
                     transform=axl.transAxes, color=TEXT2, fontsize=7.5, ha="right", va="bottom")
        ticks = np.arange(-reach, reach + 1, max(step, 10 if reach <= 40 else 20))
        axl.set(xlim=(-reach, reach), ylim=(-reach, reach), xticks=ticks, yticks=ticks,
                xlabel="← left of the goal   |   right of it → [cm]", ylabel="past the goal [cm]   (− = short of it)")
        axl.set_aspect("equal", adjustable="datalim")
        axl.grid(False)
        axl.annotate("flight\ndirection", xy=(-0.85 * reach, -0.45 * reach), xytext=(-0.85 * reach, -0.9 * reach),
                     color=TEXT2, fontsize=7.5, ha="center", va="bottom",
                     arrowprops=dict(arrowstyle="-|>", color=TEXT2, lw=1))
        axl.set_title("Landing positions, seen from the start")

        # One legend for both panels: colour = source, and one entry per sim however many paths it drew
        handles, labels = [], set()
        for g in groups:
            label = runs_label(g)
            if label not in labels:
                labels.add(label)
                handles.append(Line2D([], [], color=style(g)[0], ls=style(g)[1], lw=2.6 if reference(g) else 2,
                                      label=label))
        handles.append(Line2D([], [], color=TEXT, marker="o", mfc="none", ms=10, ls="",
                              label=f"Goal circle ({GOAL_TOL_M * 100:.0f} cm): the paths end on reaching it"))
        if missed:
            handles.append(Line2D([], [], color=TEXT2, marker="s", mfc="none", ls="", ms=8,
                                  label="Did not reach the goal: where it stopped"))
        if any_landing:
            handles += [Line2D([], [], color=TEXT2, marker="x", mew=2.2, ms=9, ls="",
                               label="Where it landed (drone: tape, Isaac Sim: truth)"),
                        Line2D([], [], color=TEXT2, marker="o", mfc="white", ms=7, ls="-", lw=0.9,
                               label="Where its own estimate said it landed, joined to it")]
        fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(m_left / fig_w, (m_bottom - 0.68) / fig_h),
                   ncol=4 if fig_w >= 15 else 3, handlelength=3.0, columnspacing=2.0, frameon=False)
        fig.savefig(out_png, dpi=150, bbox_inches="tight", pad_inches=0.2)
        plt.close(fig)

        # Detail: navigator mode and front range against time from the start of navigation
        fig, (ax_mode, ax_front) = plt.subplots(2, 1, figsize=(11, 6.8), sharex=True)
        for r in runs:
            color, ls = style(r["group"])
            ax_mode.step(r["t"], r["mode"], ls, where="post", color=color, lw=1.3, alpha=0.8)
            front = np.where(np.isfinite(r["front"]), r["front"], np.nan)
            ax_front.plot(r["t_r"], np.minimum(front, 4.0), ls, color=color, lw=1.1, alpha=0.8)
        ax_mode.set(yticks=[0, 1, 2, 3], yticklabels=[MODE_NAMES[k] for k in range(4)])
        ax_mode.set_title(f"{mission.name}: navigator mode, from the start of navigation")
        ax_front.set(xlabel="time from the start of navigation [s]", ylabel="front range [m]", ylim=(0, 4.1))
        ax_front.set_title("Front range (no return drawn at 4 m)")
        ax_mode.legend(handles=[Line2D([], [], color=style(g)[0], ls=style(g)[1], lw=2, label=label)
                                for label, g in {runs_label(g): g for g in groups}.items()], loc="center right")
        fig.tight_layout()
        fig.savefig(out_detail, dpi=120, bbox_inches="tight")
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
    out_png, out_detail = args.out / f"{mission.name}.png", args.out / f"{mission.name}_detail.png"
    plot(mission, runs, rows, out_png, out_detail)

    print_table(rows, ("run", "arrived", "collided", "t_goal_s", "sweeps", "x_first_avoid_m", "swing_left_m",
                       "swing_right_m", "path_m", "landing_error_m", "landing_from", "landing_est_error_m",
                       "min_clearance_m", "min_side_m", "min_front_m", "result"))
    print("\nPer group, mean ± sd over its runs:")
    print_table([{"group": g["group"], "n": g["n"], "reached": f"{g['reached']}/{g['n']}",
                  "collided": f"{g['collided']}/{g['n']}",
                  **{k: mean_sd(g, k) for k in ("t_goal_s", "x_first_avoid_m", "swing_left_m", "swing_right_m",
                                                "path_m", "landing_error_m", "landing_est_error_m",
                                                "min_clearance_m", "min_side_m")}} for g in groups],
                ("group", "n", "reached", "collided", "t_goal_s", "x_first_avoid_m", "swing_left_m", "swing_right_m",
                 "path_m", "landing_error_m", "landing_est_error_m", "min_clearance_m", "min_side_m"))
    print(f"\nPlot: {out_png}\nDetail: {out_detail}\nSummary: {out_csv}\nGroups: {out_groups}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
