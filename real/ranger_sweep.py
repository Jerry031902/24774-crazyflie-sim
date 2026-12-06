#!/usr/bin/env python3
"""Multi-ranger sweep test: what one sensor reads as a target turns through its view.

The bench test: the drone stands at flight height with the sensor facing a flat
target (e.g. the missions' 23 x 23 in box) at a tape-measured distance, and is
turned slowly by hand, left past the target's edge, then right past the other
edge, and back. Log it with the runner's dry run (motors stay off):

    python real/wedgebug_mission.py real/missions/straight.json --dry-run --dry-seconds 45 \\
        --name sweep_100cm --note "box face 100 cm, centred"

then measure, per run, where the target is detected:

    python3 real/ranger_sweep.py real/data/<time>_wedgebug_sweep_100cm_dry --distance 100cm --width 23in

Several runs (one per distance) can be given together, each with its own
--distance (in the same order). Heading 0 is where the sensor faced the target's
centre: hold it there, still, for the first 2 s (or give --yaw0).

What it reports, per run:
  - the reading straight at the target, against the taped distance (range / bias);
  - the headings at which the target is still detected on each side, against the
    target's own edges (atan of half its width over the distance). How far past
    its edge the sensor still sees it is the sensor's EFFECTIVE half-angle on that
    side: Isaac's model (sim/ranger.py, nearest hit in the cone) has 13.5 deg,
    half the VL53L1X's 27 deg field of view, by construction.
Each reading is paired with the heading --latency (0.1 s) before it was logged.
Left and right turns are measured separately (a reading taken while held still
belongs to the turn before it) and averaged. A sweep that turns smoothly cannot
tell a lag from a sensor that takes up a target late; a STEP test can: turn 5 deg,
hold ~2 s, repeat. A lag is gone after the hold, late take-up stays.

Flight logs work too, over a time window, e.g. a navigator sweep:
    --window 2.0 6.0 --yaw0 0

Writes build/sweep/<run>.png and prints a table. Needs numpy and matplotlib.
"""

import argparse
import csv
import math
from pathlib import Path
import re
import sys
import warnings

import numpy as np

REPO = Path(__file__).resolve().parents[1]
INVALID_MM = 32766          # range.c logs uint16(32.767f * 1000) for no return
RANGER_PERIOD_S = 0.1       # multiranger.c reads the sensors every 100 ms
TURNING_DEG_S = 3.0         # faster than this = turning; slower = held (hand jitter)
CM_PER = {"cm": 1.0, "mm": 0.1, "m": 100.0, "in": 2.54}
TEXT, TEXT2, GRID, TARGET = "#191919", "#666666", "#e6e6e6", "#d9d9d9"
LEFT_TURN, RIGHT_TURN = "#257de0", "#f47230"   # palette slots 1-2: turning left / turning right
ISAAC_HALF_DEG = 13.5


def length_m(text):
    """'100cm', '23in', '1.2m', '0.6' (metres) -> metres."""
    match = re.fullmatch(r"\s*([-+]?\d*\.?\d+)\s*(cm|mm|m|in|\")?\s*", text, re.IGNORECASE)
    if not match:
        raise argparse.ArgumentTypeError(f"not a length: {text!r} (e.g. 100cm, 23in, 1.2m)")
    unit = (match.group(2) or "m").lower().replace('"', "in")
    return float(match.group(1)) * CM_PER[unit] / 100


def table(path):
    with open(path, newline="") as file:
        rows = list(csv.DictReader(file))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def load(run, sensor, window, yaw0, latency):
    """New readings of one sensor [m, inf = no return] and the heading [deg] they were measured at."""
    c, e = table(run / "wb_cmd.csv"), table(run / "estimate.csv")
    t0 = c["timestamp_ms"][0]
    tc, te = (c["timestamp_ms"] - t0) / 1000, (e["timestamp_ms"] - t0) / 1000
    mm = c[f"range.{sensor}"]
    # 10 Hz readings logged at 50 Hz: one row per 100 ms (not "when the value changes": a steady reading,
    # e.g. no return for seconds, is still a reading)
    slot = np.floor(tc / RANGER_PERIOD_S)
    new = np.r_[True, np.diff(slot) != 0]
    yaw = np.degrees(np.unwrap(np.radians(e["stateEstimate.yaw"])))
    if window:
        keep = (tc >= window[0]) & (tc <= window[1])
        new &= keep
    t = tc[new]
    r = np.where(mm[new] >= INVALID_MM, math.inf, mm[new] / 1000)
    heading = np.interp(t - latency, te, yaw)          # the heading the reading was MEASURED at
    if yaw0 is None:                                   # facing the target for the first 2 s
        start = t[0] if len(t) else 0.0
        yaw0 = float(np.median(yaw[(te >= start) & (te <= start + 2.0)]))
    heading = (heading - yaw0 + 180.0) % 360.0 - 180.0  # also across an EKF reset (a flight's takeoff)
    rate = np.gradient(np.interp(t - latency, te, yaw), t) if len(t) > 2 else np.zeros_like(t)
    # Which way it last turned: a step test holds still between turns, and a held reading belongs to the
    # turn that led to it (a target is taken up late when it comes into view, not when held in view).
    direction = np.zeros_like(rate)
    last = 0.0
    for k, v in enumerate(rate):
        if abs(v) > TURNING_DEG_S:
            last = math.copysign(1.0, v)
        direction[k] = last
    return t, heading, r, direction


def measure(heading, r, rate, distance, width, offset, gate):
    """Detection on each side, from left turns and right turns separately."""
    left_edge = math.degrees(math.atan2(offset + width / 2, distance))
    right_edge = math.degrees(math.atan2(offset - width / 2, distance))
    hit = np.isfinite(r) & (np.abs(r - distance) <= gate)
    out = {"left_edge_deg": left_edge, "right_edge_deg": right_edge}
    # Per turning direction, an edge counts only if that pass crossed it: a reading that saw the target and,
    # further out, one that did not. The edge is put halfway between the two (readings are ~1 deg apart on the
    # bench at 10 deg/s, ~6 deg apart in a 60 deg/s navigator sweep).
    for name, turning in (("turning_left", rate > 0), ("turning_right", rate < 0)):
        seen, missed = heading[hit & turning], heading[~hit & turning]
        out[f"{name}_left"] = out[f"{name}_right"] = math.nan
        if len(seen):
            beyond = missed[missed > seen.max()]
            if len(beyond):
                out[f"{name}_left"] = 0.5 * (seen.max() + beyond.min())
            beyond = missed[missed < seen.min()]
            if len(beyond):
                out[f"{name}_right"] = 0.5 * (seen.min() + beyond.max())
    with np.errstate(all="ignore"), warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)   # a side no pass crossed: nan
        out["seen_left_deg"] = float(np.nanmean([out["turning_left_left"], out["turning_right_left"]]))
        out["seen_right_deg"] = float(np.nanmean([out["turning_left_right"], out["turning_right_right"]]))
    out["half_angle_left_deg"] = out["seen_left_deg"] - left_edge
    out["half_angle_right_deg"] = right_edge - out["seen_right_deg"]
    centre = hit & (np.abs(heading - math.degrees(math.atan2(offset, distance))) < 3.0)
    out["centre_reading_m"] = float(np.median(r[centre])) if centre.any() else math.nan
    out["centre_n"] = int(centre.sum())
    out["sweep_deg"] = (float(heading.min()), float(heading.max())) if len(heading) else (math.nan, math.nan)
    return out


def plot(run, heading, r, rate, m, distance, width, sensor, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    style = {"font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": TEXT2, "xtick.color": TEXT2,
             "ytick.color": TEXT2, "axes.titlecolor": TEXT, "axes.titlesize": 10, "axes.titleweight": "bold",
             "axes.titlelocation": "left", "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
             "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
             "figure.facecolor": "#ffffff", "axes.facecolor": "#ffffff"}
    with plt.rc_context(style):
        fig, ax = plt.subplots(figsize=(10, 4.6))
        top = max(4.2, distance * 1.6)
        ax.axvspan(m["right_edge_deg"], m["left_edge_deg"], color=TARGET, zorder=0)
        ax.text(0.5 * (m["left_edge_deg"] + m["right_edge_deg"]), top * 0.97, "target", color=TEXT2,
                ha="center", va="top", fontsize=8)
        for edge, name in ((m["left_edge_deg"], "left edge"), (m["right_edge_deg"], "right edge")):
            for k, ls in ((ISAAC_HALF_DEG, ":"),):
                ax.axvline(edge + (k if edge > 0 else -k), color=TEXT2, lw=0.8, ls=ls)
        ax.text(m["left_edge_deg"] + ISAAC_HALF_DEG + 0.5, top * 0.6, "Isaac model\nsees it to here", color=TEXT2,
                fontsize=7.5, va="center")
        ax.axhline(distance, color=TEXT2, lw=0.8, ls="--")
        ax.text(ax.get_xlim()[0] if False else min(heading.min(), -60) + 1, distance + 0.04,
                f"taped {distance * 100:.0f} cm", color=TEXT2, fontsize=8)
        shown = np.where(np.isfinite(r), r, top * 0.92)
        for mask, color, label in ((rate > 0, LEFT_TURN, "turning left (or held after)"),
                                   (rate < 0, RIGHT_TURN, "turning right (or held after)")):
            seen = mask & np.isfinite(r)
            ax.plot(heading[seen], shown[seen], "o", ms=4, color=color, label=label, zorder=3)
            ax.plot(heading[mask & ~np.isfinite(r)], shown[mask & ~np.isfinite(r)], "|", ms=7, color=color, zorder=3)
        ax.text(min(heading.min(), -60) + 1, top * 0.92 + 0.05, "| = no return", color=TEXT2, fontsize=8)
        for edge in (m["seen_left_deg"], m["seen_right_deg"]):
            if math.isfinite(edge):
                ax.axvline(edge, color=TEXT, lw=1.2)
        ax.set(xlim=(min(heading.min(), -60) - 2, max(heading.max(), 60) + 2), ylim=(0, top),
               xlabel="heading from the target's centre [deg]   (+ = turned left)", ylabel=f"{sensor} reading [m]")
        ax.set_title(f"{run.name}: {sensor} sensor, target {width * 100:.0f} cm wide at {distance * 100:.0f} cm. "
                     f"Seen {m['half_angle_left_deg']:+.1f} deg past its left edge, "
                     f"{m['half_angle_right_deg']:+.1f} deg past its right edge (solid lines)")
        ax.legend(loc="lower right", fontsize=8)
        out_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_png, dpi=130, bbox_inches="tight")
        plt.close(fig)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("runs", nargs="+", type=Path, help="Run folders (dry runs or flights)")
    p.add_argument("--distance", type=length_m, action="append", required=True,
                   help="Taped distance, drone centre to target face, e.g. 100cm or 39in; one per run, in order")
    p.add_argument("--width", type=length_m, default=length_m("23in"), help="Target width (default 23in, the box)")
    p.add_argument("--offset", type=length_m, default=0.0,
                   help="Target centre's offset to the LEFT of the sensor axis at heading 0 (default 0)")
    p.add_argument("--sensor", choices=("front", "left", "back", "right"), default="front")
    p.add_argument("--gate", type=length_m, default=length_m("35cm"),
                   help="A reading counts as the target within this of the taped distance (default 35cm)")
    p.add_argument("--window", nargs=2, type=float, metavar=("T0", "T1"),
                   help="Only these seconds after the log starts (e.g. one navigator sweep in a flight)")
    p.add_argument("--yaw0", type=float, help="Heading [deg] that faces the target centre (default: first 2 s)")
    p.add_argument("--latency", type=float, default=0.1,
                   help="A reading is logged this long after it was measured [s] (default 0.1, the navigator's "
                        "wedgebug.latency; ~1 deg at bench speeds, 6 deg in a 60 deg/s navigator sweep)")
    p.add_argument("--out", type=Path, default=REPO / "build" / "sweep")
    argv = sys.argv[1:] if argv is None else argv
    # '-5cm' would read as an option: a leading space keeps a negative length a value (float() strips it)
    args = p.parse_args([f" {a}" if re.match(r"-[\d.]", a) else a for a in argv])
    if len(args.distance) == 1:
        args.distance *= len(args.runs)
    if len(args.distance) != len(args.runs):
        p.error("give one --distance per run (or one for all)")

    rows = []
    for run, distance in zip(args.runs, args.distance):
        if not (run / "wb_cmd.csv").is_file():
            print(f"skipped {run}: no wb_cmd.csv", file=sys.stderr)
            continue
        t, heading, r, rate = load(run, args.sensor, args.window, args.yaw0, args.latency)
        m = measure(heading, r, rate, distance, args.width, args.offset, args.gate)
        out_png = args.out / f"{run.name}_{args.sensor}.png"
        plot(run, heading, r, rate, m, distance, args.width, args.sensor, out_png)
        rows.append((run.name, distance, m, out_png))
        if m["sweep_deg"][1] - m["sweep_deg"][0] < 2 * (abs(m["left_edge_deg"]) + 15):
            print(f"  note {run.name}: swept only {m['sweep_deg'][0]:+.0f}..{m['sweep_deg'][1]:+.0f} deg; "
                  "turn further past both edges", file=sys.stderr)

    print(f"{'run':44s} {'taped':>6s} {'reads':>6s} {'target edges':>14s} {'seen to':>14s} "
          f"{'past edge L/R':>14s}  (Isaac model: +{ISAAC_HALF_DEG:.1f}/+{ISAAC_HALF_DEG:.1f})")
    for name, distance, m, out_png in rows:
        print(f"{name[:44]:44s} {distance * 100:5.0f}cm {m['centre_reading_m'] * 100:5.0f}cm "
              f"{m['left_edge_deg']:+6.1f}/{m['right_edge_deg']:+6.1f} "
              f"{m['seen_left_deg']:+6.1f}/{m['seen_right_deg']:+6.1f} "
              f"{m['half_angle_left_deg']:+6.1f}/{m['half_angle_right_deg']:+6.1f} deg")
    for _, _, _, out_png in rows:
        print(f"plot: {out_png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
