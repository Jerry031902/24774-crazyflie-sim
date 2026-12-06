#!/usr/bin/env python3
"""Compare flow-only Crazyflie gate runs using logged snapshots and device time."""

import argparse
from bisect import bisect_left
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import re
from statistics import fmean, median, stdev


NIS_THRESHOLD = 9.0
CLOCK_MODULUS = 1 << 24
MAX_GAP_S = 0.50  # The flight logger's stale limit.
TOF_MAX_MM = 5000  # Flow deck v2 zranger2.c RANGE_OUTLIER_LIMIT.
SHUTTLE = {"shuttle_out", "hold_far", "shuttle_back", "hold_home"}
AIR = SHUTTLE | {"settle", "hover"}
PHASES = {"takeoff": {"takeoff"}, "landing": {"landing"},
          "near ground": {"takeoff", "landing"}, "air": AIR}
PAPER_GROUPS = ("on-paper", "off-paper")
POSE = tuple("stateEstimate." + axis for axis in "xyz")
TILT = ("stateEstimate.roll", "stateEstimate.pitch")
NIS = ("kalman_pred.nisX", "kalman_pred.nisY")
STATES = ("flowGate.stateX", "flowGate.stateY")
REJECTS = ("flowGate.rejX", "flowGate.rejY")
ENTRIES = ("flowGate.entryX", "flowGate.entryY")
COLUMNS = {"pos_vel": POSE, "attitude": (*TILT, "pm.vbat"),
           "flow_motor": ("motion.motion", "motion.squal", "range.zrange"),
           "nis": (*NIS, *STATES, *REJECTS, *ENTRIES)}


@dataclass
class Sample:
    t: float
    phase: str
    data: dict


def read_blocks(folder):
    """The blocks share a 24-bit device clock, but unwrap separately in the logger."""
    blocks = {}
    anchor_ms = None
    for name, columns in COLUMNS.items():
        path = folder / (name + ".csv")
        rows = []
        blocks[name] = rows
        if not path.exists():  # An early abort can precede log startup.
            continue
        with path.open(newline="") as stream:
            reader = csv.DictReader(stream)
            required = {"timestamp_unwrapped_ms", "phase", *columns}
            missing = required.difference(reader.fieldnames or ())
            if missing:
                raise ValueError(f"{path.name} missing columns: {', '.join(sorted(missing))}")
            shift = None
            for record in reader:
                ms = int(record["timestamp_unwrapped_ms"])
                if anchor_ms is None:
                    anchor_ms = ms
                if shift is None:
                    shift = round((anchor_ms - ms) / CLOCK_MODULUS) * CLOCK_MODULUS
                t = (ms + shift - anchor_ms) / 1000
                if rows and t < rows[-1].t:
                    raise ValueError(f"Out-of-order device time in {path.name}")
                values = {key: float(record[key]) for key in columns}
                if any(not math.isfinite(v) and not (k in NIS and math.isnan(v)) for k, v in values.items()):
                    raise ValueError(f"Nonfinite measurement in {path.name} at device time {t:g} s")
                rows.append(Sample(t, record["phase"], values))
    return blocks


class Position:
    def __init__(self, rows, origin):
        self.rows = rows
        self.times = [r.t for r in rows]
        self.origin = origin
        yaw = math.radians(origin["yaw_deg"]) if origin else 0.0
        self.cos, self.sin = math.cos(yaw), math.sin(yaw)

    def at(self, t):
        """Interpolate world XY between device packets; leave gaps unclassified."""
        i = bisect_left(self.times, t)
        if i < len(self.rows) and self.times[i] == t:
            return tuple(self.rows[i].data[key] for key in POSE[:2])
        if i == 0 or i == len(self.rows):
            return None
        a, b = self.rows[i - 1:i + 1]
        if b.t - a.t > MAX_GAP_S:
            return None
        w = (t - a.t) / (b.t - a.t)
        return tuple(a.data[k] + w * (b.data[k] - a.data[k]) for k in POSE[:2])

    def project(self, xy):
        dx, dy = xy[0] - self.origin["x_m"], xy[1] - self.origin["y_m"]
        return dx * self.cos + dy * self.sin, -dx * self.sin + dy * self.cos

    def paper_class(self, row, paper):
        if paper is None or not self.origin or row.phase not in AIR:
            return None
        xy = self.at(row.t)
        if xy is None:
            return None
        forward, _ = self.project(xy)
        return "on-paper" if paper[0] <= forward <= paper[1] else "off-paper"


def gate_intervals(rows):
    """Recover event totals from cumulative counters even if both transitions fall between snapshots."""
    intervals = []
    skipped = 0
    inconsistent = 0
    for prev, cur in zip(rows, rows[1:]):
        dt = cur.t - prev.t
        # These uint32 counters saturate; a decrease signals a new Kalman core epoch.
        if any(cur.data[k] < prev.data[k] or cur.data[k] >= 0xffffffff for k in (*REJECTS, *ENTRIES)):
            skipped += 1
            continue
        changes = []
        for state, rej, entry in zip(STATES, REJECTS, ENTRIES):
            old, new = prev.data[state], cur.data[state]
            forced = int(cur.data[entry] - prev.data[entry])
            rearmed = forced + int(old) - int(new)
            if old not in (0, 1) or new not in (0, 1) or rearmed < 0:
                inconsistent += 1
                break
            changes.append((int(cur.data[rej] - prev.data[rej]), forced, rearmed))
        else:  # Both axes must be consistent to use this interval.
            intervals.append((prev, cur, dt, changes))
    return intervals, skipped, inconsistent


def selection_metrics(flow, nis, intervals, selected, with_squal=False):
    f = [r for r in flow if selected(r)]
    n = [r for r in nis if selected(r)]
    available = [r for r in n if any(math.isfinite(r.data[k]) for k in NIS)]
    result = {
        "valid Flow snapshots (0xB0)": sum(r.data["motion.motion"] == 0xb0 for r in f) if f else None,
        "0x30 fraction": sum(r.data["motion.motion"] == 0x30 for r in f) / len(f) if f else None,
        "NIS outlier snapshots (X or Y > 9)": sum(any(r.data[k] > NIS_THRESHOLD for k in NIS)
                                                   for r in available) if available else None,
    }
    if with_squal:
        quality = [r.data["motion.squal"] for r in f]
        result["mean SQUAL"] = fmean(quality) if quality else None
        result["min SQUAL"] = min(quality, default=None)
    counts = [c for _, cur, _, c in intervals if selected(cur)]
    times = [(prev, dt) for prev, _, dt, _ in intervals if 0 < dt <= MAX_GAP_S and selected(prev)]
    for i, axis in enumerate("XY"):
        result[f"{axis} rejections"] = sum(c[i][0] for c in counts) if counts else None
        if not with_squal:
            result[f"{axis} forced events"] = sum(c[i][1] for c in counts) if counts else None
            result[f"{axis} re-arm events"] = sum(c[i][2] for c in counts) if counts else None
            result[f"{axis} RECOVERY time (s, observed)"] = (
                sum(dt for prev, dt in times if prev.data[STATES[i]] == 1) if times else None)
    return result


def touchdown_time(flow):
    """Ground-contact proxy: return to the takeoff mark's ToF baseline for 100 ms."""
    ground = [r.data["range.zrange"] for r in flow if r.phase == "measure_origin"
              and 0 < r.data["range.zrange"] < 200]
    if not ground:
        return None
    limit = median(ground) + 10  # mm, tolerance on a return to the original floor.
    # A stationary recording or an abort before liftoff cannot establish a touchdown.
    airborne = False
    first = last = None
    for row in flow:
        mm = row.data["range.zrange"]
        if row.phase in (AIR | {"takeoff", "landing"}) and limit < mm < TOF_MAX_MM:
            airborne = True
        if not airborne or row.phase != "landing" or not 0 < mm <= limit:
            first = last = None
            continue
        if first is None or row.t - last > 0.1 + 1e-9:
            first = row.t
        last = row.t
        if row.t - first >= 0.1 - 1e-9:
            return first
    return None


def flight_quality(meta, blocks, pos):
    m = {"logger completed (1/0)": int(meta["status"] == "completed")}
    def values(block, key, phases):
        return [r.data[key] for r in blocks[block] if r.phase in phases]
    for key, axis in zip(POSE, "XYZ"):
        v = values("pos_vel", key, {"hover"})
        m[f"hover {axis} SD (m)"] = stdev(v) if len(v) >= 2 else None
        m[f"hover {axis} range (m)"] = max(v) - min(v) if v else None
    for key, axis in zip(TILT, ("roll", "pitch")):
        for name, phases in (("hover", {"hover"}), ("shuttle", SHUTTLE)):
            v = values("attitude", key, phases)
            m[f"{name} {axis} SD (deg)"] = stdev(v) if len(v) >= 2 else None
        for name in ("takeoff", "landing"):
            m[f"{name} max |{axis}| (deg)"] = max(map(abs, values("attitude", key, {name})), default=None)
    z = values("pos_vel", POSE[2], {"takeoff", "settle"})
    m["takeoff+settle peak Z minus target (m)"] = (
        max(z) - pos.origin["z_m"] - meta["arguments"]["height"] if z and pos.origin else None)
    lateral = [pos.project((r.data[POSE[0]], r.data[POSE[1]]))[1] for r in pos.rows
               if r.phase in SHUTTLE and pos.origin]
    m["shuttle max |lateral| (m)"] = max(map(abs, lateral), default=None)
    landing = next((r for r in pos.rows if r.phase == "landing"), None)
    t = touchdown_time(blocks["flow_motor"])
    end = pos.at(t) if t is not None and landing and t >= landing.t else None
    m["landing XY displacement to ToF touchdown (m)"] = (
        math.hypot(end[0] - landing.data[POSE[0]], end[1] - landing.data[POSE[1]]) if end else None)
    m["minimum battery (V)"] = min((r.data["pm.vbat"] for r in blocks["attitude"]), default=None)
    return m


def pattern_label(meta):
    args = meta["arguments"]
    h = args.get("height", 0)
    if not h:
        return "static"
    if args.get("shuttle"):
        dist, trips = args["shuttle"]
        task = f"shuttle {dist:g} m x {trips} at {args['speed']:g} m/s, final hover {args['duration']:g} s"
    elif args.get("step"):
        task = "step " + ",".join(map(str, args["step"]))
    else:
        task = f"hover {args['duration']:g} s"
    surface = re.search(r"(?:^|\s)surface=(\S+)", args.get("note", ""))
    floor = surface.group(1) if surface else (meta.get("session", {}).get("surface") or "unspecified")
    return f"{task}, height {h:g} m, surface {floor}"


def analyze(folder, paper=None):
    meta = json.loads((folder / "meta.json").read_text())
    args = meta["arguments"]
    if args.get("lighthouse"):
        raise ValueError("Expected a flow-only run; this flight used Lighthouse")
    settings = meta.get("flow_gate", {}).get("parameters")
    if settings is not None:
        mode = settings["flowGate.enable"]["active_readback"]
    elif args.get("flow_gate") is not None:
        mode = None  # Aborted before gate setup or read-back.
    else:
        active = meta.get("parameters_active", {})
        deck = active.get("deck", {})
        if (not args.get("nis") or str(deck.get("bcLighthouse4")) != "0"
                or str(deck.get("bcFlow2")) != "1" or str(active.get("motion", {}).get("disable")) != "0"):
            raise ValueError("Legacy --nis logs need recorded Flow-only deck and fusion settings")
        mode = active.get("flowGate", {}).get("enable")
    mode = int(mode) if mode is not None else None
    if mode not in (0, 2, None):
        raise ValueError(f"Expected mode 0 or 2; recorded {mode}")
    blocks = read_blocks(folder)
    pos = Position(blocks["pos_vel"], meta.get("flight_origin"))
    intervals, skipped, inconsistent = gate_intervals(blocks["nis"])
    metrics = flight_quality(meta, blocks, pos)
    groups = dict(PHASES)
    if not args.get("height"):
        groups["static"] = {"static"}
    for group, phases in groups.items():
        result = selection_metrics(blocks["flow_motor"], blocks["nis"], intervals, lambda r: r.phase in phases)
        metrics.update((group + " / " + k, v) for k, v in result.items())
    if paper is not None:
        for group in PAPER_GROUPS:
            result = selection_metrics(blocks["flow_motor"], blocks["nis"], intervals,
                                       lambda r: pos.paper_class(r, paper) == group, with_squal=True)
            metrics.update((group + " / " + k, v) for k, v in result.items())
        for block in ("flow_motor", "nis"):
            metrics[f"air {block} snapshots with unknown paper position"] = sum(
                row.phase in AIR and pos.paper_class(row, paper) is None for row in blocks[block])
    timestamp = meta.get("start_time_utc")
    threshold = (settings["flowGate.threshold"]["active_readback"] if settings else
                 meta.get("parameters_active", {}).get("flowGate", {}).get("threshold"))
    return dict(name=folder.name, time=datetime.fromisoformat(timestamp.replace("Z", "+00:00")).timestamp()
                if timestamp else math.inf, pattern=pattern_label(meta), mode=mode, status=meta["status"],
                metrics=metrics, nis=blocks["nis"], position=pos, skipped=skipped, inconsistent=inconsistent,
                threshold=float(threshold) if threshold is not None else None)


def repeat_stats(runs, metric):
    values = {mode: [r["metrics"][metric] for r in runs if r["mode"] == mode] for mode in (0, 2)}
    def spread(v):
        return max(v) - min(v) if len(v) >= 2 and None not in v else None
    off, on = values[0], values[2]
    difference = fmean(on) - fmean(off) if off and on and None not in off and None not in on else None
    return spread(off), spread(on), difference


def number(value):
    return "n/a" if value is None else f"{value:.6g}"


def print_tables(runs):
    print("Flow and NIS are logger snapshots, not a sample of every EKF update. Valid = status 0xB0. "
          "An outlier is one logged snapshot with X or Y > 9. Mode 0 still computes NIS.")
    print("Group counts use the later snapshot, RECOVERY duration uses the earlier state. "
          "Positions and paper membership use the drifting flow-only estimate.")
    print("With two repeats per mode, the within-mode spread (max minus min) is the only estimate of "
          "flight-to-flight variation. An on-minus-off difference no larger in magnitude than that "
          "spread cannot be attributed to the gate. Larger differences alone do not establish causation.")
    print("Record operator intervention, growing oscillation and tape-measured landing offset by hand.")
    for pattern in dict.fromkeys(r["pattern"] for r in runs):
        group = [r for r in runs if r["pattern"] == pattern]
        headers = [f"{r['name']} [gate {r['mode'] if r['mode'] is not None else '?'}]" for r in group]
        print(f"\n{pattern}")
        print(" | ".join(["Metric", *headers, "Repeat spread (OFF / ON)", "Mean ON minus OFF"]))
        for metric in group[0]["metrics"]:
            off, on, delta = repeat_stats(group, metric)
            print(" | ".join([metric, *(number(r["metrics"][metric]) for r in group),
                              f"{number(off)} / {number(on)}", number(delta)]))
        for r in group:
            print(f"{r['name']}: logger {r['status']}, skipped reset/saturated intervals {r['skipped']}, "
                  f"inconsistent intervals {r['inconsistent']}")


def save_plot(run, paper, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch

    fig, ax = plt.subplots(figsize=(10, 4.3), constrained_layout=True)
    rows = run["nis"]
    colors = {"takeoff": "#efbd81", "landing": "#d59182", "settle": "#b1d8bc",
              "hover": "#90c9ad", "shuttle_out": "#91b9df", "shuttle_back": "#b4a1ce",
              "hold_far": "#c6b7ae", "hold_home": "#b3c6d6", "static": "#bdc9ba",
              "step_out": "#91b9df", "step_back": "#b4a1ce"}
    def shade(samples, classify, paint):
        start, current, last = None, None, None
        for row in samples:
            label = classify(row)
            gap = last is not None and row.t - last > MAX_GAP_S
            if label != current or gap:
                if current is not None:
                    paint(start, last if gap else row.t, current)
                start, current = row.t, label
            last = row.t
        if current is not None:
            paint(start, last, current)

    used = {}
    def phase_span(start, end, phase):
        color = colors.get(phase, "#dddddd")
        used[phase] = color
        ax.axvspan(start, end, color=color, alpha=0.28, lw=0)
    shade(rows, lambda r: r.phase, phase_span)
    if paper is not None:
        pos = run["position"]
        shade(pos.rows, lambda r: True if pos.paper_class(r, paper) == "on-paper" else None,
              lambda a, b, _: ax.axvspan(a, b, facecolor="none", hatch="///", edgecolor="#757575", lw=0))
    for key, color in zip(NIS, ("#145d86", "#ab512b")):
        times, values = [], []
        for row in rows:
            if times and row.t - times[-1] > MAX_GAP_S:
                times.append(row.t)
                values.append(math.nan)
            times.append(row.t)
            values.append(row.data[key])
        ax.plot(times, values, lw=1, label=key[-4:], color=color)
    ax.axhline(NIS_THRESHOLD, ls="--", lw=1, color="#333333", label="Frozen outlier threshold (9)")
    if run["threshold"] is not None and not math.isclose(run["threshold"], NIS_THRESHOLD):
        ax.axhline(run["threshold"], ls=":", color="#8c5174", label=f"Device threshold ({run['threshold']:g})")
    handles = ax.get_legend_handles_labels()[0] + [Patch(facecolor=c, alpha=0.45, label=p) for p, c in used.items()]
    if paper is not None:
        handles.append(Patch(facecolor="none", edgecolor="#757575", hatch="///", label="Estimated on-paper"))
    ax.legend(handles=handles, ncol=4, fontsize=8, loc="upper left", bbox_to_anchor=(0, -0.19))
    if not rows:
        ax.text(.5, .5, "No NIS packets recorded", ha="center", transform=ax.transAxes)
    ax.set(xlabel="Relative device time (s)", ylabel="Scalar NIS",
           title=f"{run['name']}  |  gate {run['mode'] if run['mode'] is not None else 'unconfirmed'}")
    try:
        fig.savefig(path, dpi=150)
    finally:
        plt.close(fig)


def paper_bounds(value):
    try:
        x0, x1 = map(float, value.split(","))
        if math.isfinite(x0) and math.isfinite(x1) and x0 < x1:
            return x0, x1
    except ValueError:
        pass
    raise argparse.ArgumentTypeError("--paper expects increasing finite X0,X1 in meters")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    parser.add_argument("--paper", type=paper_bounds, metavar="X0,X1", help="Interval along measured takeoff heading (m)")
    parser.add_argument("--out", type=Path, default=Path("gate-plots"), help="Directory for one PNG per flight")
    args = parser.parse_args(argv)
    runs = []
    for folder in args.folders:
        try:
            runs.append(analyze(folder, args.paper))
        except (OSError, ValueError, KeyError, TypeError) as error:
            parser.exit(1, f"{folder}: {error}\n")
    runs.sort(key=lambda r: r["time"])
    print_tables(runs)
    args.out.mkdir(parents=True, exist_ok=True)
    for i, run in enumerate(runs, 1):
        path = args.out / f"{i:02d}_{run['name']}_nis.png"
        save_plot(run, args.paper, path)
        print(f"Plot: {path}")


if __name__ == "__main__":
    main()
