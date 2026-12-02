#!/usr/bin/env python3
"""Compare real Crazyflie position steps along the measured takeoff heading."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


# Stage B1 truth, +0.5 m outgoing step, per-axis horizontal limit of 10 deg.
# Values are overshoot (%), settling (s), and peak single-axis command (deg).
ISAAC = {"pid": (11.58, 2.521, 10.00), "lqr": (8.09, 2.539, 7.32)}
MATLAB_LQR = (1.3, 2.3)
MAX_GAP_S = 0.50  # same as the flight logger's stale timeout


def load_rows(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    if not rows:
        raise ValueError(f"{path.name} contains no samples")
    return rows


def series(rows, columns):
    values = np.array([[float(r[k]) for k in ("host_elapsed_s", *columns)] for r in rows])
    if not np.isfinite(values).all() or np.any(np.diff(values[:, 0]) < 0):
        raise ValueError("Nonfinite or out-of-order telemetry")
    # A host may receive a burst at the same instant. Use its most recent value.
    return values[np.r_[np.diff(values[:, 0]) > 0, True]]


def hold_samples(data, start, end, continuous):
    """Bracket a hold on the shared host clock; the next command belongs to the next leg."""
    times = data[:, 0]
    if times[0] > start or times[-1] < end or end <= start:
        raise ValueError("Telemetry does not cover the entire hold")
    left = times.searchsorted(start, side="right") - 1
    right = times.searchsorted(end, side="left")
    if np.any(np.diff(times[left:right + 1]) > MAX_GAP_S + 1e-9):
        raise ValueError(f"Telemetry gap over {MAX_GAP_S:g} s within hold")
    inside = data[(times > start) & (times < end)]
    if continuous:
        first = [np.interp(start, times, col) for col in data[:, 1:].T]
    else:
        first = data[left, 1:]
    # The sample stamped exactly at the reversal can already reflect the next
    # command. Extend the last observation strictly inside this hold to its edge.
    before_end = times.searchsorted(end, side="left") - 1
    result = np.vstack(([start, *first], inside, [end, *data[before_end, 1:]]))
    result[:, 0] -= start
    return result


def crossing(t, progress, threshold):
    if progress[0] == threshold:
        return 0.0
    if progress[0] > threshold:
        return None  # the crossing predates the observed step
    for i in np.flatnonzero((progress[:-1] < threshold) & (progress[1:] >= threshold)):
        fraction = (threshold - progress[i]) / (progress[i + 1] - progress[i])
        return float(t[i] + fraction * (t[i + 1] - t[i]))
    return None


def measure_leg(position, attitude, start, end, from_x, to_x, limits):
    t, x, y, vx, vy = hold_samples(position, start, end, True).T
    # Rotation into the takeoff frame preserves horizontal speed magnitude.
    error = np.hypot(x - to_x, y)
    within = (error <= 0.03 + 1e-12) & (np.hypot(vx, vy) <= 0.05 + 1e-12)
    last_bad = np.flatnonzero(~within)
    first = last_bad[-1] + 1 if len(last_bad) else 0
    settling = None
    if first < len(t) and t[-1] - t[first] >= 1.0 - 1e-9:
        settling = float(t[first])

    distance = to_x - from_x
    progress = (x - from_x) / distance
    overshoot = max(0.0, float(progress.max() - 1))
    low, high = (crossing(t, progress, threshold) for threshold in (0.1, 0.9))
    rise = high - low if low is not None and high is not None else None
    a = hold_samples(attitude, start, end, False)
    # Capture magnitudes per axis. Signed firmware legacy pitch cannot alter |peak|.
    actual_roll, actual_pitch, cmd_roll, cmd_pitch = np.max(np.abs(a[:, 1:]), axis=0)
    limit = np.asarray(limits)
    tolerance = np.minimum(1e-4, 1e-5 * limit)
    at_limit = np.any(np.abs(a[:-1, 3:]) >= limit - tolerance, axis=1)
    return dict(overshoot_cm=100 * abs(distance) * overshoot, overshoot_pct=100 * overshoot,
                settling_s=settling, rise_s=rise, command=(cmd_roll, cmd_pitch),
                actual=(actual_roll, actual_pitch), limit_s=float(np.sum(np.diff(a[:, 0])[at_limit])),
                lateral_cm=100 * float(np.max(np.abs(y))))


def analyze(folder):
    meta = json.loads((folder / "meta.json").read_text())
    if meta.get("status") != "completed":
        raise ValueError("Requires a completed flight with two full step holds")
    distance, _ = meta["arguments"]["step"]
    origin = meta["flight_origin"]
    yaw = math.radians(origin["yaw_deg"])
    cos, sin = math.cos(yaw), math.sin(yaw)

    def project(x, y):
        dx, dy = x - origin["x_m"], y - origin["y_m"]
        return dx * cos + dy * sin, -dx * sin + dy * cos

    pos = series(load_rows(folder / "pos_vel.csv"),
                 ["stateEstimate." + k for k in ("x", "y", "vx", "vy")])
    pos[:, 1], pos[:, 2] = project(pos[:, 1], pos[:, 2])
    att = series(load_rows(folder / "attitude.csv"),
                 ["stateEstimate.roll", "stateEstimate.pitch", "controller.roll", "controller.pitch"])
    sp = load_rows(folder / "setpoints.csv")
    edges = {}
    for row in sp:
        edges.setdefault(row["phase"], float(row["host_elapsed_s"]))
    start, back, end = (edges[k] for k in ("step_out", "step_back", "landing"))
    # Use positions actually sent to the aircraft; metadata alone cannot prove the step occurred.
    for phase, target in (("step_out", distance), ("step_back", 0.0)):
        samples = [row for row in sp if row["phase"] == phase]
        for row in samples:
            x, y = project(float(row["x_m"]), float(row["y_m"]))
            if not np.allclose((x, y), (target, 0.0), rtol=0, atol=1e-6):
                raise ValueError(f"{phase} setpoint disagrees with origin, heading or distance")

    active = meta["parameters_active"]
    settings = meta.get("horizontal", {})
    mode = settings.get("mode") or ("lqr" if int(active.get("hlqr", {}).get("enable", 0)) else "pid")
    if mode == "lqr":
        limits = [float(settings.get("lqr_limit_deg", 10.0))] * 2
    else:
        limits = [float(active["posCtlPid"][n]) for n in ("rLimit", "pLimit")]
        if "parameters" in settings:
            limits = [float(settings["parameters"]["posCtlPid." + n]["active_readback"])
                      for n in ("rLimit", "pLimit")]
    if min(limits) <= 0 or not np.isfinite(limits).all():
        raise ValueError(f"Invalid active tilt limits {limits}")

    measured = [measure_leg(pos, att, start, back, 0, distance, limits),
                measure_leg(pos, att, back, end, distance, 0, limits)]
    sp_data = series(sp, ["x_m", "y_m"])
    reference_x, _ = project(sp_data[:, 1], sp_data[:, 2])
    return dict(name=folder.name, mode=mode, limits=limits, distance=distance, measured=measured,
                lighthouse=bool(meta["arguments"].get("lighthouse")), pos=(pos[:, 0] - start, pos[:, 1]),
                ref=(sp_data[:, 0] - start, reference_x),
                back=back - start, end=end - start)


def print_table(runs):
    print("Flight | Mode | Leg | Overshoot cm / % | Settle s | Rise 10–90% s | "
          "Peak cmd R/P ° | Peak actual R/P ° | At limit s | Max lateral cm | "
          "Isaac B1 % / s / peak ° | MATLAB % / s")
    for run in runs:
        for leg, m in zip(("out", "back"), run["measured"]):
            def number(value):
                return "n/a" if value is None else f"{value:.3f}"
            def pair(values):
                return " / ".join(f"{v:.2f}" for v in values)
            matched = (leg == "out" and math.isclose(run["distance"], 0.5)
                       and all(math.isclose(v, 10) for v in run["limits"]))
            sim = ISAAC[run["mode"]] if matched else None
            matlab = " / ".join(f"{v:g}" for v in MATLAB_LQR) if sim and run["mode"] == "lqr" else "n/a"
            print(" | ".join([run["name"], run["mode"].upper(), leg,
                              pair([m["overshoot_cm"], m["overshoot_pct"]]), number(m["settling_s"]),
                              number(m["rise_s"]), pair(m["command"]), pair(m["actual"]),
                              number(m["limit_s"]), f"{m['lateral_cm']:.2f}",
                              f"{sim[0]:.2f} / {sim[1]:.3f} / {sim[2]:.2f}" if sim else "n/a", matlab]))


def save_plot(runs, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(len(runs), 1, figsize=(9, 2.9 * len(runs) + 0.6),
                             squeeze=False, constrained_layout=True)
    for ax, run in zip(axes[:, 0], runs):
        estimate_label = "Lighthouse-aided estimate" if run["lighthouse"] else "Onboard estimate"
        ax.plot(*run["pos"], color="#176c91", label=estimate_label)
        ax.step(*run["ref"], where="post", color="#9e421a", linestyle="--", label="Sent setpoint")
        ax.set_xlim(-1, run["end"])
        ax.set_title(f"{run['name']}  |  {run['mode'].upper()}", loc="left", fontsize=10)
        ax.set_ylabel("Heading-axis X (m)")
        ax.grid(alpha=0.2)
        ax.legend(loc="best", fontsize=8)
    axes[-1, 0].set_xlabel("Time since outbound step command (s)")
    try:
        fig.savefig(path, dpi=150)
    finally:
        plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    parser.add_argument("--plot", type=Path, help="Output figure (default: step_response.png)")
    args = parser.parse_args(argv)
    runs = []
    for folder in args.folders:
        try:
            runs.append(analyze(folder))
        except (OSError, KeyError, ValueError, TypeError) as error:
            parser.exit(1, f"{folder}: {error}\n")
    print_table(runs)
    output = args.plot or ((args.folders[0] if len(runs) == 1 else Path.cwd()) / "step_response.png")
    save_plot(runs, output)
    print(f"Plot: {output}")


if __name__ == "__main__":
    main()
