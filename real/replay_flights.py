"""Stage 1: replay recorded IMU, Flow and ToF through the gate-off C EKF.

Run with the integration cffirmware bindings on PYTHONPATH. Pass a directory
of extracted runs, or '-' for the original zip on stdin. Reference states
are read only for scoring and never enter the estimator.
"""
import argparse
import csv
import io
import json
import math
import sys
import zipfile
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))
from estimators.firmware_ekf import FirmwareEKF, MAX_BODY_VELOCITY_M_S, MAX_POSITION_M
from sensors import FLOW_OUTLIER_LIMIT, TOF_PERIOD_MS, Measurement, tof_stock_std


# PARAM_ADD names in estimator_kalman.c map to these kalmanCoreParams_t fields.
PARAM_FIELDS = {
    "pNAcc_xy": "procNoiseAcc_xy", "pNAcc_z": "procNoiseAcc_z",
    "pNVel": "procNoiseVel", "pNPos": "procNoisePos", "pNAtt": "procNoiseAtt",
    "mNBaro": "measNoiseBaro", "mNGyro_rollpitch": "measNoiseGyro_rollpitch",
    "mNGyro_yaw": "measNoiseGyro_yaw",
    **{name: name for name in ("initialX", "initialY", "initialZ", "initialYaw",
                              "dragB_x", "dragB_y", "dragB_z", "cop_x", "cop_y", "cop_z")},
}
NON_CORE = {
    "maxPos": (MAX_POSITION_M, "estimator supervisor bound, checked against the wrapper"),
    "maxVel": (MAX_BODY_VELOCITY_M_S, "estimator supervisor bound, checked against the wrapper"),
    "resetEstimation": (0, "task command; replay performs one normal C initialization at the start"),
    "robustTdoa": (None, "TDoA update selector; no TDoA measurements"),
    "robustTwr": (None, "TWR update selector; no TWR measurements"),
}


class RecordedEKF(FirmwareEKF):
    """Use exactly the same scheduler as the online EKF, with recorded parameters."""

    def __init__(self, kalman):
        self.recorded = kalman
        self.applied_params = {}
        self.non_core_params = {}
        super().__init__()
        if self.flow_gate_settings["enabled"] != 0:
            raise RuntimeError("Stage 1 requires the C flow gate to be off")

    def _init_core(self, ms):
        # Run before kalmanCoreInit, including when the normal bound check resets.
        for name, raw in self.recorded.items():
            value = float(raw)
            if name in NON_CORE:
                expected, explanation = NON_CORE[name]
                if expected is not None and value != expected:
                    raise ValueError(f"kalman.{name}={value} differs from replay setting {expected}")
                self.non_core_params[name] = explanation
                continue
            field = PARAM_FIELDS.get(name, name)
            if not hasattr(self.params, field):
                raise ValueError(f"Recorded kalman.{name} has no known binding field")
            setattr(self.params, field, value)
            actual = getattr(self.params, field)
            if not math.isclose(actual, value, rel_tol=1e-6, abs_tol=1e-12):
                raise ValueError(f"{field} read-back differs: {actual} != {value}")
            self.applied_params[name] = actual
        super()._init_core(ms)


def csv_rows(folder, name):
    with (folder / f"{name}.csv").open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f"{folder}/{name}.csv is empty")
    times = [int(row["timestamp_unwrapped_ms"]) for row in rows]
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError(f"Device timestamps in {folder}/{name}.csv must increase")
    return rows


def meta_for(folder):
    with (folder / "meta.json").open("r", encoding="utf-8") as stream:
        return json.load(stream)


def completed_shuttles(root):
    selected = {}
    for folder in root.iterdir():
        if not folder.is_dir() or not (folder / "meta.json").is_file():
            continue
        meta = meta_for(folder)
        if meta["status"] != "completed":
            continue
        name = meta["arguments"]["name"]
        if name in selected:
            raise ValueError(f"Duplicate completed flight {name}")
        if not meta["arguments"]["lighthouse"] or int(meta["parameters_active"]["motion"]["disable"]) != 1:
            raise ValueError(f"{name} does not have the required Lighthouse/Flow reference setup")
        selected[name] = folder
    expected = [f"lh_shuttle_{i:02}" for i in range(1, 6)]
    if sorted(selected) != expected:
        raise ValueError(f"Expected completed flights {expected}, got {sorted(selected)}")
    return [selected[name] for name in expected]


def device_ms(row):
    return int(row["timestamp_unwrapped_ms"])


def packet(kind, ms, value, dt_s=0.0, std=0.0):
    return Measurement(kind, ms, ms, np.asarray(value, dtype=float), dt_s, std)


def flow_packets(rows, start, std):
    """Driver order: count limit, update read clock, status check, axis mapping."""
    events = {}
    counts = Counter(rows=0, applied=0, status_0x30=0, outlier=0,
                     outlier_unchanged_counter=0, near_254_unchanged_counter=0)
    previous_in_range = None
    previous_counter = None
    torn_examples = []
    for row in rows:
        at = device_ms(row)
        dx, dy = int(row["motion.deltaX"]), int(row["motion.deltaY"])
        valid_counts = max(abs(dx), abs(dy)) < FLOW_OUTLIER_LIMIT
        counter = int(row["motion.outlierCount"])
        counter_change = None if previous_counter is None else (counter - previous_counter) % 256
        previous_counter = counter
        preceding = previous_in_range
        if valid_counts:
            previous_in_range = at
        if at < start:
            continue  # Only prime the driver clock and counter, never the EKF.
        counts["rows"] += 1
        if not valid_counts:
            counts["outlier"] += 1
            if counter_change == 0:
                counts["outlier_unchanged_counter"] += 1
                if 250 <= max(abs(dx), abs(dy)) <= 258:
                    counts["near_254_unchanged_counter"] += 1
                    if len(torn_examples) < 4:
                        torn_examples.append([at, dx, dy, counter])
            continue
        status = int(row["motion.motion"])
        if status != 0xB0:
            counts["status_0x30" if status == 0x30 else f"other_status_{status:#04x}"] += 1
            continue
        # For a recording starting from sensor boot, its read clock starts at 0.
        # Hardware log files contain reads before measure_origin to prime this clock.
        dt = (at - (start if preceding is None else preceding)) / 1000
        if dt <= 0:
            raise ValueError(f"No preceding flow clock for first enqueued read at {at}")
        ms = at - start
        events[ms] = packet("flow", ms, (-dy, -dx), dt, std)
        counts["applied"] += 1
    return events, counts, torn_examples


def tof_packets(rows, start):
    """Use the first held z-range snapshot on/after each nominal 25 ms deadline.

    The hardware CSV has neither a data-ready bit nor the native ToF timestamp.
    Equal consecutive millimeter readings can be distinct acquisitions.
    """
    events = {}
    counts = Counter(enqueued=0, applied=0, range_dropped=0, tilt_dropped=0, unobserved_periods=0)
    deadline = start + TOF_PERIOD_MS
    for row in rows:
        at = device_ms(row)
        if at < deadline:
            continue
        missed = (at - deadline) // TOF_PERIOD_MS
        counts["unobserved_periods"] += missed
        deadline += (1 + missed) * TOF_PERIOD_MS
        mm = int(row["range.zrange"])
        if not 0 <= mm < 5000:  # uint16 range_last, zranger2.c:137-143.
            counts["range_dropped"] += 1
            continue
        ms, meters = at - start, mm * 0.001
        events[ms] = packet("tof", ms, [meters], std=tof_stock_std(meters))
        counts["enqueued"] += 1
    return events, counts


class Errors:
    def __init__(self):
        self.max_abs = 0.0
        self.sum_sq = 0.0
        self.n = 0

    def add(self, error):
        if not math.isfinite(error):
            raise ValueError("Non-finite scored state")
        self.max_abs = max(self.max_abs, abs(error))
        self.sum_sq += error * error
        self.n += 1

    def result(self):
        if not self.n:
            raise ValueError("Empty scoring window")
        return {"n": self.n, "max": self.max_abs, "rms": math.sqrt(self.sum_sq / self.n)}


def world_xy(x, y, origin, kalman):
    """Rigid XY transform from reset pose to measured takeoff pose. No fitted terms."""
    a = math.radians(origin["yaw_deg"]) - float(kalman["initialYaw"])
    x, y = x - float(kalman["initialX"]), y - float(kalman["initialY"])
    return (origin["x_m"] + math.cos(a)*x - math.sin(a)*y,
            origin["y_m"] + math.sin(a)*x + math.cos(a)*y)


def angle_error(a, b):
    return (a - b + 180) % 360 - 180


def replay(folder, *, sim=False, imu_file="imu", native=None, trace=None, sim_xy=None):
    meta = meta_for(folder)
    kalman = meta["parameters_before"]["kalman"]
    motion = meta["parameters_active"]["motion"]
    if int(motion["adaptive"]) != 0:
        raise ValueError("This protocol uses the recorded fixed Flow measurement std")
    tables = {key: csv_rows(folder, key) for key in ("imu", "flow_motor", "pos_vel", "attitude", "status")}
    if not sim:
        tables["lighthouse"] = csv_rows(folder, "lighthouse")  # Phase timestamps only.
    start = min(device_ms(r) for rows in tables.values() for r in rows if r["phase"] == "measure_origin")
    if imu_file != "imu":
        tables["imu"] = csv_rows(folder, imu_file)
    first, last = ("move", "move") if sim else ("shuttle_out", "hold_home")
    lo = min(device_ms(r) for r in tables["pos_vel"] if r["phase"] == first)
    hi = max(device_ms(r) for r in tables["pos_vel"] if r["phase"] == last)
    end = max(device_ms(rows[-1]) for key, rows in tables.items() if key != "lighthouse")
    flow, flow_counts, examples = flow_packets(tables["flow_motor"], start, float(motion["flowStdFixed"]))
    tof, tof_counts = tof_packets(tables["flow_motor"], start)
    by_ms = {k: {device_ms(r)-start: r for r in tables[k]} for k in ("imu", "status", "attitude", "pos_vel")}
    if native is not None:
        # Sim-only control with exact packets/attitude-status transitions from this online run.
        flow, tof, by_ms["status"] = native
        flow_counts = Counter(applied=len(flow), rows=len(flow))
        tof_counts = Counter(enqueued=len(tof))
    ekf = RecordedEKF(kalman)
    names = ["roll_deg", "pitch_deg", "z_cm"] + (["xy_cm"] if sim else [])
    metrics = {window: {name: Errors() for name in names} for window in ("full", "shuttle")}
    flying = False
    prior = [r for r in tables["status"] if device_ms(r) < start]
    if prior:
        flying = bool(int(prior[-1]["supervisor.info"]) & 0x10)

    for ms in range(end - start + 1):
        at = ms + start
        packets = []
        imu = by_ms["imu"].get(ms)
        if imu is not None:
            for kind in ("gyro", "acc"):
                packets.append(packet(kind, ms, [float(imu[f"{kind}.{a}"]) for a in "xyz"]))
        if ms in flow:
            packets.append(flow[ms])
        if ms in tof:
            packets.append(tof[ms])
        if ms in by_ms["status"]:
            flying = bool(int(by_ms["status"][ms]["supervisor.info"]) & 0x10)
        innovations = ekf.step(ms, packets, flying)
        for row in innovations:
            if row["sensor"] == "tof":
                tof_counts["applied" if row["used_by_core"] else "tilt_dropped"] += 1
        state = ekf.external_state
        errors = {}
        attitude = by_ms["attitude"].get(ms)
        if attitude is not None:
            for axis in ("roll", "pitch"):
                # Both values are firmware externalized legacy Euler angles.
                errors[axis + "_deg"] = angle_error(getattr(state.attitude, axis), float(attitude["stateEstimate."+axis]))
        position = by_ms["pos_vel"].get(ms)
        if position is not None:
            errors["z_cm"] = 100 * (state.position.z - float(position["stateEstimate.z"]))
            if sim:
                if sim_xy is not None:
                    sim_xy[at] = (state.position.x, state.position.y)
                errors["xy_cm"] = 100 * math.hypot(state.position.x - float(position["stateEstimate.x"]),
                                                   state.position.y - float(position["stateEstimate.y"]))
            elif trace is not None:
                x, y = world_xy(state.position.x, state.position.y, meta["flight_origin"], kalman)
                trace.writerow([at, position["phase"], x, y, state.position.z, state.attitude.roll, state.attitude.pitch])
        for name, value in errors.items():
            metrics["full"][name].add(value)
            if lo <= at <= hi:
                metrics["shuttle"][name].add(value)
    return {
        "name": meta["arguments"]["name"], "gate": ekf.flow_gate_settings["enabled"],
        "start_ms": start, "end_ms": end, "window_ms": [lo, hi],
        "metrics": {w: {k: v.result() for k, v in scores.items()} for w, scores in metrics.items()},
        "flow": dict(flow_counts), "torn_examples_ms_dx_dy_counter": examples,
        "tof": dict(tof_counts), "task_calls": ekf.counts, "bound_resets": ekf.reset_count,
        "core_parameters": ekf.applied_params, "non_core_parameters": ekf.non_core_params,
    }


def run_real(root, out):
    results = []
    for folder in completed_shuttles(root):
        name = meta_for(folder)["arguments"]["name"]
        with (out / f"{name}.replay.csv").open("w", newline="") as stream:
            trace = csv.writer(stream)
            trace.writerow(["timestamp_unwrapped_ms", "phase", "replay_world_x_m", "replay_world_y_m",
                            "replay_z_m", "replay_roll_deg", "replay_legacy_pitch_deg"])
            result = replay(folder, trace=trace)
        results.append(result)
        print(name, result["metrics"]["shuttle"], flush=True)
    (out / "real.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", help="extracted root, original .zip, or '-' to stream the zip")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    if args.data == "-" or Path(args.data).is_file():
        data = io.BytesIO(sys.stdin.buffer.read()) if args.data == "-" else args.data
        with zipfile.ZipFile(data) as archive:
            run_real(zipfile.Path(archive), args.out)
    else:
        run_real(Path(args.data), args.out)


if __name__ == "__main__":
    main()
