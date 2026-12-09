"""Compare two hardware-format replays to the online EKF of one Isaac shuttle.

Input is the existing 1 kHz FlightLog plus its .flow_samples and .measurements
CSVs. No sensor is regenerated from truth. An additional native-packet control
checks timestamp order, units and EKF initialization independently of logging loss.
"""
import argparse
import csv
import json
import math
from contextlib import ExitStack
from pathlib import Path

from replay_flights import Errors, packet, replay
from sensors import FLOW_PERIOD_MS, TOF_PERIOD_MS


def sim_ms(value):
    return round(1000 * float(value))


def native_measurements(online):
    reads, flows, tofs = {}, {}, {}
    with online.with_suffix(".flow_samples.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            ms = sim_ms(row["sample_time_s"])
            if ms in reads or row["fault_type"] != "off" or sim_ms(row["scheduled_delivery_time_s"]) != ms:
                raise ValueError(f"Expected clean, undelayed, unique flow events at {ms}")
            reads[ms] = row
            if row["enqueued"] == "True":
                value = [float(row[f"final_{axis}_counts"]) for axis in "xy"]
                flows[ms] = packet("flow", ms, value, float(row["driver_dt_s"]), 2.0)
    with online.with_suffix(".measurements.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            if row["sensor"] != "tof":
                continue
            ms = sim_ms(row["sample_time_s"])
            if ms in tofs or sim_ms(row["delivery_time_s"]) != ms:
                raise ValueError(f"Unexpected ToF timestamp at {ms}")
            tofs[ms] = packet("tof", ms, [float(row["measured_x"])], std=float(row["std_dev"]))
    if not reads or not tofs:
        raise ValueError("The online capture has no Flow or ToF records")
    return reads, flows, tofs


def export_capture(online, capture):
    capture.mkdir(parents=True, exist_ok=True)
    meta = {"arguments": {"name": "online_gate0_sim"}, "reference": "online post-worker C EKF",
            "parameters_before": {"kalman": {}},  # Online run used C defaults.
            "parameters_active": {"motion": {"adaptive": 0, "flowStdFixed": 2.0}}}
    (capture / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    reads, flows, tofs = native_measurements(online)
    status_changes = {}
    columns = {"imu": [f"{kind}.{a}" for kind in ("gyro", "acc") for a in "xyz"],
               "flow_motor": ["motion.deltaX", "motion.deltaY", "motion.motion", "motion.outlierCount",
                              "range.zrange", "motor.m1", "motor.m2", "motor.m3", "motor.m4"],
               "pos_vel": [f"stateEstimate.{k}" for k in ("x", "y", "z", "vx", "vy", "vz")],
               "attitude": [f"stateEstimate.{a}" for a in ("roll", "pitch", "yaw")],
               "status": ["supervisor.info"]}
    columns["imu_full"] = columns["imu"]
    held_mm = outliers = 0
    last_status = None
    with online.open(newline="") as raw, ExitStack() as stack:
        sinks = {}
        for key, fields in columns.items():
            stream = stack.enter_context((capture / f"{key}.csv").open("w", newline=""))
            sinks[key] = csv.writer(stream)
            sinks[key].writerow(["timestamp_unwrapped_ms", "phase", *fields])
        last_phase = None
        for expected_ms, row in enumerate(csv.DictReader(raw)):
            ms, last_phase = sim_ms(row["time_s"]), row["phase"]
            if ms != expected_ms:
                raise ValueError(f"Incomplete 1 kHz online log at {ms}")
            # The sim starts its own C EKF at tick zero. Hardware starts at its floor window.
            header = [ms, "measure_origin" if ms == 0 else last_phase]
            imu = [row[f"imu_gyro_{a}_deg_s"] for a in "xyz"] + [row[f"imu_acc_{a}_G"] for a in "xyz"]
            sinks["imu_full"].writerow(header + imu)
            # Only bit 4 is synthesized; it comes directly from the online worker.
            info = int(row["quad_is_flying"]) << 4
            if info != last_status:
                status_changes[ms] = {"supervisor.info": info}
                last_status = info
            if ms % 50 == 0:
                sinks["status"].writerow(header + [info])
            if ms and ms % TOF_PERIOD_MS == 0:
                # The online simulator emits float meters. Emulate integer mm on the wire.
                held_mm = round(float(tofs[ms].value[0])*1000) if ms in tofs else 65535
            if ms % 10:
                continue
            sinks["imu"].writerow(header + imu)
            sinks["pos_vel"].writerow(header + [row[f"est_{a}_m"] for a in "xyz"]
                                      + [row[f"est_v{a}_m_s"] for a in "xyz"])
            sinks["attitude"].writerow(header + [row[f"est_{a}_deg"] for a in ("roll", "pitch_legacy", "yaw")])
            if ms == 0:
                continue  # Online Flow sensor first acquires at 10 ms.
            r = reads[ms]
            outliers = (outliers + int(r["drop_reason"] == "count_limit")) % 256
            # Invert the PMW3901 mounting transform to write real raw X/Y fields.
            counts = [-round(float(r["final_y_counts"])), -round(float(r["final_x_counts"]))]
            sinks["flow_motor"].writerow(header + counts + [int(r["motion"]), outliers, held_mm]
                                         + [row[f"m{i}_applied_command"] for i in range(1, 5)])
        if last_phase != "complete" or len(reads) != expected_ms // FLOW_PERIOD_MS:
            raise ValueError("Incomplete online flow shuttle")
    return flows, tofs, status_changes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("online", type=Path, help="gate-0/no-fault flight CSV from run_sim.py --flow-audit")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    capture = args.out / "logger_capture"
    native = export_capture(args.online, capture)
    results = {}
    positions = {"logger_100hz": {}, "logger_1khz": {}}
    for name, imu_file, original in (("logger_100hz", "imu", None),
                                      ("logger_1khz", "imu_full", None),
                                      ("native_1khz", "imu_full", native)):
        result = replay(capture, sim=True, imu_file=imu_file, native=original, sim_xy=positions.get(name))
        results[name] = result
        print(name, {w: s["xy_cm"] for w, s in result["metrics"].items()}, flush=True)
    low, high = positions["logger_100hz"], positions["logger_1khz"]
    if low.keys() != high.keys():
        raise ValueError("IMU-rate comparison needs identical observation times")
    lo, hi = results["logger_100hz"]["window_ms"]
    full, shuttle = Errors(), Errors()
    for ms, xy in low.items():
        difference = 100 * math.dist(xy, high[ms])
        full.add(difference)
        if lo <= ms <= hi:
            shuttle.add(difference)
    results["imu_only_difference_cm"] = {"full": full.result(), "shuttle": shuttle.result()}
    print("100 Hz vs 1 kHz directly (cm)", results["imu_only_difference_cm"], flush=True)
    (args.out / "sim.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
