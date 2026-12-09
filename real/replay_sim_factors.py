"""Restore one recorded online sensor property at a time, keeping the logger IMU at 100 Hz."""
import argparse
import csv
from dataclasses import replace
import hashlib
import json
from pathlib import Path

from replay_flights import csv_rows, device_ms, flow_packets, replay, tof_packets
from replay_sim_check import native_measurements, sim_ms


def run(stage1, output):
    online = stage1 / "online.csv"
    capture = stage1 / "sim" / "logger_capture"
    logger_rows = csv_rows(capture, "flow_motor")
    flow, _, _ = flow_packets(logger_rows, 0, 2.)
    tof, _ = tof_packets(logger_rows, 0)
    status = {device_ms(r): r for r in csv_rows(capture, "status")}
    _, native_flow, native_tof = native_measurements(online)
    if flow.keys() != native_flow.keys():
        raise ValueError("Restoring float values alone requires the same enqueued times")
    float_flow = {ms: replace(p, value=native_flow[ms].value) for ms, p in flow.items()}
    native_status = {}
    last = None
    with online.open(newline="") as f:
        for row in csv.DictReader(f):
            bit = int(row["quad_is_flying"]) << 4
            if bit != last:
                native_status[sim_ms(row["time_s"])] = {"supervisor.info": bit}
                last = bit
    baseline = json.loads((stage1 / "sim" / "sim.json").read_text())["logger_100hz"]["metrics"]
    cases = {"logger_100hz": (flow, tof, status), "float_flow_only": (float_flow, tof, status),
             "native_tof_only": (flow, native_tof, status), "full_rate_flying_only": (flow, tof, native_status)}
    records = []
    for case, inputs in cases.items():
        result = replay(capture, sim=True, native=inputs)
        if case == "logger_100hz" and result["metrics"] != baseline:
            raise ValueError("Logger-format control differs from accepted Stage 1")
        for window, scores in result["metrics"].items():
            records.append(dict(case=case, window=window, n=scores["xy_cm"]["n"],
                                max_xy_cm=scores["xy_cm"]["max"], rms_xy_cm=scores["xy_cm"]["rms"]))
    output.mkdir(exist_ok=True, parents=True)
    with (output/"sim_factors.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, records[0])
        writer.writeheader()
        writer.writerows(records)
    sources = [online, online.with_suffix(".flow_samples.csv"), online.with_suffix(".measurements.csv")]
    (output/"sim_capture_sha256.txt").write_text("".join(
        f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path.name}\n" for path in sources))
    for row in records:
        print(row)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage1", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    run(args.stage1, args.output)
