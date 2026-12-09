"""Frozen, paired real-flight Flow gate study. Uses Stage 1 packets, frames and C worker."""
import argparse
import csv
import hashlib
import io
import json
import math
import multiprocessing as mp
from pathlib import Path
import struct
import sys
import zipfile

import numpy as np

from replay_flights import (RecordedEKF, completed_shuttles, csv_rows, device_ms, flow_packets,
                            meta_for, packet, tof_packets, world_xy)
from flow_faults import FlowFault, FlowFaultConfig
from flow_gate import FlowGateConfig


SCENARIOS = {"clean": ("off", 0, 0), "spike50_dense": ("spike", 50, .10),
             "spike50_sparse": ("spike", 50, .01), "spike20_dense": ("spike", 20, .10),
             "spike10_dense": ("spike", 10, .10), "spike5_dense": ("spike", 5, .10),
             "zero": ("zero", 0, 0)}
PRIMARY_BASE = 20261122
FAULT_MS = 4000
FLOW_AXES = ("x", "y")
FLIGHTS = {}  # Loaded once in the parent. Each fork has a separate C module state.


def canonical(data):
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def save_rows(path, rows):
    if not rows:
        raise ValueError(f"No data for {path}")
    tmp = path.with_suffix(path.suffix + ".tmp")
    with tmp.open("w", newline="") as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    tmp.replace(path)


def phase_starts(rows, name):
    last = None
    times = []
    for row in rows:
        if row["phase"] == name and last != name:
            times.append(device_ms(row))
        last = row["phase"]
    return times


def station_keep(time, lighthouse):
    bad = np.array([device_ms(r) for r in lighthouse if int(r["lighthouse.bsReceive"]) != 3], dtype=np.int64)
    # Endpoints are inclusive. A row just outside the evaluation window still masks nearby truth.
    return np.searchsorted(bad, time+200, side="right") == np.searchsorted(bad, time-200, side="left")


class Flight:
    def __init__(self, folder):
        self.meta = meta_for(folder)
        self.number = int(self.meta["arguments"]["name"].rsplit("_", 1)[1])
        self.kalman = self.meta["parameters_before"]["kalman"]
        motion = self.meta["parameters_active"]["motion"]
        if int(motion["adaptive"]) != 0 or int(motion["disable"]) != 1:
            raise ValueError("Unexpected collection settings")
        self.std = float(motion["flowStdFixed"])
        tables = {k: csv_rows(folder, k) for k in ("imu", "flow_motor", "pos_vel", "attitude", "status", "lighthouse")}
        self.start = min(device_ms(r) for rows in tables.values() for r in rows if r["phase"] == "measure_origin")
        self.end = max(device_ms(rows[-1]) for k, rows in tables.items() if k != "lighthouse") - self.start
        self.lo = min(device_ms(r) for r in tables["pos_vel"] if r["phase"] == "shuttle_out") - self.start
        self.hi = max(device_ms(r) for r in tables["pos_vel"] if r["phase"] == "hold_home") - self.start
        self.flow_rows = tables["flow_motor"]
        out_starts = phase_starts(self.flow_rows, "shuttle_out")
        if len(out_starts) != 5:
            raise ValueError(f"Expected 5 outward legs in flight {self.number}")
        self.fault_start = out_starts[2] - self.start
        if not self.lo <= self.fault_start < self.fault_start + FAULT_MS <= self.hi:
            raise ValueError("Fault window is outside the frozen evaluation window")
        self.tof, _ = tof_packets(self.flow_rows, self.start)
        self.imu = {}
        for r in tables["imu"]:
            ms = device_ms(r)-self.start
            if ms >= 0:
                self.imu[ms] = tuple(packet(k, ms, [float(r[f"{k}.{a}"]) for a in "xyz"]) for k in ("gyro","acc"))
        last = False
        status = {device_ms(r)-self.start: bool(int(r["supervisor.info"]) & 0x10) for r in tables["status"]}
        for t in sorted(status):
            if t < 0:
                last = status[t]
        flying = bytearray()
        for ms in range(self.end+1):
            last = status.get(ms, last)
            flying.append(last)
        self.flying = bytes(flying)
        self.pos = [r for r in tables["pos_vel"] if device_ms(r) >= self.start]
        self.times = np.array([device_ms(r)-self.start for r in self.pos], dtype=np.int64)
        self.ref = np.array([[float(r[f"stateEstimate.{a}"]) for a in "xyz"] for r in self.pos])
        self.obs = dict(zip(self.times.tolist(), range(len(self.times))))
        self.eval = (self.lo <= self.times) & (self.times <= self.hi)
        self.eval_times = self.times[self.eval]
        self.keep = station_keep(self.eval_times+self.start, tables["lighthouse"])
        self.lh_records = [(device_ms(r)-self.start, int(r["lighthouse.bsReceive"])) for r in tables["lighthouse"]]
        if not self.keep.any() or self.eval_times[0] != self.lo or self.eval_times[-1] != self.hi:
            raise ValueError("Invalid scoring window")
        self.header = canonical({"start": self.start, "end": self.end, "kalman": self.kalman,
                                 "order": ["gyro","acc","flow","tof"]}) + b"\0" + self.flying

    def faults(self, scenario, seed):
        kind, amplitude, probability = SCENARIOS[scenario]
        if kind == "off":
            return self.flow_rows, set(), set()
        # Use relative integer milliseconds so the 4.000 s half-open boundary is exact.
        cfg = FlowFaultConfig(kind=kind, seed=seed, start_s=0., duration_s=4.,
                              spike_amplitude=amplitude or 1., spike_probability=probability)
        injector = FlowFault(cfg, seed)
        rows, injected, changed = [], set(), set()
        for original in self.flow_rows:
            ms = device_ms(original)-self.start
            relative = ms-self.fault_start
            if not 0 <= relative < FAULT_MS:
                rows.append(original)
                continue
            # FlowFault operates on firmware-aligned axes. Invert the mapping afterwards
            # so the accepted real-data driver path sees ordinary raw PMW register values.
            xy = np.array([-int(original["motion.deltaY"]), -int(original["motion.deltaX"])], dtype=float)
            xy_new, forced_status, _, labels = injector.apply(relative, xy, xy, np.zeros(2))
            row = original
            if labels["fault_active"]:
                injected.add(ms)  # Count draws even when driver status later blocks delivery.
                status = forced_status if kind == "zero" else int(original["motion.motion"])
                if np.any(xy_new != xy) or status != int(original["motion.motion"]):
                    changed.add(ms)
                row = dict(original, **{"motion.deltaX": -int(xy_new[1]), "motion.deltaY": -int(xy_new[0]),
                                       "motion.motion": status})
            rows.append(row)
        return rows, injected, changed


KINDS = {"gyro": 0, "acc": 1, "flow": 2, "tof": 3}


class InputPair:
    """Both C runs consume the same ordered packets, flying flags, and recorded parameters."""
    def __init__(self, flight, scenario, seed):
        rows, self.injected, self.changed = flight.faults(scenario, seed)
        flow, self.driver, _ = flow_packets(rows, flight.start, flight.std)
        self.reached = self.injected.intersection(flow)
        self.n_window = sum(flight.fault_start <= device_ms(r)-flight.start < flight.fault_start+FAULT_MS for r in rows)
        raw = hashlib.sha256()
        for r in rows:
            raw.update(struct.pack("<qiiB", device_ms(r), int(r["motion.deltaX"]),
                                   int(r["motion.deltaY"]), int(r["motion.motion"])))
        self.raw_hash = raw.hexdigest()
        self.frames = [()] * (flight.end + 1)
        self.bytes = {}
        for ms in sorted(flight.imu.keys() | flow.keys() | flight.tof.keys()):
            p = list(flight.imu.get(ms, ()))
            if ms in flow:
                p.append(flow[ms])
            if ms in flight.tof:
                p.append(flight.tof[ms])
            self.frames[ms] = tuple(p)
            chunk = bytearray(struct.pack("<IB", ms, len(p)))
            for event in p:
                event.value.setflags(write=False)
                chunk.extend(struct.pack("<BIIddB", KINDS[event.kind], event.sample_ms, event.delivery_ms,
                                         event.dt_s, event.std, len(event.value)))
                chunk.extend(event.value.astype("<f8", copy=False).tobytes())
            self.bytes[ms] = bytes(chunk)
        self.flow = flow


def zero_stats():
    return dict.fromkeys(("valid_flow_reads", "reject_any", "reject_both", "reject_x", "reject_y",
                          "injected_reject_any", "injected_reject_both", "uninjected_reject_any",
                          "uninjected_reject_both", "force_x", "force_y", "rearm_x", "rearm_y",
                          "recovery_x_ms", "recovery_y_ms", "recovery_any_ms"), 0)


class GateAudit:
    def __init__(self, lo, hi):
        self.lo, self.hi = lo, hi
        self.all, self.eval = zero_stats(), zero_stats()
        self.prev_ms = 0
        self.recovery = (False, False)

    def advance(self, ms):
        if any(self.recovery):
            full_ms = ms - self.prev_ms
            scored_ms = max(0, min(ms, self.hi) - max(self.prev_ms, self.lo))
            for counter, duration in ((self.all, full_ms), (self.eval, scored_ms)):
                counter["recovery_any_ms"] += duration
                for active, axis in zip(self.recovery, FLOW_AXES):
                    if active:
                        counter[f"recovery_{axis}_ms"] += duration
        self.prev_ms = ms

    def update(self, ms, decisions, injected):
        self.advance(ms)
        rejected = tuple(row["decision"] == "rejected" for row in decisions)
        if decisions and (len(decisions) != 2 or tuple(r["axis"] for r in decisions) != FLOW_AXES):
            raise RuntimeError("Missing a C axis decision")
        if decisions:
            self.recovery = tuple(r["state_after"] == "recovery" for r in decisions)
        for counter in ((self.all, self.eval) if self.lo <= ms <= self.hi else (self.all,)):
            counter["valid_flow_reads"] += 1
            if any(rejected):
                counter["reject_any"] += 1
                counter[("injected" if injected else "uninjected")+"_reject_any"] += 1
                if all(rejected):
                    counter["reject_both"] += 1
                    counter[("injected" if injected else "uninjected")+"_reject_both"] += 1
            for row in decisions:
                axis = row["axis"]
                counter["reject_"+axis] += int(row["decision"] == "rejected")
                counter["force_"+axis] += int(row["decision"] == "forced")
                counter["rearm_"+axis] += int(row["state_before"] == "recovery" and row["state_after"] == "armed")


def error_metrics(error, prefix):
    return {prefix+"max_xy_cm": float(np.max(error)), prefix+"rms_xy_cm": float(np.sqrt(np.mean(error**2)))}


def run_one(flight, inputs, mode, startup=False):
    ekf = RecordedEKF(flight.kalman)
    ekf.flow_gate_config = FlowGateConfig(mode, 9., 10, 10)
    ekf.flow_gate_log = mode == 2
    ekf.reset()
    cfg = ekf.flow_gate_settings
    if (cfg["enabled"], cfg["threshold"], cfg["max_reject"], ekf.cf.kalmanCoreGetFlowGateRecoverK()) != (mode,9.,10,10):
        raise RuntimeError("Gate read-back differs from frozen values")
    pos = np.empty((len(flight.pos), 3))
    z = np.empty(501) if startup else None
    audit = GateAudit(flight.lo, flight.hi)
    digest = hashlib.sha256(flight.header)
    step = ekf.step
    resets = 0
    for ms, events in enumerate(inputs.frames):
        if events:
            digest.update(inputs.bytes[ms])
        step(ms, events, flight.flying[ms])
        if ekf.reset_count != resets:
            audit.advance(ms)
            audit.recovery = (False, False)
            resets = ekf.reset_count
        if ms in inputs.flow:
            decisions = ekf.flow_gate_rows
            if mode == 2 and len(decisions) != 2:
                raise RuntimeError("Gate 2 must report both scalar decisions")
            audit.update(ms, decisions, ms in inputs.injected)
        state = ekf.external_state.position
        if startup and ms <= 500:
            z[ms] = state.z
        index = flight.obs.get(ms)
        if index is not None:
            x, y = world_xy(state.x, state.y, flight.meta["flight_origin"], flight.kalman)
            pos[index] = (x, y, state.z)
    audit.advance(flight.end)
    if audit.all["valid_flow_reads"] != ekf.counts["flow"] or ekf.counts["flow"] != len(inputs.flow):
        raise RuntimeError("Flow delivery count mismatch")
    delta_cm = (pos[flight.eval, :2] - flight.ref[flight.eval, :2])*100.
    offset = delta_cm[0]
    error = np.linalg.norm(delta_cm, axis=1)
    corrected = np.linalg.norm(delta_cm-offset, axis=1)
    if not np.isfinite(pos).all():
        raise ValueError("Nonfinite replay estimate")
    result = dict(gate=mode, threshold=9., max_reject=10, recover_k=10, input_sha256=digest.hexdigest(),
                  replay_start_ms=flight.start, replay_end_ms=flight.start+flight.end,
                  eval_start_ms=flight.start+flight.lo, eval_end_ms=flight.start+flight.hi,
                  fault_start_ms=flight.start+flight.fault_start, fault_end_excl_ms=flight.start+flight.fault_start+FAULT_MS,
                  eval_n=len(error), station_filtered_n=int(flight.keep.sum()),
                  offset_x_cm=float(offset[0]), offset_y_cm=float(offset[1]), offset_norm_cm=float(error[0]),
                  eval_start_z_diff_cm=100*(pos[flight.obs[flight.lo],2]-flight.ref[flight.obs[flight.lo],2]),
                  max_at_device_ms=int(flight.start+flight.eval_times[np.argmax(error)]), bound_resets=resets)
    result.update(error_metrics(error, ""))
    result.update(error_metrics(error[flight.keep], "station_filtered_"))
    result.update(error_metrics(corrected, "recentered_"))
    for scope, counters in (("all", audit.all), ("eval", audit.eval)):
        result.update({scope+"_"+k: v for k,v in counters.items()})
        result[scope+"_reject_any_pct"] = 100*counters["reject_any"]/counters["valid_flow_reads"]
    return result, pos, error, z


def job(task):
    number, scenario, seed, kind, details = task
    flight = FLIGHTS[number]
    inputs = InputPair(flight, scenario, seed)
    is_clean = scenario == "clean" and kind == "primary"
    save_trace = kind == "primary" and scenario in ("clean", "spike50_dense")
    pair, traces, startup_rows = [], {}, []
    for mode in (0, 2):
        record, pos, errors, z = run_one(flight, inputs, mode, is_clean)
        row = dict(flight=number, scenario=scenario, seed=seed, seed_set=kind)
        row.update(record)
        row.update(raw_flow_sha256=inputs.raw_hash, fault_window_flow_reads=inputs.n_window,
                   injected_reads=len(inputs.injected), injected_changed_reads=len(inputs.changed),
                   injected_reached_ekf=len(inputs.reached), injected_blocked_before_ekf=len(inputs.injected-inputs.reached),
                   driver_flow_rows=inputs.driver["rows"], driver_skipped_0x30=inputs.driver["status_0x30"],
                   driver_outliers=inputs.driver["outlier"])
        pair.append(row)
        if save_trace:
            traces[mode] = errors
        if is_clean:
            if mode == 0:
                stage1 = details.parent/"stage1"/"hardware"/f"lh_shuttle_{number:02}.replay.csv"
                with stage1.open(newline="") as f:
                    old = list(csv.DictReader(f))
                old_t = [int(r["timestamp_unwrapped_ms"]) for r in old]
                old_pos = [[float(r[k]) for k in ("replay_world_x_m","replay_world_y_m","replay_z_m")] for r in old]
                if not np.array_equal(old_t, flight.times+flight.start) or not np.array_equal(pos, old_pos):
                    raise RuntimeError("Clean gate-off replay differs from accepted Stage 1 trace")
            for ms, value in enumerate(z):
                i = flight.obs.get(ms)
                startup_rows.append(dict(flight=number, gate=mode, elapsed_ms=ms, device_ms=flight.start+ms,
                                         replay_z_m=value, reference_z_m=flight.ref[i, 2] if i is not None else ""))
    if pair[0]["input_sha256"] != pair[1]["input_sha256"]:
        raise RuntimeError("Unmatched gate pair")
    if save_trace:
        save_rows(details/"traces"/f"f{number:02}_{scenario}.csv", [
            dict(device_ms=int(flight.start+t), elapsed_s=t/1000, off_xy_cm=a, on_xy_cm=b, station_keep=int(keep))
            for t,a,b,keep in zip(flight.eval_times, traces[0], traces[2], flight.keep)])
    if is_clean:
        save_rows(details/"traces"/f"f{number:02}_startup.csv", startup_rows)
        save_rows(details/"traces"/f"f{number:02}_stations.csv", [
            dict(elapsed_s=t/1000, mask=mask) for t,mask in flight.lh_records])
    key = f"f{number:02}_{scenario}_{seed}"
    out = details/"pairs"/(key+".json")
    tmp = out.with_suffix(".tmp")
    tmp.write_bytes(canonical(pair))
    tmp.replace(out)
    return key


def tasks(details):
    for number in range(1,6):
        for scenario in SCENARIOS:
            yield number, scenario, PRIMARY_BASE+number, "primary", details
    for seed in range(1,21):
        for number in range(1,6):
            for scenario, (k, _, _) in SCENARIOS.items():
                if k == "spike":
                    yield number, scenario, seed, "extra", details


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    details = args.out/"stage2_details"
    if not (details/"sim_factors.csv").is_file():
        parser.error("Complete the sim-only check before Stage 2")
    for name in ("pairs", "traces"):
        (details/name).mkdir(exist_ok=True)
    archive = sys.stdin.buffer.read()
    if hashlib.sha256(archive).hexdigest() != "eda44caa36aeeb22ad23bbe7b6b18e4bb053581b425e41662d8544e5447013a7":
        raise ValueError("Dataset differs from the accepted Stage 1 archive")
    with zipfile.ZipFile(io.BytesIO(archive)) as z:
        for folder in completed_shuttles(zipfile.Path(z)):
            flight = Flight(folder)
            FLIGHTS[flight.number] = flight
    plan = list(tasks(details))
    with mp.get_context("fork").Pool(args.workers) as pool:
        for i, key in enumerate(pool.imap_unordered(job, plan, chunksize=1), 1):
            if i == 1 or i % 25 == 0 or i == len(plan):
                print(f"{i}/{len(plan)} pairs complete (latest {key})", flush=True)
    records = []
    for n,sc,seed,_,_ in plan:
        records.extend(json.loads((details/"pairs"/f"f{n:02}_{sc}_{seed}.json").read_text()))
    if len(records) != 1070:
        raise RuntimeError("Incomplete study")
    save_rows(args.out/"results.csv", records)


if __name__ == "__main__":
    main()
