import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import replay_flights as replay


def raw(ms, dx, dy, status=0xB0, counter=0):
    return {"timestamp_unwrapped_ms": ms, "motion.deltaX": dx, "motion.deltaY": dy,
            "motion.motion": status, "motion.outlierCount": counter}


class ReplayTest(unittest.TestCase):
    def test_flow_order_clock_axes_and_torn_count(self):
        rows = [raw(90, 0, 0), raw(100, 1, 2, 0x30), raw(110, 254, 0, 0x30),
                raw(120, -3, 7), raw(130, 100, 0, counter=1), raw(140, 0, 0, counter=1)]
        packets, counts, examples = replay.flow_packets(rows, 100, 2)
        self.assertEqual(packets[20].value.tolist(), [-7, 3])
        self.assertEqual([packets[t].dt_s for t in (20, 40)], [.020, .020])
        self.assertEqual(packets[20].std, 2)
        self.assertEqual([counts[k] for k in ("rows", "applied", "outlier", "status_0x30")], [5, 2, 2, 1])
        self.assertEqual(examples, [[110, 254, 0, 0]])

    def test_held_tof_range_limit_and_no_future_samples(self):
        values = [0, 0, 0, 0, 5000, 5000, 5000, 1000, 1000, 1000, 1000]
        rows = [{"timestamp_unwrapped_ms": 10*i, "range.zrange": v} for i, v in enumerate(values)]
        packets, counts = replay.tof_packets(rows, 0)
        self.assertEqual(list(packets), [30, 80, 100])
        self.assertEqual([p.value[0] for p in packets.values()], [0., 1., 1.])
        self.assertEqual(counts["range_dropped"], 1)
        self.assertEqual(counts["unobserved_periods"], 0)

    def test_frame_and_angles(self):
        origin = {"x_m": 2., "y_m": 3., "yaw_deg": 120.}
        params = {"initialX": 1., "initialY": -1., "initialYaw": math.radians(30.)}
        x, y = replay.world_xy(2., -1., origin, params)
        self.assertAlmostEqual(x, 2.)
        self.assertAlmostEqual(y, 4.)
        self.assertEqual(replay.angle_error(-179., 179.), 2.)

    def test_reference_xy_and_lighthouse_do_not_feed_replay(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            origin = {"x_m": 2., "y_m": -1., "yaw_deg": 90.}
            kalman = dict(initialX=0, initialY=0, initialYaw=0, pNAcc_xy=.5, maxVel=10)
            (folder/"meta.json").write_text(json.dumps({
                "arguments": {"name": "test"}, "flight_origin": origin, "parameters_before": {"kalman": kalman},
                "parameters_active": {"motion": {"adaptive": 0, "flowStdFixed": 2}},
            }))

            def write(name, values):
                with (folder/f"{name}.csv").open("w", newline="") as f:
                    writer = csv.DictWriter(f, ["timestamp_unwrapped_ms", "phase", *values])
                    writer.writeheader()
                    for t in range(0, 101, 10):
                        phase = "measure_origin" if t < 30 else "shuttle_out" if t < 70 else "hold_home"
                        writer.writerow({"timestamp_unwrapped_ms": t, "phase": phase, **values})

            write("imu", {**{f"{sensor}.{a}": 0 for sensor in ("acc", "gyro") for a in "xyz"}, "acc.z": 1})
            write("flow_motor", {"motion.deltaX": 0, "motion.deltaY": 0, "motion.motion": 0x30,
                                 "motion.outlierCount": 0, "range.zrange": 50})
            write("attitude", {"stateEstimate.roll": 0, "stateEstimate.pitch": 0})
            write("status", {"supervisor.info": 526})
            outputs = []
            for reference in (0, 1234):
                write("lighthouse", {"lighthouse.x": reference, "lighthouse.bsReceive": int(reference == 0)})
                write("pos_vel", {"stateEstimate.x": reference, "stateEstimate.y": -reference, "stateEstimate.z": .05})
                trace = io.StringIO()
                result = replay.replay(folder, trace=csv.writer(trace))
                outputs.append((result, trace.getvalue()))
            self.assertEqual(outputs[0], outputs[1])
            self.assertEqual(result["window_ms"], [30, 100])
            self.assertEqual(result["gate"], 0)
            self.assertNotIn("xy_cm", result["metrics"]["shuttle"])
            self.assertEqual(result["core_parameters"]["pNAcc_xy"], .5)


if __name__ == "__main__":
    unittest.main()
