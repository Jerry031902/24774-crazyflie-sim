"""Synthetic 0.5 m step. The world origin and takeoff yaw are deliberately nonzero."""

import csv
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from test_log_flight import app  # same real/ import path as the logger tests
import analyze_step as analysis


def fixture(folder, mode="pid", yaw=90):
    folder.mkdir(exist_ok=True)
    meta = {"status": "completed", "arguments": {"step": [.5, 3], "lighthouse": True},
            "flight_origin": {"x_m": 2, "y_m": -3, "z_m": -.4, "yaw_deg": yaw},
            "horizontal": {"mode": mode, "lqr_limit_deg": 10},
            "parameters_active": {"posCtlPid": {"rLimit": "10", "pLimit": "10"}}}
    (folder/"meta.json").write_text(json.dumps(meta))
    c, s = np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))
    def world(x, y):
        return 2 + c*x - s*y, -3 + s*x + c*y

    stamps = np.arange(0, 711) / 100
    pose, attitude, setpoints = [], [], []
    for t in stamps:
        leg = "settle" if t < 1 else "step_out" if t < 4 else "step_back" if t < 7 else "landing"
        start = 1 if t < 4 else 4
        phase_t = round(t-start, 2)
        sign = 1 if t < 4 else -1
        # Ramp from 0 to the target over 1 s, overshoot 10%, then settle.
        progress = np.interp(phase_t, [0, 1, 1.2, 1.4], [0, 1, 1.1, 1])
        actual_x = (0 if sign > 0 else .5) + sign * .5 * progress
        lateral = .04 if .4 <= phase_t < .7 else 0
        # XY position alone satisfies the settling limit before velocity does.
        speed = sign * .5 if 0 <= phase_t < 1.5 else 0
        pose.append((t, *world(actual_x, lateral), c*speed, s*speed))
        cmd_roll = 10 if .5 <= phase_t < 1 else 0
        attitude.append((t, -6, 7, cmd_roll, -2))
        target = .5 if leg == "step_out" else 0
        setpoints.append((t, leg, *world(target, 0), .2, yaw))
    for name, fields, rows in [
            ("pos_vel", ["host_elapsed_s", *("stateEstimate."+n for n in ("x","y","vx","vy"))], pose),
            ("attitude", ["host_elapsed_s","stateEstimate.roll","stateEstimate.pitch",*app.ATTITUDE_COMMANDS], attitude),
            ("setpoints", ["host_elapsed_s","phase","x_m","y_m","z_m","yaw_deg"], setpoints)]:
        with (folder/(name+".csv")).open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(fields)
            writer.writerows(rows)


class AnalyzeStepTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)
        self.run_dir = self.path/"pid_r1"
        fixture(self.run_dir)

    def test_both_legs_metrics_in_rotated_takeoff_frame(self):
        result = analysis.analyze(self.run_dir)
        for leg in result["measured"]:
            for key, value in (("overshoot_cm",5),("overshoot_pct",10),("settling_s",1.5),
                               ("rise_s",.8),("limit_s",.5),("lateral_cm",4)):
                self.assertAlmostEqual(leg[key], value, places=6, msg=key)
            np.testing.assert_allclose(leg["command"], (10,2))
            np.testing.assert_allclose(leg["actual"], (6,7))

    def test_multi_flight_cli_writes_plot_and_model_columns(self):
        other = self.path/"lqr_r1"
        fixture(other, mode="lqr", yaw=-134)
        output, stdout = self.path/"comparison.png", io.StringIO()
        with redirect_stdout(stdout):
            analysis.main([str(self.run_dir), str(other), "--plot", str(output)])
        self.assertEqual(output.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")
        self.assertIn("11.58 / 2.521 / 10.00", stdout.getvalue())
        self.assertIn("8.09 / 2.539 / 7.32", stdout.getvalue())
        self.assertIn("1.3 / 2.3", stdout.getvalue())
        self.assertEqual(stdout.getvalue().count(" | back | "), 2)

    def test_failure_to_reach_or_hold_does_not_report_a_time(self):
        t = np.arange(31) / 10
        attitude = np.column_stack((t, np.zeros((len(t), 4))))
        pos = attitude.copy()
        pos[:,1] = np.minimum(.4, t)
        m = analysis.measure_leg(pos, attitude, 0, 3, 0, .5, (10,10))
        self.assertIsNone(m["settling_s"])
        self.assertIsNone(m["rise_s"])
        self.assertEqual(m["overshoot_cm"], 0)
        # One late excursion leaves less than a second of good samples.
        pos[:,1] = .5
        pos[23,3] = .10
        m = analysis.measure_leg(pos, attitude, 0, 3, 0, .5, (10,10))
        self.assertIsNone(m["settling_s"])

    def test_irregular_intervals_and_distinct_axis_limits(self):
        t = np.array([0, .13, .4, .77, 1.1, 1.4])
        pos = np.column_stack((t, np.zeros((len(t), 4))))
        a = pos.copy()
        a[1:3,4] = -9.0  # below the pitch limit
        a[2:4,3] = 7.0   # exactly at the roll limit from t=.4 to t=1.1
        m = analysis.measure_leg(pos, a, .13, 1.4, 0, .5, (7,10))
        self.assertAlmostEqual(m["limit_s"], .7)

    def test_rejects_incomplete_or_corrupt_reference(self):
        with (self.run_dir/"setpoints.csv").open() as f:
            text = f.read()
        (self.run_dir/"setpoints.csv").write_text(text.replace("step_out,2.0,-2.5", "step_out,2.0,-2.0"))
        with self.assertRaisesRegex(ValueError, "setpoint disagrees"):
            analysis.analyze(self.run_dir)
        (self.run_dir/"meta.json").write_text('{"status":"interrupted"}')
        with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
            analysis.main([str(self.run_dir)])
        self.assertFalse((self.run_dir/"step_response.png").exists())
        sparse = np.array([[0,0],[.1,1],[1.1,1]])
        with self.assertRaisesRegex(ValueError, "gap"):
            analysis.hold_samples(sparse, 0, 1.1, True)
