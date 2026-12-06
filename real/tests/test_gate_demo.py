"""Exercise flow-only gate setup and cleanup with synthetic radio callbacks."""

from contextlib import redirect_stderr
import csv
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from test_lighthouse_logging import RadioBench
from test_horizontal_demo import bench as horizontal_bench
from test_log_flight import app


def flow_bench(original=1, *, horizontal=False):
    b = horizontal_bench() if horizontal else RadioBench()
    b.cf.param.values["deck"]["bcLighthouse4"] = "0"
    for name in ("initialX", "initialY", "initialZ", "initialYaw"):
        b.cf.param.values["kalman"][name] = "0"
    b.cf.param.values["flowGate"]["enable"] = str(original)
    b.pose = (1.0, -0.8, 0.03, 90.0)
    return b


class FlowGateTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.b = flow_bench()

    def run_gate(self, *flags, mode=2, height=0):
        return self.b.run(self.path, ["--height", str(height), "--duration", ".1", "--flow-gate", str(mode), *flags])

    def test_cli_both_modes_imply_nis_and_lighthouse_is_incompatible(self):
        for mode in (0, 2):
            args = app.parse_args(["--name", "x", "--flow-gate", str(mode)])
            self.assertTrue(args.nis)
            self.assertEqual(args.flow_gate, mode)
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                app.parse_args(["--name", "x", "--flow-gate", str(mode), "--lighthouse"])
        for mode in ("-1", "1", "3"):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                app.parse_args(["--name", "x", "--flow-gate", mode])

    def test_missing_toc_is_reported_together_before_any_write_or_arm(self):
        params = {"deck.bcLighthouse4", "motion.disable", "firmware.revision0",
                  *("flowGate." + k for k in app.GATE_PARAMS)}
        logs = set(app.NIS_LOG_BLOCK["nis"])
        for h in (0, .2):
            self.b = flow_bench()
            self.b.param_toc.difference_update(params)
            self.b.missing_logs.update(logs)
            code, meta = self.run_gate(height=h)
            self.assertEqual(code, 1)
            for name in params | logs:
                self.assertIn(name, meta["error"])
            self.assertFalse(self.b.trace)

    def test_physical_guards_use_device_replies_even_with_other_flags(self):
        for name, bad in (("deck.bcLighthouse4", "1"), ("deck.bcFlow2", "0"), ("motion.disable", "1")):
            for h in (0, .2):
                self.b = flow_bench(horizontal=True)
                self.b.on_read = lambda key, cached: bad if key == name else cached
                code, meta = self.run_gate("--horizontal", "pid", height=h)
                self.assertEqual(code, 1)
                self.assertIn(name, meta["error"])
                self.assertTrue(all(op[0] == "read" for op in self.b.trace))

    def test_requested_mode_is_read_back_before_reset_and_restored_after_disarm(self):
        for mode in (0, 2):
            self.b = flow_bench(original=1)
            code, meta = self.run_gate(height=.2, mode=mode)
            self.assertEqual(code, 0, meta)
            trace = self.b.trace
            self.assertLess(trace.index(("read", "flowGate.enable", str(mode))),
                            trace.index(("write", "kalman.resetEstimation", "1")))
            self.assertLess(trace.index(("arm", False)), trace.index(("write", "flowGate.enable", "1")))
            self.assertEqual(meta["arguments"]["flow_gate"], mode)
            self.assertEqual(meta["requested_log_packets_s"], 520)
            self.assertEqual(meta["logging"]["nis"]["payload_bytes"], 26)
            self.assertEqual(meta["flow_gate"]["parameters"]["flowGate.enable"],
                             dict(before=1, requested=mode, active_readback=mode, after_readback=1))
            for key in ("threshold", "maxReject", "recoverK"):
                full = "flowGate." + key
                field = meta["flow_gate"]["parameters"][full]
                self.assertEqual(field["before"], field["active_readback"])
                self.assertEqual(field["before"], field["after_readback"])
                self.assertIsNone(field["requested"])
                self.assertFalse(any(op[:2] == ("write", full) for op in trace))

    def test_static_check_logs_nis_and_restores_without_flight(self):
        code, meta = self.run_gate(mode=0)
        self.assertEqual(code, 0, meta)
        self.assertTrue((self.path / "nis.csv").is_file())
        self.assertFalse((self.path / "setpoints.csv").exists())
        self.assertFalse(any(op[0] == "arm" or op[:2] == ("write", "kalman.resetEstimation") for op in self.b.trace))
        self.assertEqual(self.b.cf.param.values["flowGate"]["enable"], "1")

    def test_running_motors_block_even_a_static_gate_write(self):
        for height in (0, .2):
            self.b = flow_bench(horizontal=True)
            def running(name, data):
                if name == "flow_motor":
                    data["motor.m3"] = 123
            self.b.adjust_sample = running
            code, meta = self.run_gate("--horizontal", "pid", height=height)
            self.assertEqual(code, 1)
            self.assertIn("motor commands", meta["error"])
            self.assertFalse(any(op[0] in ("write", "arm") for op in self.b.trace))

    def test_failed_readback_restores_previous_mode_before_arm(self):
        self.b.on_read = lambda n, v: "0" if n == "flowGate.enable" and v == "2" else v
        code, meta = self.run_gate(height=.2)
        self.assertEqual(code, 1)
        self.assertIn("device read-back 0", meta["error"])
        f = meta["flow_gate"]["parameters"]["flowGate.enable"]
        self.assertEqual((f["before"], f["active_readback"], f["after_readback"]), (1, None, 1))
        self.assertFalse(any(op[0] == "arm" for op in self.b.trace))

    def test_interrupted_gate_write_is_rolled_back(self):
        def interrupt(name, value):
            if (name, value) == ("flowGate.enable", "2"):
                raise KeyboardInterrupt
        self.b.on_write = interrupt
        code, meta = self.run_gate(height=.2)
        self.assertEqual(code, 130)
        self.assertEqual(meta["flow_gate"]["parameters"]["flowGate.enable"]["after_readback"], 1)
        self.assertFalse(any(op[0] == "arm" for op in self.b.trace))

    def test_midflight_ctrl_c_and_logging_error_restore_after_disarm(self):
        for fault, expected in (("interrupt", 130), ("telemetry", 1)):
            self.b = flow_bench()
            fired = []
            def sample(name, data):
                if name == "imu" and self.b.armed and self.b.pose[2] > .10 and not fired:
                    fired.append(True)
                    if fault == "interrupt":
                        raise KeyboardInterrupt
                    data["acc.x"] = float("inf")
            self.b.adjust_sample = sample
            code, meta = self.run_gate(height=.2)
            self.assertTrue(fired)
            self.assertEqual(code, expected)
            self.assertIn("landing", [e["phase"] for e in meta["events"]])
            self.assertLess(self.b.trace.index(("arm", False)), self.b.trace.index(("write", "flowGate.enable", "1")))
            self.assertEqual(meta["flow_gate"]["parameters"]["flowGate.enable"]["after_readback"], 1)

    def test_unconfirmed_restore_is_visible(self):
        self.b.cf.is_connected = lambda: self.b.now < .05
        code, meta = self.run_gate()
        self.assertEqual(code, 1)
        self.assertIn("Link lost", meta["flow_gate"]["restore_error"])
        self.assertIsNone(meta["flow_gate"]["parameters"]["flowGate.enable"]["after_readback"])

    def test_hover_and_shuttle_fence_abort_descends_at_measured_xy(self):
        stream = app.PositionFlight.stream
        for phase, flags, mode in (("hover", [], 0), ("shuttle_out", ["--shuttle", ".7,1"], 2)):
            self.b = flow_bench()
            current = []
            def mark(f, duration, z_at, phase_name, *args, **kwargs):
                current[:] = [phase_name]
                return stream(f, duration, z_at, phase_name, *args, **kwargs)
            def breach(name, data):
                if current == [phase] and name == "pos_vel":
                    data["stateEstimate.x"] = 1.6  # 0.60 m lateral at takeoff yaw 90 deg.
            self.b.adjust_sample = breach
            with patch.object(app.PositionFlight, "stream", mark):
                code, meta = self.run_gate(*flags, mode=mode, height=.2)
            self.assertEqual(code, 1, meta)
            self.assertIn("Flow-only geofence", meta["error"])
            self.assertAlmostEqual(meta["flight_origin"]["x_m"], 1)
            with (self.path / "setpoints.csv").open() as file:
                landing = [r for r in csv.DictReader(file) if r["phase"] == "landing"]
            self.assertTrue(landing)
            self.assertTrue(all(abs(float(r["x_m"]) - 1.6) < 1e-6 for r in landing))
            self.assertAlmostEqual(float(landing[-1]["z_m"]), .03)
            self.assertLess(self.b.trace.index(("arm", False)), self.b.trace.index(("write", "flowGate.enable", "1")))

    def test_shuttle_fence_allows_entire_rotated_leg(self):
        code, meta = self.run_gate("--shuttle", ".7,1", "--speed", ".3", height=.2)
        self.assertEqual(code, 0, meta)
        commands = self.b.cf.commander.send_position_setpoint.call_args_list
        self.assertAlmostEqual(max(call.args[1] for call in commands), -.1)
        self.assertAlmostEqual(commands[-1].args[1], -.8)

    def test_landing_fence_uses_fresh_pose_even_after_command_reaches_ground(self):
        stream = app.PositionFlight.stream
        current = []
        def mark(flight, duration, z_at, phase, monitor=True, forward_at=None):
            current[:] = [phase, monitor]
            return stream(flight, duration, z_at, phase, monitor, forward_at)
        def breach(name, data):
            if name == "pos_vel" and current == ["landing", True] and self.b.pose[2] < .030001:
                data["stateEstimate.x"], data["stateEstimate.z"] = 1.6, .18
        self.b.adjust_sample = breach
        with patch.object(app.PositionFlight, "stream", mark):
            code, meta = self.run_gate(height=.2)
        self.assertEqual(code, 1, meta)
        self.assertIn("Flow-only geofence", meta["error"])
        retry = [c.args for c in self.b.cf.commander.send_position_setpoint.call_args_list if c.args[0] > 1.5]
        self.assertTrue(retry)
        self.assertAlmostEqual(retry[0][2], .18)
        self.assertAlmostEqual(retry[-1][2], .03)

    def test_global_period_twenty_halves_both_snapshot_rates(self):
        code, meta = self.run_gate("--period", "20")
        self.assertEqual(code, 0, meta)
        self.assertEqual(meta["requested_log_packets_s"], 270)
        for name in ("nis", "flow_motor"):
            self.assertEqual(meta["logging"][name]["period_ms"], 20)

    def test_legacy_nis_only_remains_observational(self):
        self.b.cf.param.values["deck"]["bcLighthouse4"] = "1"
        code, meta = self.b.run(self.path, ["--nis", "--height", ".2", "--duration", ".1"])
        self.assertEqual(code, 0, meta)
        self.assertNotIn("flow_gate", meta["arguments"])
        self.assertTrue({"flow_gate", "requested_log_packets_s", "flight_origin"}.isdisjoint(meta))
        self.assertFalse(any(len(op) > 1 and isinstance(op[1], str) and op[1].startswith("flowGate.")
                             for op in self.b.trace))


if __name__ == "__main__":
    unittest.main()
