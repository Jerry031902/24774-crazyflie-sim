"""Horizontal demo tests using the existing fake radio and virtual flight clock."""

from contextlib import redirect_stderr
import csv
import io
from pathlib import Path
from types import SimpleNamespace
import struct
import tempfile
import unittest

from cflib.utils.callbacks import Caller
from test_lighthouse_logging import RadioBench
from test_log_flight import app


EXTRA = {"hlqr." + k: "uint8_t" for k in ("enabled", "mode", "saturated")}
EXTRA.update({"hlqr." + k: "uint32_t" for k in ("updates", "dtUs", "execUs", "maxExecUs")})
EXTRA.update({k: "float" for k in ("hlqr.rollRef", "hlqr.pitchRef", "controller.roll", "controller.pitch")})


def bench():
    b = RadioBench()
    b.cf.param.values.update(hlqr={"enable": "0", "brake": "0"}, posCtlPid={"rLimit": "18", "pLimit": "24"})
    b.param_toc.update(("hlqr.enable", "hlqr.brake", *app.PID_LIMITS))
    # Replicate downloaded entries (including IDs), in addition to the existing lookup API.
    def table(types, param=False):
        groups = {}
        for i, (name, ctype) in enumerate(sorted(types.items())):
            group, field = name.split(".")
            entry = SimpleNamespace(ident=i, ctype=ctype)
            if param:
                entry.access = 1
            groups.setdefault(group, {})[field] = entry
        return groups
    base_log = b.cf.log.toc.get_element_by_complete_name
    types = {n: base_log(n).ctype for block in {**app.LOG_BLOCKS, **app.RANGER_LOG_BLOCK,
             **app.NIS_LOG_BLOCK, **app.LIGHTHOUSE_LOG_BLOCK}.values() for n in block}
    b.cf.log.toc.toc = table({**types, **EXTRA})
    b.cf.param.toc.toc = table({n: "float" if n in app.PID_LIMITS else "uint8_t" for n in b.param_toc}, True)

    def lookup(name):
        if name in b.missing_logs:
            return None
        group, field = name.split(".")
        return b.cf.log.toc.toc.get(group, {}).get(field)
    b.cf.log.toc.get_element_by_complete_name = lookup
    return b


class HorizontalDemoTests(unittest.TestCase):
    def setUp(self):
        self.b = bench()
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)

    def run_flight(self, *flags):
        return self.b.run(self.path, ["--lighthouse", "--height", ".2", "--duration", ".1", *flags])

    def test_cli_limits_and_exclusive_trajectories(self):
        def parse(*args):
            return app.parse_args(["--name", "test", "--height", ".6", *args])
        self.assertEqual(parse("--step", ".5").step, (.5, 5))
        self.assertEqual(parse("--step=-.5,2", "--duration", "0").step, (-.5, 2))
        self.assertEqual(parse("--pid-limit-deg", "30").pid_limit_deg, 30)
        for flags in (["--step", "0"], ["--step", "inf"], ["--step", ".5,nan"],
                      ["--step", ".5,0"], ["--step", ".5,121"], ["--step", "1,1,1"],
                      ["--step", "1.501"], ["--height", "0", "--step", ".5"],
                      ["--step", ".5", "--shuttle", "1,2"], ["--horizontal", "off"],
                      *(["--pid-limit-deg", n] for n in ("0", "-1", "30.1", "nan", "inf", "1e-100"))):
            with self.subTest(flags=flags), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse(*flags)

    def test_hover_read_replies_and_restore_after_disarm(self):
        code, m = self.run_flight("--horizontal", "lqr", "--pid-limit-deg", "10.1")
        self.assertEqual(code, 0, m)
        self.assertEqual((m["horizontal"]["mode"], len(m["firmware_toc_sha256"])), ("lqr", 64))
        params = m["horizontal"]["parameters"]
        for n, original in zip(app.PID_LIMITS, (18, 24)):
            self.assertEqual(params[n]["before"], original)
            self.assertAlmostEqual(params[n]["active_readback"], 10.1, places=5)
            self.assertEqual(params[n]["after_readback"], original)
        self.assertEqual(params["hlqr.enable"], dict(before=0, requested=1, active_readback=1, after_readback=0))
        trace = self.b.trace
        self.assertLess(trace.index(("read", "hlqr.enable", "1")), trace.index(("arm", True)))
        self.assertLess(trace.index(("arm", False)), trace.index(("write", "hlqr.enable", "0")))
        self.assertEqual({n for k in ("hlqr", "hlqr_timing") for n in m["log_blocks"][k]},
                         {n for n in EXTRA if n.startswith("hlqr.")})
        for k, length, period in (("hlqr", 15, 20), ("hlqr_timing", 12, 100), ("attitude", 24, 10)):
            self.assertEqual((m["logging"][k]["payload_bytes"], m["logging"][k]["period_ms"]), (length, period))
        self.assertEqual(m["requested_log_packets_s"], 490)
        for n in app.ATTITUDE_COMMANDS:
            self.assertIn(n, m["log_blocks"]["attitude"])

    def test_slower_requested_period_is_used_for_horizontal_logging(self):
        code, meta = self.b.run(self.path, ["--lighthouse", "--horizontal", "lqr",
                                            "--period", "50", "--duration", "0.2"])
        self.assertEqual(code, 0, meta)
        for name in ("hlqr", "imu", "flow_motor", "attitude"):
            self.assertEqual(meta["logging"][name]["period_ms"], 50, name)
        self.assertEqual(meta["logging"]["hlqr_timing"]["period_ms"], 100)
        self.assertEqual(meta["requested_log_packets_s"], 140)

    def test_pid_disables_previously_enabled_lqr_and_leaves_original_limits(self):
        self.b.cf.param.values["hlqr"]["enable"] = "1"
        code, m = self.run_flight("--horizontal", "pid")
        self.assertEqual(code, 0, m)
        self.assertEqual(m["horizontal"]["parameters"]["hlqr.enable"],
                         dict(before=1, requested=0, active_readback=0, after_readback=0))
        self.assertFalse(any(op[0] == "write" and op[1] in app.PID_LIMITS for op in self.b.trace))
        for n in app.PID_LIMITS:
            p = m["horizontal"]["parameters"][n]
            self.assertIsNone(p["requested"])
            self.assertEqual(p["active_readback"], p["after_readback"])

    def test_limit_only_works_without_lqr_param(self):
        self.b.param_toc.remove("hlqr.enable")
        code, m = self.b.run(self.path, ["--duration", ".1", "--pid-limit-deg", "12"])
        self.assertEqual(code, 0, m)
        self.assertNotIn("hlqr", m["log_blocks"])
        self.assertEqual(m["horizontal"]["parameters"]["posCtlPid.pLimit"]["after_readback"], 24)
        self.assertFalse(any(op[0] == "arm" for op in self.b.trace))

    def test_missing_fields_in_static_and_flight_before_writes_or_arming(self):
        for height in ("0", ".2"):
            b = bench()
            b.param_toc.difference_update(("hlqr.enable", "posCtlPid.rLimit"))
            b.missing_logs.update(("hlqr.execUs", "controller.pitch"))
            code, m = b.run(self.path, ["--lighthouse", "--horizontal", "lqr", "--height", height])
            self.assertEqual(code, 1, m)
            for field in ("hlqr.enable", "posCtlPid.rLimit", "hlqr.execUs", "controller.pitch"):
                self.assertIn(field, m["error"])
            self.assertFalse(any(op[0] in ("write", "arm") for op in b.trace))

    def test_device_toc_crcs_are_observed_on_connect_without_an_extra_request(self):
        from cflib.crtp.crtpstack import CRTPPort
        cf = SimpleNamespace(connected=Caller(), connection_failed=Caller(), packet_received=Caller(),
                             param=SimpleNamespace(is_updated=True))
        def handshake(uri):
            for port, channel, data in (
                    (CRTPPort.PARAM, 0, struct.pack("<BHI", 3, 342, 0x12345678)),
                    (CRTPPort.LOGGING, 0, struct.pack("<BBI", 1, 5, 0xfedcba98) + b"xx"),
                    (CRTPPort.PARAM, 1, b"\\x03" * 8)):
                cf.packet_received.call(SimpleNamespace(port=port, channel=channel, data=data))
            cf.connected.call(uri)
        cf.open_link = handshake
        result = {}
        app.connect(cf, "mock", result)
        self.assertEqual(result, {"PARAM": "12345678", "LOG": "fedcba98"})
        self.assertEqual(cf.packet_received.callbacks, [])

    def test_toc_hash_order_independent_and_sensitive_to_actual_type(self):
        flags = app.parse_args(["--name", "x", "--horizontal", "lqr"])
        old = app.horizontal_toc(self.b.cf, flags)
        toc = self.b.cf.log.toc
        toc.toc = dict(reversed(list(toc.toc.items())))
        self.assertEqual(app.horizontal_toc(self.b.cf, flags), old)
        toc.toc["hlqr"]["execUs"].ctype = "float"
        self.assertNotEqual(app.horizontal_toc(self.b.cf, flags), old)

    def test_step_is_an_absolute_jump_in_measured_heading_then_returns_and_lands(self):
        code, m = self.run_flight("--horizontal", "pid", "--step", ".5")
        self.assertEqual(code, 0, m)
        phases = [e["phase"] for e in m["events"]]
        self.assertEqual(phases[phases.index("settle"):phases.index("post_landing")],
                         ["settle", "step_out", "step_back", "landing", "landing"])
        with (self.path/"setpoints.csv").open() as f:
            rows = list(csv.DictReader(f))
        for phase, y in (("step_out", -2.5), ("step_back", -3)):
            hold = [r for r in rows if r["phase"] == phase]
            for row in hold:
                for key, value in (("x_m", 2), ("y_m", y), ("z_m", -.2), ("yaw_deg", 90)):
                    self.assertAlmostEqual(float(row[key]), value)
            self.assertAlmostEqual(float(hold[-1]["host_elapsed_s"]) - float(hold[0]["host_elapsed_s"]),
                                   5, delta=.021)

    def test_step_alone_and_negative_fence(self):
        self.b.cf.param.values["kalman"] = {k:"0" for k in self.b.cf.param.values["kalman"]}
        self.b.pose = (0, 0, 0, 90)
        code, m = self.b.run(self.path, ["--height", ".2", "--duration", "0", "--step=-.5,.2"])
        self.assertEqual(code, 0, m)
        self.assertNotIn("hlqr", m["log_blocks"])
        self.assertIn("controller.roll", m["log_blocks"]["attitude"])
        o = app.FlightOrigin(yaw_deg=90)
        def sample(y):
            return {"stateEstimate.x":0, "stateEstimate.y":y, "stateEstimate.z":.2}
        o.check_fence(sample(-.99), -.5, .2)
        with self.assertRaisesRegex(app.LoggingError, "geofence"):
            o.check_fence(sample(.51), -.5, .2)

    def test_geofence_abort_lands_in_place_then_resets_controller(self):
        def displace(block, data):
            if block == "pos_vel" and self.b.pose[1] > -2.7:
                data["stateEstimate.y"] = -1.98  # origin -3 + target .5 + margin .5
        self.b.adjust_sample = displace
        code, m = self.run_flight("--step", ".5,.2", "--horizontal", "lqr", "--pid-limit-deg", "10")
        self.assertEqual(code, 1, m)
        self.assertIn("geofence", m["error"])
        with (self.path/"setpoints.csv").open() as file:
            rows = [r for r in csv.DictReader(file) if r["phase"] == "landing"]
        self.assertAlmostEqual(float(rows[0]["y_m"]), -1.98)
        self.assertEqual(m["horizontal"]["parameters"]["hlqr.enable"]["after_readback"], 0)
        self.assertEqual(self.b.cf.param.values["posCtlPid"], {"rLimit":"18.0", "pLimit":"24.0"})

    def test_ctrl_c_in_air_restores_independent_limits_and_pid(self):
        sent = self.b.command
        def interrupt(*pose):
            sent(*pose)
            if pose[1] > -2.7:
                self.b.cf.commander.send_position_setpoint.side_effect = sent
                raise KeyboardInterrupt()
        self.b.cf.commander.send_position_setpoint.side_effect = interrupt
        code, m = self.run_flight("--horizontal", "lqr", "--pid-limit-deg", "10", "--step", ".5,.2")
        self.assertEqual(code, 130, m)
        self.assertIn(("arm", False), self.b.trace)
        self.assertEqual([m["horizontal"]["parameters"][n]["after_readback"]
                          for n in ("hlqr.enable", *app.PID_LIMITS)], [0, 18, 24])

    def test_rejected_readback_and_interrupted_setup_restore_before_any_arm(self):
        for problem in ("bad_value", "interrupt"):
            b = bench()
            b.cf.param.values["hlqr"]["enable"] = "1"
            if problem == "bad_value":
                b.on_read = lambda n,v: "6" if n == "posCtlPid.pLimit" and float(v) == 10 else v
            else:
                def interrupt(n, value):
                    if n == "posCtlPid.pLimit" and float(value) == 10:
                        raise KeyboardInterrupt()
                b.on_write = interrupt
            code, m = b.run(self.path, ["--height", ".2", "--lighthouse", "--horizontal", "lqr",
                                        "--pid-limit-deg", "10"])
            self.assertEqual(code, 1 if problem == "bad_value" else 130, m)
            self.assertNotIn(("arm", True), b.trace)
            self.assertEqual([m["horizontal"]["parameters"][n]["after_readback"]
                              for n in ("hlqr.enable", *app.PID_LIMITS)], [0,18,24])

    def test_earlier_deck_preflight_abort_restores_previously_enabled_lqr(self):
        self.b.cf.param.values["hlqr"]["enable"] = "1"
        self.b.cf.param.values["deck"]["bcFlow2"] = "0"
        code, m = self.run_flight("--horizontal", "lqr", "--pid-limit-deg", "10")
        self.assertEqual(code, 1, m)
        self.assertIn("bcFlow2", m["error"])
        field = m["horizontal"]["parameters"]["hlqr.enable"]
        self.assertEqual((field["before"], field["active_readback"], field["after_readback"]), (1, None, 0))
        self.assertNotIn(("arm", True), self.b.trace)
        self.assertFalse(any(op[0] == "write" and op[1] in app.PID_LIMITS for op in self.b.trace))

    def test_cleanup_failure_reports_name_and_still_restores_other_axis(self):
        def read(n, value):
            if n == "posCtlPid.rLimit" and value == "18.0":
                return "7"
            return value
        self.b.on_read = read
        code, m = self.run_flight("--horizontal", "lqr", "--pid-limit-deg", "10")
        self.assertEqual(code, 1, m)
        p = m["horizontal"]["parameters"]
        self.assertIn("restore_error", p["posCtlPid.rLimit"])
        self.assertIsNone(p["posCtlPid.rLimit"]["after_readback"])
        self.assertEqual(p["posCtlPid.pLimit"]["after_readback"], 24)
        self.assertEqual(p["hlqr.enable"]["after_readback"], 0)
