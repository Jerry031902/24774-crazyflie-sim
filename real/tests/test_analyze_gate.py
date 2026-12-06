"""Synthetic telemetry for the preregistered flow-gate comparison. No radio."""

import contextlib
import csv
import io
import json
import math
from pathlib import Path
from statistics import stdev
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import analyze_gate as a


# Device milliseconds, phase, forward, lateral, Z relative to the takeoff mark, ToF mm.
PROFILE = [
    (0, "measure_origin", 0, 0, 0, 30), (50, "measure_origin", 0, 0, 0, 30),
    (100, "takeoff", 0, 0, .10, 130), (150, "takeoff", 0, 0, .65, 680),
    (200, "settle", 0, 0, .72, 750), (250, "hover", 0, 0, .59, 620),
    (300, "hover", .04, .02, .61, 640), (350, "shuttle_out", .25, .03, .80, 830),
    (400, "hold_far", .75, .04, .60, 630), (450, "shuttle_back", .50, -.08, .60, 630),
    (500, "hold_home", 0, 0, .60, 630), (550, "landing", 0, 0, .20, 230),
    (600, "landing", .03, .04, .05, 80), (650, "landing", .06, .08, .01, 38),
    (700, "landing", .07, .10, .01, 35), (750, "landing", .09, .13, .00, 30),
    (800, "post_landing", .11, .14, .00, 31),
]


def make_folder(root, name="run", mode=2, *, when="01", surface="normal_floor", status="completed", torn=False):
    folder = root / name
    folder.mkdir()
    settings = {"flowGate.enable": {"active_readback": mode}, "flowGate.threshold": {"active_readback": 9}}
    meta = {"start_time_utc": f"2026-12-06T15:{when}:00+00:00", "status": status,
            "arguments": {"height": .6, "shuttle": [1, 3], "speed": .3, "duration": 0,
                          "note": "surface=" + surface, "nis": True},
            "flow_gate": {"parameters": settings},
            "flight_origin": {"x_m": 2, "y_m": -3, "z_m": .1, "yaw_deg": 90}}
    (folder / "meta.json").write_text(json.dumps(meta))
    for block, fields in a.COLUMNS.items():
        with (folder / (block + ".csv")).open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["timestamp_unwrapped_ms", "host_elapsed_s", "phase", *fields])
            for i, (ms, phase, forward, lateral, dz, tof) in enumerate(PROFILE):
                if block == "pos_vel":
                    values = [2 - lateral, -3 + forward, .1 + dz]
                elif block == "attitude":
                    values = [i - 5, -2 * i, 4 - i * .01]
                elif block == "flow_motor":
                    values = [0x30 if ms in (150, 400, 700) else 0xb0, 10 + i, tof]
                else:
                    # Both axes exceed 9 at 150 ms. The value 9 at 250 ms is not an outlier.
                    nx = float("nan") if ms < 100 else {150: 11, 250: 9, 350: 12}.get(ms, 1)
                    ny = 10 if ms in (150, 400) else nx if ms < 100 else 1
                    v2 = mode == 2
                    values = [nx, ny, int(v2 and ms in (350, 400)), 0,
                              int(v2 and ms >= 150), int(v2 and ms >= 400), int(v2 and ms >= 350), 0]
                    if torn and ms == 350:
                        values[fields.index("flowGate.stateY")] = 1  # RECOVERY while entryY still reads zero.
                # Different host delays per block; all measurements share the device clock.
                writer.writerow([ms, ms / 1000 + (.26 if block == "flow_motor" else .01), phase, *values])
    return folder


class AnalyzeGateTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_phase_groups_and_frozen_outlier_definition(self):
        for mode in (0, 2):
            run = a.analyze(make_folder(self.root, str(mode), mode))
            m = run["metrics"]
            self.assertEqual(m["near ground / valid Flow snapshots (0xB0)"], 5)
            self.assertAlmostEqual(m["near ground / 0x30 fraction"], 2 / 7)
            self.assertEqual(m["takeoff / NIS outlier snapshots (X or Y > 9)"], 1)
            self.assertEqual(m["landing / NIS outlier snapshots (X or Y > 9)"], 0)
            self.assertEqual(m["air / NIS outlier snapshots (X or Y > 9)"], 2)
            self.assertEqual(m["near ground / X rejections"], int(mode == 2))
            self.assertEqual(m["air / Y rejections"], int(mode == 2))
            self.assertEqual(m["air / X forced events"], int(mode == 2))
            self.assertEqual(m["air / X re-arm events"], int(mode == 2))
            self.assertAlmostEqual(m["air / X RECOVERY time (s, observed)"], .1 if mode == 2 else 0)

    def test_quality_metrics_and_tof_touchdown_proxy(self):
        run = a.analyze(make_folder(self.root, status="interrupted"))
        m = run["metrics"]
        self.assertEqual(m["logger completed (1/0)"], 0)
        self.assertAlmostEqual(m["takeoff+settle peak Z minus target (m)"], .12)
        self.assertAlmostEqual(m["hover X range (m)"], .02)
        self.assertAlmostEqual(m["hover Y range (m)"], .04)
        self.assertAlmostEqual(m["hover Z SD (m)"], stdev((.59, .61)))
        self.assertAlmostEqual(m["hover roll SD (deg)"], stdev((0, 1)))
        self.assertAlmostEqual(m["shuttle pitch SD (deg)"], stdev((-14, -16, -18, -20)))
        self.assertAlmostEqual(m["shuttle max |lateral| (m)"], .08)
        self.assertEqual(m["takeoff max |roll| (deg)"], 3)
        self.assertEqual(m["takeoff max |pitch| (deg)"], 6)
        self.assertEqual(m["landing max |pitch| (deg)"], 30)
        self.assertAlmostEqual(m["landing XY displacement to ToF touchdown (m)"], .10)
        self.assertAlmostEqual(m["minimum battery (V)"], 3.84)

    def test_height_peak_can_occur_before_settle(self):
        folder = make_folder(self.root)
        meta = json.loads((folder / "meta.json").read_text())
        blocks = a.read_blocks(folder)
        takeoff = next(row for row in blocks["pos_vel"] if row.phase == "takeoff")
        takeoff.data["stateEstimate.z"] = .85  # World target is .70 m, later settle peaks at .82 m.
        pos = a.Position(blocks["pos_vel"], meta["flight_origin"])
        metrics = a.flight_quality(meta, blocks, pos)
        self.assertAlmostEqual(metrics["takeoff+settle peak Z minus target (m)"], .15)

    def test_paper_boundaries_project_device_time_and_split_counts(self):
        run = a.analyze(make_folder(self.root), (.25, .75))
        m = run["metrics"]
        self.assertEqual(m["on-paper / valid Flow snapshots (0xB0)"], 2)
        self.assertAlmostEqual(m["on-paper / 0x30 fraction"], 1 / 3)
        self.assertEqual(m["on-paper / NIS outlier snapshots (X or Y > 9)"], 2)
        self.assertEqual(m["off-paper / NIS outlier snapshots (X or Y > 9)"], 0)
        self.assertEqual(m["on-paper / min SQUAL"], 17)
        self.assertEqual(m["on-paper / mean SQUAL"], 18)
        self.assertEqual(m["on-paper / Y rejections"], 1)
        self.assertEqual(m["air nis snapshots with unknown paper position"], 0)

    def test_recovery_cycles_between_packets_and_reset_do_not_fabricate_counts(self):
        def row(t, state, rej, entry):
            values = dict(zip((*a.NIS, *a.STATES, *a.REJECTS, *a.ENTRIES),
                              (15, 0, state, 0, rej, 0, entry, 0)))
            return a.Sample(t, "hover", values)
        rows = [row(0, 0, 8, 0), row(.1, 0, 11, 2), row(.2, 1, 12, 3),
                row(.3, 0, 0, 0), row(1.3, 1, 1, 1), row(2.3, 0, 1, 1)]
        intervals, skipped, inconsistent = a.gate_intervals(rows)
        metrics = a.selection_metrics([], rows, intervals, lambda _: True)
        self.assertEqual((skipped, inconsistent), (1, 0))
        self.assertEqual(metrics["X rejections"], 5)
        self.assertEqual(metrics["X forced events"], 4)
        self.assertEqual(metrics["X re-arm events"], 3)
        self.assertEqual(metrics["X RECOVERY time (s, observed)"], 0)
        self.assertIsNone(metrics["0x30 fraction"])

    def test_paper_does_not_extrapolate_across_radio_gaps_or_missing_pose(self):
        src = make_folder(self.root)
        path = src / "pos_vel.csv"
        rows = path.read_text().splitlines()
        path.write_text("\n".join([rows[0], rows[1], rows[-1]]) + "\n")
        m = a.analyze(src, (.25, .75))["metrics"]
        self.assertIsNone(m["on-paper / mean SQUAL"])
        self.assertIsNone(m["off-paper / mean SQUAL"])
        self.assertEqual(m["air nis snapshots with unknown paper position"], 7)

    def test_shared_device_timeline_preserves_a_wrap_between_first_packets(self):
        folder = make_folder(self.root)
        for name in a.COLUMNS:
            path = folder / (name + ".csv")
            with path.open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            for r in rows:
                r["timestamp_unwrapped_ms"] = a.CLOCK_MODULUS - 50 + int(r["timestamp_unwrapped_ms"])
            if name == "nis":
                rows = rows[2:]  # This independent stream first unwraps AFTER the counter rollover.
                for r in rows:
                    r["timestamp_unwrapped_ms"] -= a.CLOCK_MODULUS
            with path.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
        run = a.analyze(folder, (.25, .75))
        self.assertAlmostEqual(run["nis"][0].t, .1)
        self.assertEqual(run["metrics"]["on-paper / Y rejections"], 1)

    def test_touchdown_needs_airborne_history_and_sustained_valid_ground_readings(self):
        def flow(t, phase, mm):
            return a.Sample(t, phase, {"range.zrange": mm})
        samples = [flow(0, "measure_origin", 30), flow(.1, "takeoff", 200), flow(.2, "landing", 36),
                   flow(.25, "landing", 0), flow(.3, "landing", 36), flow(.35, "landing", 35)]
        self.assertIsNone(a.touchdown_time(samples))
        self.assertIsNone(a.touchdown_time(samples[1:] + [flow(.40, "landing", 36)]))
        self.assertIsNone(a.touchdown_time(samples[:1] + samples[2:] + [flow(.40, "landing", 36)]))
        self.assertAlmostEqual(a.touchdown_time(samples + [flow(.4, "landing", 36)]), .3)
        self.assertIsNone(a.touchdown_time([samples[0], flow(.1, "takeoff", 8190),
                                            *samples[2:], flow(.4, "landing", 36)]))

    def test_legacy_nis_requires_evidence_of_flow_only_fusion(self):
        folder = make_folder(self.root)
        path = folder / "meta.json"
        meta = json.loads(path.read_text())
        del meta["flow_gate"]
        active = {"deck": {"bcLighthouse4": "1", "bcFlow2": "1"},
                  "motion": {"disable": "0"}, "flowGate": {"enable": "0", "threshold": "9"}}
        meta["parameters_active"] = active
        path.write_text(json.dumps(meta))
        with self.assertRaisesRegex(ValueError, "Flow-only"):
            a.analyze(folder)
        active["deck"]["bcLighthouse4"] = "0"
        path.write_text(json.dumps(meta))
        self.assertEqual(a.analyze(folder)["mode"], 0)

    def test_abort_without_files_is_listed_with_unknown_mode_and_unavailable_metrics(self):
        folder = make_folder(self.root)
        for name in a.COLUMNS:
            (folder / (name + ".csv")).unlink()
        path = folder / "meta.json"
        meta = json.loads(path.read_text())
        meta.update(status="failed", flow_gate={"parameters": {"flowGate.enable": {"active_readback": None},
                                                               "flowGate.threshold": {"active_readback": None}}})
        path.write_text(json.dumps(meta))
        run = a.analyze(folder)
        self.assertIsNone(run["mode"])
        self.assertIsNone(run["metrics"]["near ground / X rejections"])
        self.assertEqual(run["metrics"]["logger completed (1/0)"], 0)

    def test_repeat_spread_and_mean_difference_are_numeric_and_signed(self):
        runs = [dict(mode=m, metrics={"n": n}) for m, n in ((0, 6), (2, 2), (0, 10), (2, 4))]
        self.assertEqual(a.repeat_stats(runs, "n"), (4, 2, -5))
        self.assertEqual(a.repeat_stats(runs[:2], "n"), (None, None, -4))
        runs[0]["metrics"]["n"] = None
        self.assertEqual(a.repeat_stats(runs, "n"), (None, 2, None))

    def test_cli_orders_flights_separates_surfaces_and_writes_one_plot_per_input(self):
        first = make_folder(self.root, "first", 0, when="01")
        second = make_folder(self.root, "second", 2, when="02", torn=True)
        paper = make_folder(self.root, "paper", 2, when="03", surface="matte_paper")
        dest = self.root / "plots"
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            a.main([str(second), str(paper), str(first), "--paper", ".25,.75", "--out", str(dest)])
        message = output.getvalue()
        self.assertIn("first [gate 0] | second [gate 2]", message)
        self.assertIn("first: logger completed, skipped reset/saturated intervals 0, inconsistent intervals 0", message)
        self.assertIn("second: logger completed, skipped reset/saturated intervals 0, inconsistent intervals 1", message)
        metrics = a.analyze(second)["metrics"]
        self.assertEqual(metrics["air / X forced events"], 0)  # The torn interval is excluded for both axes.
        self.assertEqual(metrics["air / Y rejections"], 1)  # Later consistent intervals still count.
        self.assertIn("surface matte_paper", message)
        self.assertIn("cannot be attributed", message)
        self.assertEqual(sorted(p.name for p in dest.glob("*.png")),
                         ["01_first_nis.png", "02_second_nis.png", "03_paper_nis.png"])
        self.assertTrue(all(p.stat().st_size > 1000 for p in dest.glob("*.png")))
        for invalid in ("1,0", "0,nan", "nan,1", ".1,.3,.4"):
            with self.assertRaises(a.argparse.ArgumentTypeError):
                a.paper_bounds(invalid)


if __name__ == "__main__":
    unittest.main()
