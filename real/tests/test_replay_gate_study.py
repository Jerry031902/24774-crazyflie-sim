import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import replay_gate_study as study
from flow_faults import FlowFault, FlowFaultConfig
from replay_flights import flow_packets


class StudyTests(unittest.TestCase):
    def test_spike_matches_sim_draws_also_on_invalid_rows_and_keeps_status(self):
        base = 1200
        rows = [dict(timestamp_unwrapped_ms=base+i, **{"motion.deltaX": 85, "motion.deltaY": -80,
                     "motion.motion": 0x30 if i % 20 == 0 else 0xB0, "motion.outlierCount": 0})
                for i in range(-10, 4011, 10)]
        f = SimpleNamespace(flow_rows=rows, start=1000, fault_start=200)
        changed, injected, _ = study.Flight.faults(f, "spike50_dense", 7)
        sim = FlowFault(FlowFaultConfig(kind="spike", seed=7, start_s=0., duration_s=4.,
                                      spike_amplitude=50, spike_probability=.1), 7)
        for before, after in zip(rows, changed):
            t = before["timestamp_unwrapped_ms"]
            clean = np.array([80., -85.])
            xy, _, _, labels = sim.apply(t-base, clean, clean, np.zeros(2))
            self.assertEqual((-after["motion.deltaY"], -after["motion.deltaX"]), tuple(xy))
            self.assertEqual(after["motion.motion"], before["motion.motion"])
            self.assertEqual(t-f.start in injected, bool(labels["fault_active"]))
        enqueued, _, _ = flow_packets(changed, f.start, 2.)
        self.assertGreater(len(injected & enqueued.keys()), 0)
        self.assertGreater(len(injected - enqueued.keys()), 0)

    def test_zero_promotes_invalid_only_inside_half_open_window(self):
        rows = [dict(timestamp_unwrapped_ms=t, **{"motion.deltaX": 4, "motion.deltaY": -2,
                    "motion.motion": 0x30, "motion.outlierCount": 0}) for t in (99,100,4099,4100)]
        f = SimpleNamespace(flow_rows=rows, start=0, fault_start=100)
        changed, injected, _ = study.Flight.faults(f, "zero", 8)
        self.assertEqual(injected, {100,4099})
        self.assertEqual([r["motion.motion"] for r in changed], [0x30,0xB0,0xB0,0x30])
        self.assertEqual([r["motion.deltaX"] for r in changed], [4,0,0,4])
        self.assertIs(changed[0], rows[0])

    def test_station_exclusion_endpoints(self):
        packets = [{"timestamp_unwrapped_ms": 1000,"lighthouse.bsReceive": 1},
                   {"timestamp_unwrapped_ms": 1130,"lighthouse.bsReceive": 3}]
        self.assertEqual(study.station_keep(np.array([799,800,999,1199,1200,1201]), packets).tolist(),
                         [True,False,False,False,False,True])

    def test_rejection_partial_both_and_wall_clock_recovery(self):
        def diag(axis, decision, before="armed", after="armed"):
            return dict(axis=axis, decision=decision, state_before=before, state_after=after)
        audit = study.GateAudit(15,55)
        audit.update(10, [diag("x","forced",after="recovery"),diag("y","accepted")], False)
        audit.update(20, [diag("x","accepted","recovery","recovery"),diag("y","forced",after="recovery")], True)
        audit.update(40, [diag("x","accepted","recovery"),diag("y","accepted","recovery","recovery")], False)
        audit.update(50, [diag("x","rejected"),diag("y","accepted","recovery")], True)
        audit.update(60, [diag("x","rejected"),diag("y","rejected")], False)
        audit.advance(75)
        self.assertEqual((audit.all["recovery_x_ms"],audit.all["recovery_y_ms"],audit.all["recovery_any_ms"]), (30,30,40))
        self.assertEqual(audit.eval["recovery_any_ms"], 35)
        self.assertEqual((audit.all["injected_reject_any"],audit.all["uninjected_reject_both"]), (1,1))
        self.assertEqual((audit.eval["force_x"],audit.eval["force_y"],audit.eval["rearm_x"],audit.eval["rearm_y"]), (0,1,1,1))


if __name__ == "__main__":
    unittest.main()
