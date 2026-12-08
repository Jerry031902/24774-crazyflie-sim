"""Offline integration checks; no Isaac, radio, or aircraft."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from sim.hardware_alignment.native_v5 import NativeV5
from sim.hardware_alignment.reference import metrics


class NativeIntegrationTests(unittest.TestCase):
    def replay(self, direct=False, enabled=False, observe=False):
        nav = NativeV5(enabled)
        outputs = []
        for tick in range(250):
            t = tick*.02
            front = 32767 if t < 1 else max(150., 600-100*(t-1))
            row = nav.step(t, [min(t*.1,.4),0,.1,0,0], [front,32767,32767,32767],
                           tick//5+1, (tick//5)*.1, direct=direct)
            if observe:
                for _ in range(3):nav.diagnostics()
            outputs.append([row[k] for k in ('vx_cmd','vy_cmd','yaw_rate_cmd','nav_mode','nav_phase','sweeps')])
        return np.array(outputs)

    def test_off_matches_unfiltered_firmware_through_obstacle_scan(self):
        np.testing.assert_array_equal(self.replay(), self.replay(direct=True))

    def test_read_only_diagnostics_leave_off_and_on_commands_unchanged(self):
        for enabled in (False,True):
            np.testing.assert_array_equal(self.replay(enabled=enabled),self.replay(enabled=enabled,observe=True))

    def test_on_does_not_modify_fresh_no_return(self):
        nav = NativeV5(True)
        for tick in range(50):
            t = tick*.02
            row = nav.step(t, [t*.1,0,.1,0,0], [32767]*4, tick//5+1, (tick//5)*.1)
            self.assertEqual(row['vx_cmd'], row['vx_nominal'])
            self.assertEqual(row['interventions'], 0)
            self.assertEqual(row['landing_reason'], 0)
            self.assertTrue(math.isinf(row['front_m']))

    def test_close_front_uses_native_zero_forward_and_scan(self):
        nav = NativeV5(True)
        row = nav.step(0, [0,0,.1,0,0], [400,32767,32767,32767], 1, 0)
        self.assertGreater(row['vx_nominal'], 0)
        self.assertEqual(row['vx_cmd'], 0)
        self.assertEqual(row['interventions'], 1)
        self.assertEqual(row['resumes'], 1)
        # Filter does not replace Jerry's lateral / yaw outputs.
        self.assertEqual(row['vy_cmd'], row['vy_nominal'])
        self.assertEqual(row['yaw_rate_cmd'], row['yaw_rate_nominal'])

    def test_stale_age_uses_delivery_not_acquisition_time(self):
        nav = NativeV5(True)
        raw = [32767]*4
        nav.step(0, [0,0,0,0,0], raw, 1, 0)
        row = nav.step(.34, [0,0,0,0,0], raw, 1, 0)
        self.assertEqual(row['landing_reason'], 0)
        row = nav.step(.36, [0,0,0,0,0], raw, 1, 0)
        self.assertEqual(row['landing_reason'], 17)
        self.assertEqual(row['safety_reason'], 3)

    def test_builtin_freeze_keeps_old_packet_age(self):
        nav = NativeV5(True, freeze=True)
        before = nav.step(9.98, [0,0,0,0,0], [32767]*4, 100, 9.9)
        self.assertEqual(before['landing_reason'], 0)
        for i in range(1, 5):
            now = 9.98+i*.1
            row = nav.step(now, [0,0,0,0,0], [32767]*4, 100+i, now)
        self.assertEqual(row['landing_reason'], 17)


class ReferenceTests(unittest.TestCase):
    def test_first_stop_is_not_final_settling_or_full_peak(self):
        t = np.arange(-.1, 4.00001, .02)
        vx = np.where(t < .2, .1, np.where(t < 1., 0., .05))
        x = np.cumsum(vx)*.02
        z = np.full_like(t,.3); zeros = np.zeros_like(t)
        result, _ = metrics(t,x,zeros,z,vx,zeros,zeros)
        self.assertIsNotNone(result['confirmed_below_3cm_s'])
        self.assertEqual(result['final_continuous_stop_s'], 0.)
        self.assertGreater(result['max_forward_travel_m'], result['max_forward_before_stop_confirmation_m'])

    def test_incomplete_record_cannot_be_used_for_calibration(self):
        t = np.linspace(-.1, 1., 30); zeros = np.zeros_like(t)
        with self.assertRaises(ValueError):
            metrics(t,zeros,zeros,zeros,zeros,zeros,zeros)


if __name__ == '__main__':
    unittest.main()
