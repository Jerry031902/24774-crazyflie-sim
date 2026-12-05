"""CPU-only checks that run_sim.py --mission flies the drone app's sequence; no Isaac/GPU required.

A point mass follows each setpoint with a first-order lag in place of PhysX and
the PID, so the sequence, its timing and the guards can be checked against
apps/wedgebug/src/wedgebug_app.c without the simulator.
"""

import math
from pathlib import Path
import sys
import unittest

import numpy as np

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))
import mission_flight as mf  # noqa: E402
from mission_flight import WedgeBugMission  # noqa: E402
from navigation.missions import Mission, apply_mission_settings  # noqa: E402
from navigation.params import default_params  # noqa: E402
from ranger import MultiRanger  # noqa: E402

DT = 0.001
TAU = 0.25          # lag of the stand-in drone [s]
HEIGHT = 0.5


def mission(**changes):
    m = dict(name="sequence_test", description="", xlim=(-1.0, 3.0), ylim=(-2.0, 2.0), obstacles=(),
             start=(0.0, 0.0), waypoints=(), goal=(1.0, 0.0), scene="unused.usd", height=HEIGHT,
             fence=(-0.5, 2.0, -1.5, 1.5), max_time=30.0, hold_time=2.0)
    m.update(changes)
    return Mission(**m)


class PointMass:
    """Truth that follows the mission's setpoints; motors off: it stays where it is."""

    def __init__(self, start):
        self.p = np.array([start[0], start[1], 0.015])
        self.v = np.zeros(3)
        self.yaw = 0.0

    def step(self, target):
        if target.get("motors_off"):
            self.v[:] = 0.0
            return
        if "velocity_body_m_s" in target:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            u = target["velocity_body_m_s"]
            want_xy = np.array([c * u[0] - s * u[1], s * u[0] + c * u[1]])
            self.yaw += target["yaw_rate_rad_s"] * DT
        else:
            want_xy = (np.asarray(target["position_m"][:2]) - self.p[:2]) / TAU
            self.yaw = target["yaw_rad"]
        want_z = (target["position_m"][2] - self.p[2]) / TAU
        want = np.r_[want_xy, want_z]
        self.v += (want - self.v) * DT / TAU
        self.p += self.v * DT

    def state(self, t):
        half = self.yaw / 2
        return {"time_s": t, "position_m": self.p.copy(), "linear_velocity_m_s": self.v.copy(),
                "orientation_wxyz": np.array([math.cos(half), 0.0, 0.0, math.sin(half)])}


def fly(m, seconds=40.0, disturb=None, **settings):
    """Run the mission to the end; returns it and a log of (t, phase, setpoint, truth position)."""
    p = apply_mission_settings(default_params(), m, settings)
    run = WedgeBugMission(m, p, m.height, backend="python")
    drone, ranger = PointMass(m.start), MultiRanger(lambda *args: None)
    log = []
    for k in range(round(seconds / DT)):
        t = k * DT
        if disturb is not None:
            disturb(run, drone)
        state = drone.state(t)
        ranger.sample(state)
        state["ranger"] = ranger.snapshot()
        target = run.target(state)
        log.append((t, run.phase, target, drone.p.copy()))
        drone.step(target)
        if run.done:
            break
    return run, log


def phases(log):
    out = []
    for _, phase, _, _ in log:
        if not out or out[-1] != phase:
            out.append(phase)
    return out


def first(log, phase):
    return next(t for t, ph, _, _ in log if ph == phase)


class SequenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.run_, cls.log = fly(mission())

    def test_the_drone_app_sequence_end_to_end(self):
        self.assertEqual(phases(self.log),
                         ["preflight", "takeoff", "settle", "navigate", "arrive", "hold", "land", "idle"])
        s = self.run_.summary()
        self.assertTrue(s["arrived"])
        self.assertEqual(s["end_reason"], "done")
        self.assertIsNotNone(s["landed"])
        self.assertTrue(self.run_.done)

    def test_motors_off_on_the_floor_for_the_preflight(self):
        for t, phase, target, _ in self.log:
            if t < 2.0:
                self.assertEqual(phase, "preflight")
                self.assertTrue(target.get("motors_off"))
        self.assertAlmostEqual(first(self.log, "takeoff"), 2.0, places=6)

    def test_takeoff_climbs_at_the_app_speed(self):
        t0 = first(self.log, "takeoff")
        for t, phase, target, _ in self.log:
            if phase == "takeoff" and t >= t0 + 0.02:
                tick = t0 + math.floor((t - t0) / mf.NAV_PERIOD_S + 1e-9) * mf.NAV_PERIOD_S
                self.assertAlmostEqual(target["position_m"][2],
                                       min(HEIGHT, mf.VERTICAL_SPEED_M_S * (tick - t0)), places=9)
        self.assertAlmostEqual(first(self.log, "settle") - t0, HEIGHT / mf.VERTICAL_SPEED_M_S, places=6)

    def test_holds_for_hold_time_then_descends_and_stops(self):
        hold, land, idle = (first(self.log, ph) for ph in ("hold", "land", "idle"))
        self.assertAlmostEqual(land - hold, 2.0, places=6)
        landing = [(t, target["position_m"][2]) for t, ph, target, _ in self.log if ph == "land"]
        for t, z in landing:
            if t >= land + 0.02:
                tick = land + math.floor((t - land) / mf.NAV_PERIOD_S + 1e-9) * mf.NAV_PERIOD_S
                self.assertAlmostEqual(z, max(0.0, HEIGHT - mf.VERTICAL_SPEED_M_S * (tick - land)), places=9)
        # The landing clock starts at the tick hold ends (descending from the next):
        # down at 0.2 m/s from 0.5 m, then 0.5 s at z = 0.
        self.assertAlmostEqual(idle - land, HEIGHT / mf.VERTICAL_SPEED_M_S + 0.5, places=6)
        self.assertTrue(self.log[-1][2].get("motors_off"))

    def test_navigation_starts_one_tick_after_settling(self):
        navigate = first(self.log, "navigate")
        self.assertAlmostEqual(self.run_.nav_start_s, navigate, places=9)
        hover = [t for t, ph, target, _ in self.log if ph == "navigate" and "velocity_body_m_s" in target]
        self.assertAlmostEqual(hover[0], navigate + 0.02, places=6)


class GuardTests(unittest.TestCase):
    def test_leaving_the_fence_lands_where_it_is(self):
        def push(run, drone):
            if run.phase == "navigate" and drone.p[0] > 0.3:
                drone.p[1] = 1.6          # e.g. an EKF jump: the estimate is outside the fence
        run, log = fly(mission(), disturb=push)
        self.assertEqual(run.summary()["end_reason"], "fence")
        self.assertFalse(run.summary()["arrived"])
        self.assertEqual(phases(log)[-2:], ["land", "idle"])
        self.assertNotIn("hold", phases(log))

    def test_navigation_time_limit_lands(self):
        run, log = fly(mission(max_time=1.0))
        self.assertEqual(run.summary()["end_reason"], "timeout")
        self.assertFalse(run.summary()["arrived"])
        self.assertEqual(phases(log)[-2:], ["land", "idle"])

    def test_no_settle_lands_after_ten_seconds(self):
        def shake(run, drone):
            if run.phase == "settle":
                drone.p[0] = 0.2 * math.sin(drone.p[2] * 1e3)   # never within 0.1 m of the start
        run, log = fly(mission(), disturb=shake, seconds=30.0)
        self.assertEqual(run.summary()["end_reason"], "settle")
        self.assertNotIn("navigate", phases(log))
        self.assertAlmostEqual(first(log, "land") - first(log, "settle"), 10.02, places=6)

    def test_failed_preflight_never_starts_the_motors(self):
        def lift(run, drone):
            drone.p[2] = 0.3              # not on the floor
        run, log = fly(mission(), disturb=lift, seconds=5.0)
        self.assertEqual(run.summary()["end_reason"], "preflight")
        self.assertEqual(phases(log), ["preflight", "idle"])
        self.assertTrue(all(target.get("motors_off") for _, _, target, _ in log))


if __name__ == "__main__":
    unittest.main()
