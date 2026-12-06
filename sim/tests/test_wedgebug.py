"""WedgeBug navigator: Python reference port, the C firmware core, and their agreement.

Python-only tests run with any Python 3 + numpy. C tests need cffirmware built
with the WedgeBug core (make bindings_python) and are skipped otherwise:
    /isaac-sim/python.sh -m pytest sim/tests/test_wedgebug.py
Ports of matlab-trajectory-sim/tests/test_drone_sim.m where they apply.
"""

import math
from pathlib import Path
import sys
import unittest
import warnings

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navigation.geometry import (Environment, obstacle_circle, obstacle_rect, obstacle_square,  # noqa: E402
                                 read_rangers, rot2d)
from navigation.missions import MATLAB_MAIN  # noqa: E402
from navigation.params import default_params  # noqa: E402
from navigation.sim2d import compute_metrics, run_simulation  # noqa: E402
from navigation.wedgebug import RangerFrame, WedgeBugNavigator  # noqa: E402

try:
    import cffirmware as cf
    HAVE_C = hasattr(cf, "wedgebugStep")
except ImportError:
    cf, HAVE_C = None, False

ROOM = ((0.0, 10.0), (0.0, 8.0))
BACKENDS = ("python", "firmware") if HAVE_C else ("python",)


def room(*obstacles):
    return Environment(*ROOM, obstacles)


def fly(env, start, goal, waypoints=None, backend="python", p=None):
    p = p or default_params()
    log = run_simulation(start, waypoints, goal, env, p, backend=backend)
    return log, compute_metrics(log, env, p)


def sideways_speed(log):
    """Speed across the body axes; near zero = every move is along a sensor's line of sight."""
    v = np.array([min(abs(rot2d(psi).T @ x[2:4])) for psi, x in zip(log["psi"], log["x"])])
    v[log["dir"] == 0] = 0
    return v


class RangerTests(unittest.TestCase):
    def test_rangers_see_walls_and_obstacles(self):
        p = default_params()
        p.ranger.noise = 0                          # exact geometry, no bench noise
        p.ranger.fov, p.ranger.offset, p.ranger.resolution = 0, 0, 0  # exact centre-ray geometry
        env = room(obstacle_rect((5, 4), (1, 1)))
        np.testing.assert_allclose(read_rangers((3, 4), 0, env, p), [1.5, 4, 3, 4], atol=1e-12)
        np.testing.assert_allclose(read_rangers((3, 4), math.pi / 2, env, p), [4, 3, 4, 1.5], atol=1e-12)

    def test_sensor_faces_and_whole_millimetres(self):
        # Multi-ranger datasheet: faces 16.25 mm (front/back) and 16.3 mm (left/right) from the centre.
        p = default_params()
        p.ranger.noise = 0                          # exact geometry, no bench noise
        p.ranger.fov = 0
        env = room(obstacle_rect((5, 4), (1, 1)))
        np.testing.assert_allclose(read_rangers((3, 4), 0, env, p), [1.484, 3.984, 2.984, 3.984], atol=1e-9)

    def test_readings_arrive_one_driver_period_late(self):
        p = default_params()
        p.ranger.noise = 0                          # exact geometry, no bench noise
        log, _ = fly(room(), (1, 4), (2, 4), p=p)
        ticks = round(p.ranger.latency / p.dt)
        self.assertTrue(np.all(np.isinf(log["ranges"][:ticks])))
        expected = read_rangers(log["x"][0, 0:2], log["psi"][0], room(), p)
        np.testing.assert_allclose(log["ranges"][ticks], expected)

    def test_invalid_readings_are_nan(self):
        p = default_params()
        p.ranger.p_invalid = 1.0
        env = room(obstacle_rect((5, 4), (1, 1)))
        self.assertTrue(np.all(np.isnan(read_rangers((3, 4), 0, env, p, np.random.default_rng(0)))))

    def test_cone_sees_block_off_the_centre_line(self):
        p = default_params()
        p.ranger.noise = 0                          # exact geometry, no bench noise
        env = room(obstacle_rect((5, 4.2), (0.2, 0.2)))
        self.assertAlmostEqual(read_rangers((2, 4), 0, env, p)[0], 2.9, delta=0.05)
        p.ranger.fov = 0
        self.assertTrue(math.isinf(read_rangers((2, 4), 0, env, p)[0]))


class ReadingRuleTests(unittest.TestCase):
    """Hysteresis on range thresholds, and unknown (nan) readings."""

    def navigator(self):
        return WedgeBugNavigator((0, 0), [(5, 0)], default_params())

    def test_hysteresis_turns_on_at_threshold_and_off_past_it(self):
        nav = self.navigator()
        # d_side = 0.25 (strict <), hysteresis 0.15; nan changes nothing.
        for left, near in ((0.26, False), (0.25, False), (0.24, True), (0.39, True), (0.41, False),
                           (math.nan, False), (0.24, True), (math.nan, True)):
            nav.step(np.zeros(4), 0.0, [math.inf, left, math.inf, math.inf], 0.0)
            self.assertEqual(bool(nav.near["side"][1]), near, f"left = {left}")

    def test_unknown_ahead_holds_until_it_reads(self):
        nav = self.navigator()
        u, _ = nav.step(np.zeros(4), 0.0, [math.nan, math.inf, math.inf, math.inf], 0.0)
        np.testing.assert_allclose(u, [0, 0])
        u, _ = nav.step(np.zeros(4), 0.0, [3.0, math.inf, math.inf, math.inf], 0.02)
        np.testing.assert_allclose(u, [nav.p.nav.v_cruise, 0])

    def test_slows_down_passing_close_to_a_side_obstacle(self):
        nav = self.navigator()
        u, _ = nav.step(np.zeros(4), 0.0, [3.0, 0.40, math.inf, math.inf], 0.0)
        np.testing.assert_allclose(u, [nav.p.nav.k_stop * (0.40 - nav.p.nav.d_close), 0])
        nav = self.navigator()
        u, _ = nav.step(np.zeros(4), 0.0, [3.0, math.nan, math.inf, math.inf], 0.0)
        np.testing.assert_allclose(u, [nav.p.nav.v_cruise, 0])

    def test_wall_following_turns_parallel_to_the_wall(self):
        # Following a wall on the left that closes in at 10 deg: successive
        # left readings fit its direction and psi_hold turns to match it.
        nav = WedgeBugNavigator((0, 0), [(-5, 0)], default_params())
        nav.mode, nav.phase, nav.episode, nav.hit_dist = "AVOID", "follow", True, 0.0
        nav.hand, nav.travel_dir, nav.exec_dir, nav.following, nav.wall_seen = 1, 1, 1, True, True
        slope = math.tan(math.radians(10))
        for seq in range(1, 40):
            px = 0.03 * seq
            frame = RangerFrame(seq, 0.1 * seq, 0.0, np.array([math.inf, 0.45 - slope * px, math.inf, math.inf]))
            nav.step([px, 0.0, 0.3, 0.0], 0.0, frame.ranges, 0.1 * seq, frame)
        self.assertAlmostEqual(math.degrees(nav.psi_hold), -10.0, delta=0.5)

    def test_unknown_is_neither_an_edge_nor_free_space(self):
        nav = self.navigator()
        nav.sweep_center = 0.0
        ang = np.radians(np.arange(-45.0, 46.0))
        rng = np.ones(ang.size)
        rng[50:53] = math.nan                       # unknown at +5..+7 deg, inside a wall 1 m ahead
        nav.scan = {"t": [0.0] * ang.size, "ang": list(ang), "rng": list(rng)}
        w = nav._read_wedge(np.zeros(2), np.array([5.0, 0.0]))
        self.assertTrue(w["blocked"])
        self.assertEqual(w["seen"], [False, False])
        rng[50:53] = math.inf                       # a real gap with no return does read as an edge
        nav.scan["rng"] = list(rng)
        self.assertTrue(nav._read_wedge(np.zeros(2), np.array([5.0, 0.0]))["seen"][0])
        nav.scan["rng"] = [math.nan] * ang.size     # nothing known ahead: blocked, not clear
        self.assertTrue(nav._read_wedge(np.zeros(2), np.array([5.0, 0.0]))["blocked"])
        self.assertEqual(nav._free_toward(np.array([2.0, 0.0]), np.array([math.nan, math.inf, math.inf, math.inf])), 0.0)
        self.assertTrue(math.isinf(nav._free_toward(np.array([2.0, 0.0]), np.full(4, math.inf))))


class TurnOnTheSpotTests(unittest.TestCase):
    """Lined up with a point: act on a frame measured at that heading.

    Isaac one_box seed 2: the yaw was still swinging when the drone lined up
    with the goal, so the latest frame (measured 0.1-0.2 s earlier, 10-25 deg
    off) still saw the box it had just turned away from. Each time, GO_TO_GOAL
    stopped and swept, the sweep found the way clear, and it turned back: a
    60 s loop beside the box until the time limit.
    """

    SIDES = [2.0, 2.0, 2.0]                         # left, back, right: nothing near

    def navigator(self, backend):
        from navigation.firmware_nav import make_navigator
        return make_navigator(backend, (0, 0), [(5, 0)], default_params())

    def step(self, nav, frame, t, velocity=(0.0, 0.0)):
        """At the origin, facing the goal along +x; stopped unless velocity is given."""
        return nav.step(np.array([0.0, 0.0, *velocity]), 0.0, frame.ranges, t, frame)

    def test_holds_for_a_frame_measured_at_the_new_heading(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                mid_turn = RangerFrame(1, 0.0, math.radians(20), np.array([0.7, *self.SIDES]))
                u, _ = self.step(nav, mid_turn, 0.1)
                self.assertEqual(nav.mode, "GO_TO_GOAL")    # not blocked by where it was looking
                np.testing.assert_allclose(u, [0, 0])
                u, _ = self.step(nav, RangerFrame(2, 0.1, 0.0, np.array([2.1, *self.SIDES])), 0.2)
                self.assertEqual(nav.mode, "GO_TO_GOAL")
                self.assertAlmostEqual(u[0], nav.p.nav.v_cruise, places=5)

    def test_an_obstacle_at_the_new_heading_still_blocks(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.step(nav, RangerFrame(1, 0.0, math.radians(20), np.array([2.1, *self.SIDES])), 0.1)
                u, _ = self.step(nav, RangerFrame(2, 0.1, math.radians(1), np.array([0.7, *self.SIDES])), 0.2)
                self.assertEqual((nav.mode, nav.phase), ("AVOID", "sweep"))
                np.testing.assert_allclose(u, [0, 0])

    def test_a_frame_a_few_degrees_off_counts(self):
        # Yaw jitter, or the nose kept on the point while flying: no hold.
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                frame = RangerFrame(1, 0.0, math.radians(4), np.array([2.1, *self.SIDES]))
                u, _ = self.step(nav, frame, 0.1, velocity=(0.3, 0.0))
                self.assertAlmostEqual(u[0], nav.p.nav.v_cruise, places=5)


class SweepStopTests(unittest.TestCase):
    """A sweep starts only once the drone has stopped, not the first time it reads as slow.

    Isaac, 31 sweeps: the speed first read under v_turn 0.02-0.44 s after the stop command, while
    the drone was still braking (true speed up to 0.08 m/s; it then swung back). Turning from
    there, it moved a median 7 cm (up to 17 cm) before the sweep ended, and the wedge is drawn
    from that one end point.
    """

    AHEAD = np.array([0.9, 2.0, 2.0, 2.0])          # something 0.9 m ahead: stop and sweep

    def navigator(self, backend, **settings):
        from navigation.firmware_nav import make_navigator
        p = default_params()
        for name, value in settings.items():
            setattr(p.nav, name, value)
        return make_navigator(backend, (0, 0), [(5, 0)], p)

    def yaw_rate(self, nav, t, speed):
        """At the origin, facing the goal, moving forward at speed: the commanded yaw rate."""
        u, yaw_rate = nav.step(np.array([0.0, 0.0, speed, 0.0]), 0.0, self.AHEAD, t)
        np.testing.assert_allclose(u, [0, 0])
        self.assertEqual((nav.mode, nav.phase), ("AVOID", "sweep"))
        return yaw_rate

    def stopped(self, nav):
        """Hover at the origin until the sweep may start turning (t = 0.61 s)."""
        for t in (0.00, 0.10, 0.61):
            self.assertEqual(self.yaw_rate(nav, t, 0.02), 0)

    def turning(self, nav, t, pos=(0.0, 0.0), yaw_deg=0.0):
        """One tick of the sweep at pos and yaw_deg, stopped: (body velocity, yaw rate)."""
        u, yaw_rate = nav.step(np.array([*pos, 0.0, 0.0]), math.radians(yaw_deg), self.AHEAD, t)
        self.assertEqual((nav.mode, nav.phase), ("AVOID", "sweep"))
        return u, yaw_rate

    def test_waits_until_the_speed_has_stayed_low(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.assertEqual(self.yaw_rate(nav, 0.00, 0.30), 0)      # braking
                self.assertEqual(self.yaw_rate(nav, 0.10, 0.04), 0)      # slow for the first time
                self.assertEqual(self.yaw_rate(nav, 0.20, 0.04), 0)      # ...not yet for 0.5 s
                self.assertEqual(self.yaw_rate(nav, 0.30, 0.08), 0)      # swings back: start over
                self.assertEqual(self.yaw_rate(nav, 0.40, 0.02), 0)
                self.assertEqual(self.yaw_rate(nav, 0.80, 0.02), 0)      # 0.4 s since it was last fast
                self.assertEqual(self.yaw_rate(nav, 0.91, 0.02), 0)      # 0.51 s: the sweep may start
                self.assertLess(self.yaw_rate(nav, 0.92, 0.02), 0)       # turning to the wedge's right end

    def test_settle_time_zero_turns_as_soon_as_it_is_slow(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend, sweep_settle=0.0)
                self.assertEqual(self.yaw_rate(nav, 0.00, 0.30), 0)
                self.assertEqual(self.yaw_rate(nav, 0.10, 0.04), 0)
                self.assertLess(self.yaw_rate(nav, 0.11, 0.04), 0)

    def test_turns_to_the_start_at_the_sweep_rate(self):
        # 45 deg to turn: k_yaw x 45 deg would be the full 180 deg/s, a jerk.
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.stopped(nav)
                _, yaw_rate = self.turning(nav, 0.62)
                self.assertAlmostEqual(yaw_rate, -nav.p.nav.sweep_turn_rate, places=5)
                self.assertAlmostEqual(nav.p.nav.sweep_turn_rate, nav.p.nav.sweep_rate)
                _, yaw_rate = self.turning(nav, 0.63, yaw_deg=-43)        # nearly there: eases in
                self.assertAlmostEqual(yaw_rate, nav.p.nav.k_yaw * math.radians(-2), places=5)
                fast = self.navigator(backend, sweep_turn_rate=math.inf)
                self.stopped(fast)
                _, yaw_rate = self.turning(fast, 0.62)
                self.assertAlmostEqual(yaw_rate, -fast.p.yaw_rate_max, places=5)

    def test_sweep_hold_holds_the_spot_while_turning_and_scanning(self):
        # Off by default; a setting to try on the drone (--nav sweepHold=...).
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend, sweep_hold=2.0)
                self.stopped(nav)
                u, _ = self.turning(nav, 0.62)
                np.testing.assert_allclose(u, [0, 0], atol=1e-7)          # on the spot: nothing to correct
                u, _ = self.turning(nav, 0.63, pos=(0.01, 0.0))           # 1 cm ahead of it: back at 2 cm/s
                np.testing.assert_allclose(u, [-nav.p.nav.sweep_hold * 0.01, 0], atol=1e-6)
                u, _ = self.turning(nav, 0.64, pos=(0.0, 0.10), yaw_deg=-90)   # 10 cm left of it, nose to -y:
                np.testing.assert_allclose(u, [nav.p.nav.v_turn, 0], atol=1e-6)  # forward, capped at v_turn
                # Scanning (the turn to the start is over at -45 deg): still held.
                self.turning(nav, 0.65, yaw_deg=-45)
                u, yaw_rate = self.turning(nav, 0.66, pos=(0.01, 0.0), yaw_deg=0)
                self.assertAlmostEqual(yaw_rate, nav.p.nav.sweep_rate, places=5)
                np.testing.assert_allclose(u, [-nav.p.nav.sweep_hold * 0.01, 0], atol=1e-6)

    def test_by_default_a_sweep_commands_zero_velocity(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.assertEqual(nav.p.nav.sweep_hold, 0)
                self.stopped(nav)
                u, yaw_rate = self.turning(nav, 0.62, pos=(0.05, 0.05))
                np.testing.assert_allclose(u, [0, 0])
                self.assertLess(yaw_rate, 0)


class SquareUpTests(unittest.TestCase):
    """Squared up to start wall-following: choose the way to go from a frame measured squared up.

    Isaac two_boxes seed 3 and one_box seed 2 (4 deg ranger): past a box, a side ranger
    glimpsed its far corner and the drone squared up. The frame in use when it first read as
    squared was measured 0.12 s earlier, 2.7 and 4.9 deg short of square, and still showed that
    corner 0.61 m to the right; squared up, the same ranger read 2.8-3.0 m. The drone slid
    right, behind the box, until its back ranger read 5-9 cm (two_boxes: a collision).
    """

    BEARING = math.radians(10)                      # the goal lies 10 deg left of the room's +x axis

    def navigator(self, backend):
        from navigation.firmware_nav import make_navigator
        goal = (5 * math.cos(self.BEARING), 5 * math.sin(self.BEARING))
        return make_navigator(backend, (0, 0), [goal], default_params())

    def step(self, nav, seq, yaw_deg, frame_yaw_deg, right, timestamped=True):
        """Hovering at the origin at yaw_deg; the frame was measured at frame_yaw_deg."""
        ranges = np.array([2.5, 2.5, 2.5, right])
        frame = RangerFrame(seq, 0.1 * (seq - 1), math.radians(frame_yaw_deg), ranges) if timestamped else None
        return nav.step(np.zeros(4), math.radians(yaw_deg), ranges, 0.1 * seq, frame)

    def turn_to_the_room_axis(self, nav, timestamped=True):
        """A corner 0.2 m to the right on the way to the goal: stop and turn from 10 deg to 0."""
        self.step(nav, 1, 10, 10, 0.2, timestamped)
        self.assertEqual((nav.mode, nav.phase), ("AVOID", "align"))
        u, yaw_rate = self.step(nav, 2, 4, 8, 0.45, timestamped)
        self.assertEqual(nav.phase, "align")
        np.testing.assert_allclose(u, [0, 0])
        self.assertLess(yaw_rate, 0)

    def test_holds_for_a_frame_measured_squared_up(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.turn_to_the_room_axis(nav)
                u, _ = self.step(nav, 3, 0.2, 3, 0.61)      # squared up; the frame is from mid-turn
                self.assertEqual(nav.phase, "align")        # not sent after the corner it shows
                np.testing.assert_allclose(u, [0, 0])
                u, _ = self.step(nav, 4, 0.1, 0.3, 2.9)     # measured squared up: nothing to the right
                self.assertEqual(nav.phase, "follow")
                np.testing.assert_allclose(u, [nav.p.nav.v_follow, 0], atol=1e-6)   # ahead, not sideways

    def test_an_obstacle_seen_squared_up_is_still_followed(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.turn_to_the_room_axis(nav)
                self.step(nav, 3, 0.2, 3, 0.61)
                u, _ = self.step(nav, 4, 0.1, 0.3, 0.5)     # measured squared up: it is to the right
                self.assertEqual(nav.phase, "follow")
                np.testing.assert_allclose(u, [0, -nav.p.nav.v_follow], atol=1e-6)

    def test_an_obstacle_met_after_a_glimpse_is_swept_not_followed(self):
        # Isaac two_boxes: squared up after glimpsing Box A's corner to the right, nothing was near,
        # Box B stood 0.95 m ahead. Wall-following turned left at it (away from the glimpse), the
        # long way round, out to the fence. It is an obstacle met head-on: sweep for the way round.
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.turn_to_the_room_axis(nav)
                self.step(nav, 3, 0.2, 3, 0.61)
                u, _ = self.step(nav, 4, 0.1, 0.3, 2.9)     # squared up: nothing near, flies on ahead
                self.assertEqual(nav.phase, "follow")
                self.assertGreater(u[0], 0)
                ranges = np.array([0.6, 2.5, 2.5, 2.9])     # ...and comes up to something ahead
                u, _ = nav.step(np.array([0.3, 0.0, 0.2, 0.0]), 0.0, ranges, 0.5, RangerFrame(5, 0.4, 0.0, ranges))
                self.assertEqual(nav.mode, "GO_TO_GOAL")    # not followed round to the left
                np.testing.assert_allclose(u, [0, 0])
                # Facing the goal again, it is still in the way: stop and sweep.
                nav.step(np.array([0.3, 0.0, 0.0, 0.0]), self.BEARING, ranges, 0.6, RangerFrame(6, 0.5, self.BEARING, ranges))
                self.assertEqual((nav.mode, nav.phase), ("AVOID", "sweep"))

    def test_an_obstacle_seen_ahead_when_squared_up_is_still_followed(self):
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.turn_to_the_room_axis(nav)
                self.step(nav, 3, 0.2, 3, 0.61)
                ranges = np.array([0.5, 2.5, 2.5, 2.9])     # squared up: it is ahead, within 0.9 m
                u, _ = nav.step(np.zeros(4), math.radians(0.1), ranges, 0.4, RangerFrame(4, 0.3, math.radians(0.3), ranges))
                self.assertEqual((nav.mode, nav.phase), ("AVOID", "follow"))
                self.assertGreater(u[0], 0)                 # heads for it, to follow it round

    def test_plain_ranges_decide_as_soon_as_squared(self):
        # Without timestamps there is no telling when a reading was taken: unchanged.
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                nav = self.navigator(backend)
                self.turn_to_the_room_axis(nav, timestamped=False)
                u, _ = self.step(nav, 3, 0.2, 3, 0.61, timestamped=False)
                self.assertEqual(nav.phase, "follow")
                np.testing.assert_allclose(u, [0, -nav.p.nav.v_follow], atol=1e-6)


class NavigationTests(unittest.TestCase):
    def test_matlab_main_mission_matches_matlab_results(self):
        # Default (bench-measured, 2 mm) ranger noise: 74.4 s, closest gap 0.13 m
        # (without noise 72.82 s / 0.126 m, exactly as MATLAB). MATLAB's model: the datasheet's
        # 27 deg cone and a 60 deg/s sweep, started as soon as the drone is slow, with a full-rate
        # turn to its start; not the drone's 4 deg, 30 deg/s, 0.5 s settle and 30 deg/s turn.
        p = default_params()
        p.ranger.fov, p.nav.sweep_rate = math.radians(27), math.radians(60)
        p.nav.sweep_settle, p.nav.sweep_turn_rate = 0.0, math.inf
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                env = MATLAB_MAIN.environment()
                _, m = fly(env, MATLAB_MAIN.start, MATLAB_MAIN.goal, MATLAB_MAIN.waypoints, backend, p=p)
                self.assertTrue(m["arrived"])
                self.assertFalse(m["collided"])
                self.assertEqual(m["targets_reached"], 4)
                self.assertAlmostEqual(m["t_finish"], 74.4, delta=0.1)
                self.assertAlmostEqual(m["min_clearance"], 0.126, delta=0.01)

    def test_open_room_flies_straight_line(self):
        a, b = np.array([1, 1]), np.array([8.5, 6.5])
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                log, m = fly(room(), a, b, backend=backend)
                self.assertTrue(m["arrived"])
                n = (b - a) / np.linalg.norm(b - a)
                off = np.abs((log["x"][:, 0] - a[0]) * n[1] - (log["x"][:, 1] - a[1]) * n[0])
                self.assertLess(off.max(), 0.02)
                self.assertEqual(np.count_nonzero(log["mode"] == 2), 0)

    def test_shapes_are_passed_with_every_move_sensed(self):
        shapes = {
            "square": ([obstacle_square((5, 4), 1.5)], (1, 4), (9, 4.3)),
            "long wall": ([obstacle_rect((5, 4.2), (0.2, 6.4))], (2, 4), (8, 3.5)),
            "rotated rect": ([obstacle_rect((5, 4), (2.5, 0.5), 30)], (1, 3), (9, 5)),
            "big circle": ([obstacle_circle((5, 4), 1.0)], (1, 4), (9, 4.2)),
            "pillar": ([obstacle_circle((5, 4), 0.2)], (1, 4), (9, 4)),
            "L of rects": ([obstacle_rect((5, 2.3), (2, 0.6)), obstacle_rect((5.7, 4), (0.6, 4))], (1, 1), (8, 5)),
            "U of rects": ([obstacle_rect((5.5, 2.3), (3, 0.6)), obstacle_rect((5.5, 5.7), (3, 0.6)),
                            obstacle_rect((6.7, 4), (0.6, 4))], (1, 4), (8.5, 4)),
        }
        p = default_params()
        # The measured 4 deg deck never has the L's inner corner squarely ahead on this diagonal approach and
        # flies into it, whatever cone the navigator assumes: a real limitation (sim/RANGER.md), not the
        # navigator's. The L is checked with the datasheet cone, so the navigator logic is still covered.
        wide = default_params()
        wide.ranger.fov, wide.nav.sweep_rate = math.radians(27), math.radians(60)
        for backend in BACKENDS:
            for name, (obstacles, start, goal) in shapes.items():
                with self.subTest(backend=backend, shape=name):
                    log, m = fly(room(*obstacles), start, goal, backend=backend,
                                 p=wide if name == "L of rects" else None)
                    self.assertTrue(m["arrived"])
                    self.assertFalse(m["collided"])
                    self.assertGreaterEqual(m["avoid_episodes"], 1)
                    self.assertGreater(m["min_clearance"], 0.1)
                    self.assertLessEqual(sideways_speed(log).max(), p.nav.v_turn + 0.01)

    def test_goes_round_the_shorter_side(self):
        for backend in BACKENDS:
            for center, side in (((5, 3.4), +1), ((5, 4.6), -1)):
                with self.subTest(backend=backend, side=side):
                    log, m = fly(room(obstacle_rect(center, (0.3, 2.4))), (1, 4), (9, 4), backend=backend)
                    self.assertTrue(m["arrived"])
                    self.assertEqual(log["sweeps"][0]["side"], side)
                    y = log["x"][np.abs(log["x"][:, 0] - 5) < 0.2, 1]
                    if side > 0:
                        self.assertGreater(y.min(), 4.6)
                    else:
                        self.assertLess(y.max(), 3.4)
                    self.assertLess(m["path_ratio"], 1.2)

    def test_enclosed_waypoint_is_reported_and_skipped(self):
        ring = [obstacle_rect((7, 2.1), (2.2, 0.2)), obstacle_rect((7, 5.9), (2.2, 0.2)),
                obstacle_rect((6, 4), (0.2, 4)), obstacle_rect((8, 4), (0.2, 4))]
        for backend in BACKENDS:
            with self.subTest(backend=backend):
                log, m = fly(room(*ring), (1, 4), (9, 7), waypoints=[(7, 4)], backend=backend)
                self.assertEqual(log["unreachable"], [0])
                self.assertTrue(m["arrived"])
                self.assertFalse(m["collided"])

    def test_waypoint_inside_obstacle_is_rejected(self):
        with self.assertRaises(ValueError):
            fly(room(obstacle_rect((5, 4), (2, 2))), (1, 1), (9, 7), waypoints=[(5, 4)])

    def test_blind_drone_collides(self):
        p = default_params()
        p.ranger.range_max = 0.01
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            log, _ = fly(room(obstacle_rect((5, 4), (1, 1))), (1, 4), (9, 4), p=p)
        self.assertTrue(log["collided"])
        self.assertLess(log["x"][-1, 0], 4.5)


@unittest.skipUnless(HAVE_C, "Build cffirmware with the WedgeBug core (make bindings_python)")
class FirmwareCoreTests(unittest.TestCase):
    def test_c_defaults_match_python_params(self):
        from navigation.firmware_nav import c_default_params
        p = default_params()
        for name, value in c_default_params().items():
            group, _, field = name.rpartition(".")
            expected = getattr(getattr(p, group) if group else (p if name == "yaw_rate_max" else p.nav), field)
            self.assertAlmostEqual(value, expected, places=5, msg=name)

    def test_c_replays_python_decisions(self):
        """Feed the Python run's exact inputs to the C core, tick by tick."""
        from navigation.firmware_nav import FirmwareWedgeBug
        from navigation.wedgebug import MODES
        p = default_params()
        env = MATLAB_MAIN.environment()
        log = run_simulation(MATLAB_MAIN.start, MATLAB_MAIN.waypoints, MATLAB_MAIN.goal, env, p)
        nav = FirmwareWedgeBug(MATLAB_MAIN.start, MATLAB_MAIN.targets, p)
        u_err, modes_differ = [], 0
        for k in range(len(log["t"])):
            u, r = nav.step(log["x"][k], log["psi"][k], log["ranges"][k], log["t"][k])
            u_err.append(max(np.max(np.abs(u - log["u_body"][k])), abs(r - log["yaw_rate"][k])))
            modes_differ += MODES.index(nav.mode) + 1 != log["mode"][k]
        u_err = np.array(u_err)
        # Single precision: tiny differences, never a different decision.
        self.assertEqual(modes_differ, 0)
        self.assertLess(np.mean(u_err > 1e-3), 0.002)

    def test_firmware_pid_hover_setpoint(self):
        from controllers.firmware_pid import FirmwarePIDController
        c = FirmwarePIDController()
        state = {"time_s": 0.0, "position_m": (0, 0, 1), "orientation_wxyz": (1, 0, 0, 0),
                 "angular_velocity_rad_s": (0, 0, 0), "linear_velocity_m_s": (0, 0, 0)}
        c.compute(state, {"position_m": (9, 9, 1.2), "velocity_body_m_s": (0.3, -0.1), "yaw_rate_rad_s": 0.5})
        sp = c.setpoint
        self.assertEqual((sp.mode.x, sp.mode.y, sp.mode.z, sp.mode.yaw),
                         (cf.modeVelocity, cf.modeVelocity, cf.modeAbs, cf.modeVelocity))
        self.assertTrue(sp.velocity_body)
        self.assertAlmostEqual(sp.velocity.x, 0.3, places=6)
        self.assertAlmostEqual(sp.velocity.y, -0.1, places=6)
        self.assertAlmostEqual(sp.position.z, 1.2, places=6)
        self.assertAlmostEqual(sp.attitudeRate.yaw, math.degrees(0.5), places=4)


if __name__ == "__main__":
    unittest.main()
