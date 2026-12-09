"""WedgeBug mission flight for run_sim.py --mission, flown as the drone app flies it.

The sequence, thresholds and timeouts are those of apps/wedgebug/src/wedgebug_app.c,
stepped every 20 ms (its 50 Hz task) with the setpoint held in between, as the
commander holds it:

    preflight  motors off on the floor for 2 s while the EKF settles, then checks
    takeoff    climb at 0.2 m/s to the mission height over the start
    settle     hover there until within 0.1 m and 0.1 m/s for 1 s (10 s: land)
    navigate   the navigator at 50 Hz: hover setpoint (body vx/vy, yaw rate, height)
    arrive     every target done: brake until slower than 0.05 m/s (at most 3 s)
    hold       hold that point for the mission's hold_time
    land       descend at 0.2 m/s where it is, hold z = 0 for 0.5 s, stop the motors
    idle       motors off: the mission is over (done)

Guards from takeoff to hold land the drone as on the hardware: leaving the fence
(or above 1.5 m), navigation longer than the mission's max_time, ranger frames
stopping for 0.5 s; a non-finite estimate stops the motors. Not modelled: radio
link, battery, the up-sensor stop and the supervisor.

The navigator is the C core in apps/wedgebug/src/wedgebug.c (through cffirmware)
unless backend="python". It runs on what the flight controller sees (ground
truth in firmware_pid/ekf_shadow, the EKF estimate in ekf_closed_loop) and reads
the held 10 Hz Multi-ranger values from ranger.py (state["ranger"], filled by
run_sim.py) every tick, as the app reads rangeGet().
"""

import math
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from controllers.firmware_pid import rotation_and_rpy
from navigation.firmware_nav import make_navigator
from navigation.geometry import obstacle_distance, validate_waypoints
from navigation.wedgebug import MODES, PHASES

# apps/wedgebug/src/wedgebug_app.c
TICK_MS = 20                  # the app's task period, and the navigator's (p.dt in MATLAB/2-D)
NAV_PERIOD_S = TICK_MS / 1000
VERTICAL_SPEED_M_S = 0.2      # takeoff and landing
EKF_SETTLE_MS = 2000          # preflight: motors off after the EKF reset, before the checks
PREFLIGHT_MAX_TILT_DEG = 15.0
PREFLIGHT_MAX_Z_M = 0.2       # must start on the floor
PREFLIGHT_MAX_XY_M = 0.1      # estimate within this of the start
PREFLIGHT_MAX_YAW_RAD = math.radians(10)
SETTLE_POS_TOL_M = 0.10       # settle: within this of the start point (3-D)...
SETTLE_SPEED_TOL_M_S = 0.10   # ...and slower than this (3-D)...
SETTLE_HOLD_MS = 1000         # ...for this long
SETTLE_TIMEOUT_MS = 10000
ARRIVE_SPEED_M_S = 0.05       # the navigator's goal_vtol
ARRIVE_TIMEOUT_MS = 3000
RANGER_STALE_MS = 500         # no new ranger frame this long while navigating: land
LAND_TAIL_MS = 500            # hold z = 0 this long before stopping the motors
Z_MAX_M = 1.5                 # wedgebug.zMax
V_LIMIT_M_S = 1.0             # cap on the commanded horizontal speed
YAW_RATE_LIMIT_RAD_S = math.pi
NAV_RANGER_DIRECTIONS = ("front", "left", "back", "right")  # navigator order; "up" is unused


def deck_ranges(fields):
    """[front, left, back, right] in metres from ranger.py's held telemetry.

    inf = no return within range; nan = an invalid reading, or none yet:
    unknown, which the navigator treats as neither free space nor an obstacle.
    """
    status = [fields[f"range_{name}_status"] for name in NAV_RANGER_DIRECTIONS]
    return np.array([fields[f"range.{name}"] / 1000 if s == 1 else (math.inf if s == 2 else math.nan)
                     for name, s in zip(NAV_RANGER_DIRECTIONS, status)])


class WedgeBugMission:
    def __init__(self, mission, p, target_z_m, backend="firmware", use_estimate=False, safety_config=None,
                 timestamped=True):
        self.mission = mission
        self.p = p
        self.target_z_m = target_z_m
        self.backend = backend
        self.use_estimate = use_estimate
        # False: the baseline navigator, no timestamped ranger frames (the drone's wedgebug.tsRanges = 0).
        self.timestamped = timestamped
        self.safety_config = safety_config
        self.safety_faults = {}  # smoke-test injection, navigation-relative [start,end) windows
        self.env = mission.environment()
        validate_waypoints(mission.start, mission.targets, self.env, p.nav.d_wall)
        self.hold_time_s = float(getattr(mission, "hold_time", 2.0))
        climb_s = target_z_m / VERTICAL_SPEED_M_S
        # The longest a mission can take before its motors stop (every phase at its timeout), plus 5 s.
        self.time_limit_s = (EKF_SETTLE_MS / 1000 + climb_s + SETTLE_TIMEOUT_MS / 1000 + p.t_max
                             + ARRIVE_TIMEOUT_MS / 1000 + self.hold_time_s + climb_s + LAND_TAIL_MS / 1000 + 5.0)
        self.reset()

    def reset(self):
        m = self.mission
        self.nav = make_navigator(self.backend, m.start, m.targets, self.p)
        from safety import EstimatedRangeTransport
        # Pairs each ranger frame with the pose it was measured at, with or without Safety.
        self.range_transport = EstimatedRangeTransport()
        self.safety = self.safety_transport = None
        if self.safety_config is not None:
            from safety import SafetySupervisor, RangeFrame
            self.nav.prepare_safety()
            self.safety = SafetySupervisor(self.safety_config)
            self.safety_transport = self.range_transport
            self.safety_frame = RangeFrame.unavailable()
        self.phase = "preflight"
        self.done = False
        self.reason = None          # why it landed / stopped: done, settle, fence, timeout, ranger_stale, ...
        self.estimate = None
        self.state_ms = 0           # when the current phase began
        self.settled_since_ms = None
        self.nav_start_s = None
        self.next_nav_s = 0.0       # the next 20 ms tick, for every phase
        self.setpoint = self._motors_off(m.start)
        self.z_cmd = 0.0            # last commanded height
        self.land_z0 = 0.0
        self.ranger_seq, self.ranger_tick_ms = None, 0
        self.ranges = np.full(4, math.inf)
        self.u_body, self.yaw_rate = np.zeros(2), 0.0
        self.nav_x, self.nav_psi = np.full(4, math.nan), math.nan
        self.hold_xy, self.hold_yaw = None, 0.0
        self.min_clearance = math.inf
        self.t_finish = math.nan
        self.landed = None          # true position and time when the motors stopped

    def observe_estimate(self, estimate):
        """Latest EKF output (command['estimate']), used by the next tick in ekf_closed_loop."""
        self.estimate = estimate

    def _nav_state(self, state):
        """[x, y, vx, vy], yaw and z as the flight controller sees them."""
        source = self.estimate if self.use_estimate and self.estimate is not None else state
        position = np.asarray(source["position_m"], dtype=float)
        velocity = np.asarray(source["linear_velocity_m_s"], dtype=float)
        _, rpy = rotation_and_rpy(source["orientation_wxyz"])
        return np.array([position[0], position[1], velocity[0], velocity[1]]), rpy[2], position[2], velocity[2]

    def _tilt_deg(self, state):
        source = self.estimate if self.use_estimate and self.estimate is not None else state
        _, rpy = rotation_and_rpy(source["orientation_wxyz"])
        return math.degrees(max(abs(rpy[0]), abs(rpy[1])))

    def _fault(self, name, now):
        return any(start <= now < end for start, end in self.safety_faults.get(name, ()))

    def _safety_tick(self, observation, state, now, mission_hold=False):
        nav_time = now-self.nav_start_s
        if not self._fault("ranger_dropout", nav_time):
            self.safety_frame = self.safety_transport.frame(state["ranger"])
        return self.safety.step(observation, self.safety_frame, now, self.nav, nav_time,
            primary_available=not self._fault("primary_timeout", nav_time),
            navigator_available=not self._fault("navigator_timeout", nav_time),
            mission_hold=mission_hold, hold_target=self.hold_xy if mission_hold else None)

    # ----- the app's setpoints and transitions (wedgebug_app.c) -----
    @staticmethod
    def _motors_off(xy):
        """stopMotors(); position_m (on the floor below xy) only fills the log's target columns."""
        return {"motors_off": True, "position_m": (float(xy[0]), float(xy[1]), 0.0)}

    def _send_position(self, x, y, z, yaw):
        self.z_cmd = z
        self.setpoint = {"position_m": (x, y, z), "yaw_rad": yaw}

    def _send_hover(self, u_body, yaw_rate, xy_logged):
        """Body-frame velocity, absolute height. xy_logged only fills the log's target x/y columns."""
        self.z_cmd = self.target_z_m
        self.setpoint = {"position_m": (xy_logged[0], xy_logged[1], self.target_z_m),
                         "velocity_body_m_s": u_body, "yaw_rate_rad_s": yaw_rate}

    def _set_phase(self, phase, now_ms):
        self.phase, self.state_ms = phase, now_ms

    def _begin_land(self, why, x, psi, now_ms):
        self.reason = why
        self.hold_xy, self.hold_yaw = x[0:2].copy(), psi
        self.land_z0 = self.z_cmd
        self._set_phase("land", now_ms)

    def _finish(self, why, state, now_ms):
        self.reason = self.reason if why is None else why
        self.setpoint = self._motors_off(self.hold_xy if self.hold_xy is not None else self.mission.start)
        self.landed = {"t_s": now_ms / 1000, "position_m": np.asarray(state["position_m"], dtype=float).tolist()}
        self._set_phase("idle", now_ms)
        self.done = True

    def _guard(self, x, z, now_ms):
        """The app's guards while the motors run; the first that trips names the landing."""
        fence = self.mission.fence
        if (fence is not None and not (fence[0] <= x[0] <= fence[1] and fence[2] <= x[1] <= fence[3])) \
                or z > Z_MAX_M:
            return "fence"
        if self.phase in ("navigate", "arrive"):
            if now_ms - round(self.nav_start_s * 1000) > round(self.p.t_max * 1000):
                return "timeout"
            if now_ms - self.ranger_tick_ms > RANGER_STALE_MS:
                return "ranger_stale"
        return None

    def target(self, state):
        now = float(state["time_s"])
        # Every physics step: each ranger frame is paired with the pose estimated at its
        # measurement time (to the step), so the history must not be thinned to the 50 Hz tick.
        # In closed loop this is the same ESTIMATE the PID sees, not PhysX truth.
        source = self.estimate if self.use_estimate and self.estimate is not None else state
        observation = self.range_transport.observe(now, source)
        if now >= self.next_nav_s - 1e-9:
            self.next_nav_s += NAV_PERIOD_S
            self._tick(state, now, observation)
        return self.setpoint

    def _tick(self, state, now, observation):
        now_ms = round(now * 1000)
        x, psi, z, vz = self._nav_state(state)
        start, height = self.mission.start, self.target_z_m
        seq = state.get("ranger", {}).get("ranger_frame_seq", 0)
        if seq != self.ranger_seq:              # rangerPoll(): a new frame noticed now
            self.ranger_seq, self.ranger_tick_ms = seq, now_ms
        if self.phase == "idle":
            return
        flying = self.phase not in ("preflight", "idle")
        if flying:
            self.min_clearance = min(self.min_clearance, float(obstacle_distance(
                self.env, np.asarray(state["position_m"][:2], dtype=float))[0]) - self.p.radius)
            if not np.all(np.isfinite(np.r_[x, psi, z, vz])):
                self._finish("nonfinite", state, now_ms)
                return
            if self.phase != "land":
                why = self._guard(x, z, now_ms)
                if why is not None:
                    self._begin_land(why, x, psi, now_ms)   # a guard's landing is flown below, this tick

        if self.phase == "preflight":
            self.setpoint = self._motors_off(start)
            if now_ms - self.state_ms < EKF_SETTLE_MS:
                return
            if not (np.all(np.isfinite(np.r_[x, psi, z])) and self._tilt_deg(state) <= PREFLIGHT_MAX_TILT_DEG
                    and z <= PREFLIGHT_MAX_Z_M and abs(x[0] - start[0]) <= PREFLIGHT_MAX_XY_M
                    and abs(x[1] - start[1]) <= PREFLIGHT_MAX_XY_M
                    and abs(math.remainder(psi - self.p.psi0, 2 * math.pi)) <= PREFLIGHT_MAX_YAW_RAD):
                self._finish("preflight", state, now_ms)
                return
            self.settled_since_ms = None
            self._set_phase("takeoff", now_ms)  # armed at once (Crazyflie 2.x auto-arms); climbs from the next tick
            return

        if self.phase == "takeoff":
            climb = min(height, VERTICAL_SPEED_M_S * (now_ms - self.state_ms) / 1000)
            self._send_position(start[0], start[1], climb, self.p.psi0)
            if climb >= height:
                self._set_phase("settle", now_ms)
            return

        if self.phase == "settle":
            self._send_position(start[0], start[1], height, self.p.psi0)
            error = math.sqrt((x[0] - start[0]) ** 2 + (x[1] - start[1]) ** 2 + (z - height) ** 2)
            speed = math.sqrt(x[2] ** 2 + x[3] ** 2 + vz ** 2)
            if error < SETTLE_POS_TOL_M and speed < SETTLE_SPEED_TOL_M_S:
                if self.settled_since_ms is None:
                    self.settled_since_ms = now_ms
                elif now_ms - self.settled_since_ms >= SETTLE_HOLD_MS:
                    self.nav_start_s = now
                    self._set_phase("navigate", now_ms)   # the navigator's first step is the next tick
            else:
                self.settled_since_ms = None
                if now_ms - self.state_ms > SETTLE_TIMEOUT_MS:
                    self._begin_land("settle", x, psi, now_ms)   # descends from the next tick
            return

        if self.phase == "navigate":
            t_nav = now - self.nav_start_s
            # The deck measures from the TRUE pose, whatever the estimate says.
            if self.safety is None:
                self.ranges = deck_ranges(state["ranger"])
                frame = self.range_transport.frame(state["ranger"]) if self.timestamped else None
                if frame is not None and frame.seq and not np.all(np.isfinite(frame.position)):
                    frame = None              # no pose at its measurement time: no heading to pair it with
                self.u_body, self.yaw_rate = self.nav.step(x, psi, self.ranges, t_nav, frame)
            else:
                self.u_body, self.yaw_rate = self._safety_tick(observation, state, now)
                self.ranges = self.safety.processor.ranges.copy()
            self.nav_x, self.nav_psi = x, psi
            u, rate = np.asarray(self.u_body, dtype=float), float(self.yaw_rate)
            if not np.all(np.isfinite(np.r_[u, rate])):
                self._begin_land("nonfinite", x, psi, now_ms)   # no setpoint this tick; descends from the next
                return
            speed = float(np.hypot(*u))
            u = u * (V_LIMIT_M_S / speed if speed > V_LIMIT_M_S else 1.0)
            rate = max(-YAW_RATE_LIMIT_RAD_S, min(YAW_RATE_LIMIT_RAD_S, rate))
            self._send_hover(u, rate, self.nav.target())
            if self.nav.mode == "DONE" and (self.safety is None or self.safety.accepted):
                self._set_phase("arrive", now_ms)
            return

        if self.phase == "arrive":
            self.u_body, self.yaw_rate = np.zeros(2), 0.0
            self._send_hover(self.u_body, 0.0, self.nav.target())
            if np.hypot(x[2], x[3]) < ARRIVE_SPEED_M_S or now_ms - self.state_ms > ARRIVE_TIMEOUT_MS:
                self.hold_xy, self.hold_yaw = x[0:2].copy(), psi
                self.t_finish = round(now - self.nav_start_s, 6)
                self._set_phase("hold", now_ms)
            return

        if self.phase == "hold":
            if self.safety is not None:
                # Optional Safety keeps supervising the horizontal hold (velocity commands).
                self.u_body, self.yaw_rate = self._safety_tick(observation, state, now, mission_hold=True)
                self._send_hover(self.u_body, self.yaw_rate, self.hold_xy)
            else:
                self._send_position(self.hold_xy[0], self.hold_xy[1], height, self.hold_yaw)
            if now_ms - self.state_ms >= round(self.hold_time_s * 1000):
                self._begin_land("done", x, psi, now_ms)   # descends from the next tick
            return

        if self.phase == "land":
            self._land(state, now_ms)

    def _land(self, state, now_ms):
        t_ms = now_ms - self.state_ms
        z = max(0.0, self.land_z0 - VERTICAL_SPEED_M_S * t_ms / 1000)
        self._send_position(self.hold_xy[0], self.hold_xy[1], z, self.hold_yaw)
        if z <= 0.0 and t_ms >= int(self.land_z0 / VERTICAL_SPEED_M_S * 1000) + LAND_TAIL_MS:
            self._finish(None, state, now_ms)

    def log_fields(self):
        """Extra CSV columns, identical keys every row."""
        navigating = self.nav_start_s is not None
        fields = {
            "nav_mode": MODES.index(self.nav.mode) + 1 if navigating else 0,
            "nav_phase": PHASES.index(self.nav.phase) + 1 if navigating and self.nav.phase else 0,
            "nav_wp": self.nav.wp,
            "nav_x_m": self.nav_x[0], "nav_y_m": self.nav_x[1], "nav_yaw_rad": self.nav_psi,
            "range_front_m": self.ranges[0], "range_left_m": self.ranges[1],
            "range_back_m": self.ranges[2], "range_right_m": self.ranges[3],
            "cmd_forward_m_s": self.u_body[0], "cmd_left_m_s": self.u_body[1],
            "cmd_yaw_rate_rad_s": self.yaw_rate,
        }
        if self.safety is not None:
            fields.update(self.safety.log_fields())
            fields["safety_active"] = int(navigating)
            fields["safety_frame_seq"] = self.safety_frame.seq
        return fields

    def summary(self):
        names = [f"waypoint {i}" for i in range(1, len(self.mission.targets))] + ["goal"]
        reached = sum(e["type"] == "reached" for e in self.nav.events)
        goal_reachable = len(self.mission.targets) - 1 not in self.nav.unreachable
        result = {
            "mission": self.mission.name, "navigator": self.backend, "timestamped": self.timestamped,
            "phase": self.phase, "end_reason": self.reason,
            "arrived": self.reason == "done" and self.nav.mode == "DONE" and goal_reachable,
            "t_finish_s": self.t_finish, "targets_reached": reached, "n_targets": len(self.mission.targets),
            "unreachable": [names[i] for i in self.nav.unreachable],
            "sweeps": len(self.nav.sweeps), "avoid_episodes": sum(e["type"] == "hit" for e in self.nav.events),
            "min_clearance_m": self.min_clearance, "collided": self.min_clearance < 0,
            "landed": self.landed,
        }
        if self.safety is not None:
            brakes = [e for e in self.safety.events if e["type"] == "brake"]
            result.update(safety_enabled=True, safety_brakes=len(brakes),
                          backup_brakes=sum(e["source"] == "backup" for e in brakes),
                          safety_last_error=self.safety.last_error)
        return result

    def write_safety_report(self, path, angle_limits=None):
        if self.safety is None:
            return
        report = {**(angle_limits or {}), "summary": self.summary(), "config": asdict(self.safety_config),
                  "events": self.safety.events,
                  "braking_bounds_calibrated": False,
                  "scope": "horizontal navigation/hold only; PID altitude and attitude remain active"}
        def clean(value):
            if isinstance(value, dict):
                return {k: clean(v) for k, v in value.items()}
            if isinstance(value, (tuple, list)):
                return [clean(v) for v in value]
            if isinstance(value, float) and not math.isfinite(value):
                return None
            return value
        Path(path).write_text(json.dumps(clean(report), indent=2, allow_nan=False)+"\n")
