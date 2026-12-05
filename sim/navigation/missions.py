"""Missions: a room, its obstacles, and start -> waypoints -> goal.

Each mission is used three ways with the same numbers: the 2-D test
simulator (navigation/sim2d.py), the Isaac Sim scene builder
(build_mission_scene.py), and the Isaac Sim flight (run_sim.py --mission).

Coordinates are Isaac Sim world X/Y in metres. Obstacles are vertical
prisms standing on the floor:
    {"kind": "box", "name", "center": (x, y), "size": (w, d), "angle_deg"}
    {"kind": "cylinder", "name", "center": (x, y), "radius"}
An obstacle may also carry "height" [m]; otherwise it is obstacle_height tall.

Besides the built-in MISSIONS, the real-drone mission files
(real/missions/*.json, flown by real/wedgebug_mission.py) load with
get_mission(path), so the same file flies on the drone, in Isaac Sim and in
the 2-D simulator. matlab-trajectory-sim/run_json_mission.m reads them too.
"""

from dataclasses import dataclass, field
import json
import math
from pathlib import Path

from .geometry import Environment, obstacle_circle, obstacle_rect

# A mission file with no "room": walls this far outside its fence on every
# side. The drone never needs the room; the sims need walls somewhere.
# matlab-trajectory-sim/run_json_mission.m uses the same margin.
ROOM_MARGIN_M = 1.0


@dataclass(frozen=True)
class Mission:
    name: str
    description: str
    xlim: tuple
    ylim: tuple
    obstacles: tuple
    start: tuple
    waypoints: tuple
    goal: tuple
    scene: str                      # USD file in sim/scenes/
    obstacle_height: float = 2.0    # [m]
    colors: dict = field(default_factory=dict)
    # Set for missions loaded from a JSON file; the defaults leave built-in missions unchanged.
    height: float = None            # flight height [m]; None: run_sim.py --target-z
    psi0_deg: float = 0.0           # takeoff heading, counter-clockwise from +x [deg]
    fence: tuple = None             # (xmin, xmax, ymin, ymax): the drone lands outside it
    max_time: float = None          # navigation time limit [s]; None: params t_max
    hold_time: float = 2.0          # hover at the goal before landing [s], the drone's wedgebug.holdTime
    nav: dict = field(default_factory=dict)  # navigator settings by drone name, e.g. {"vCruise": 0.3}
    source: str = None              # the JSON file it came from

    @property
    def targets(self):
        return list(self.waypoints) + [self.goal]

    def environment(self):
        polys = []
        for o in self.obstacles:
            if o["kind"] == "box":
                polys.append(obstacle_rect(o["center"], o["size"], o.get("angle_deg", 0.0)))
            elif o["kind"] == "cylinder":
                polys.append(obstacle_circle(o["center"], o["radius"]))
            else:
                raise ValueError(f"Unknown obstacle kind: {o['kind']}")
        return Environment(self.xlim, self.ylim, polys)


# The full mission from matlab-trajectory-sim/main.m (commented out there; main.m
# now flies one box), unchanged: a 10 x 8 m room with its corner at the
# origin. Each leg has one obstacle in the way:
#   start -> 1: box    1 -> 2: long wall    2 -> 3: pillar    3 -> goal: bench
MATLAB_MAIN = Mission(
    name="matlab_main",
    description="matlab-trajectory-sim/main.m mission: box, long wall, pillar, bench",
    xlim=(0.0, 10.0),
    ylim=(0.0, 8.0),
    obstacles=(
        {"kind": "box", "name": "Box", "center": (2.5, 3.0), "size": (1.0, 1.0)},
        {"kind": "box", "name": "LongWall", "center": (5.5, 4.0), "size": (0.2, 3.4)},
        {"kind": "cylinder", "name": "Pillar", "center": (8.0, 2.9), "radius": 0.3},
        {"kind": "box", "name": "Bench", "center": (7.6, 5.3), "size": (1.6, 0.5)},
    ),
    start=(0.8, 0.8),
    waypoints=((3.4, 4.2), (6.6, 2.0), (9.4, 3.8)),
    goal=(6.4, 6.4),
    scene="matlab_room.usd",
    colors={"Box": (0.85, 0.25, 0.15), "LongWall": (0.15, 0.45, 0.85),
            "Pillar": (0.20, 0.65, 0.30), "Bench": (0.90, 0.65, 0.15)},
)

MISSIONS = {m.name: m for m in (MATLAB_MAIN,)}


def load_mission(path):
    """A mission from a real-drone mission file (real/missions/*.json).

    Same fields and defaults as real/wedgebug_mission.py. The room is "room"
    [xmin, xmax, ymin, ymax] if the file has one, else its xlim/ylim, else
    the fence plus ROOM_MARGIN_M on every side.
    """
    path = Path(path)
    m = json.loads(path.read_text())
    name = m.get("name", path.stem)
    if "fence" in m:
        fence = tuple(float(v) for v in m["fence"])
    elif "xlim" in m and "ylim" in m:  # as wedgebug_mission.py: 0.1 m inside the room
        fence = (m["xlim"][0] + 0.1, m["xlim"][1] - 0.1, m["ylim"][0] + 0.1, m["ylim"][1] - 0.1)
    else:
        raise ValueError(f"{path}: no fence [xmin, xmax, ymin, ymax] (or the room's xlim/ylim)")
    if "room" in m:
        room = tuple(float(v) for v in m["room"])
    elif "xlim" in m and "ylim" in m:
        room = tuple(float(v) for v in (*m["xlim"], *m["ylim"]))
    else:
        g = ROOM_MARGIN_M
        room = (fence[0] - g, fence[1] + g, fence[2] - g, fence[3] + g)
    obstacles = []
    for o in m.get("obstacles", []):
        o = dict(o, center=tuple(float(v) for v in o["center"]))
        if "size" in o:
            o["size"] = tuple(float(v) for v in o["size"])
        obstacles.append(o)
    return Mission(
        name=name, description=m.get("description", ""),
        xlim=room[0:2], ylim=room[2:4], obstacles=tuple(obstacles),
        start=tuple(float(v) for v in m.get("start", (0.0, 0.0))),
        waypoints=tuple(tuple(float(v) for v in w) for w in m.get("waypoints", [])),
        goal=tuple(float(v) for v in m["goal"]),
        scene=f"mission_{name}.usd",
        height=float(m.get("height", 0.5)), psi0_deg=float(m.get("psi0_deg", 0.0)), fence=fence,
        max_time=float(m.get("max_time", 120.0)), hold_time=float(m.get("hold_time", 2.0)),
        nav=dict(m.get("nav", {})), source=str(path),
    )


def get_mission(name_or_path):
    """A built-in mission by name, or a mission file by path."""
    if name_or_path in MISSIONS:
        return MISSIONS[name_or_path]
    path = Path(name_or_path)
    if path.suffix == ".json" or path.is_file():
        if not path.is_file():
            raise ValueError(f"No mission file {path}")
        return load_mission(path)
    raise ValueError(f"Unknown mission {name_or_path!r}: give one of {', '.join(sorted(MISSIONS))} "
                     f"or a mission file such as real/missions/one_box.json")


def parse_nav_settings(items):
    """['vCruise=0.3', ...] (the drone runner's --nav) -> {'vCruise': 0.3, ...}."""
    settings = {}
    for item in items or ():
        key, sep, value = item.partition("=")
        if not sep:
            raise ValueError(f"--nav takes NAME=VALUE, not {item!r}")
        settings[key.strip()] = float(value)
    return settings


def apply_mission_settings(p, mission, nav_settings=None):
    """Set p as the drone runner sets the drone for this mission; returns p.

    Takeoff heading, the navigation time limit, then the mission's "nav"
    settings and nav_settings (which win), named as the drone's wbnav.*
    parameters (vCruise, dSweep, ...) so one name means the same everywhere.
    """
    from .firmware_nav import _NAV_FIELDS
    p.psi0 = math.radians(mission.psi0_deg)
    if mission.max_time is not None:
        p.t_max = float(mission.max_time)
    by_drone_name = {c_name: py_name for py_name, c_name in _NAV_FIELDS.items()}
    for name, value in {**mission.nav, **(nav_settings or {})}.items():
        if name in by_drone_name:
            py_name = by_drone_name[name]
            setattr(p.nav, py_name, int(value) if py_name == "max_sweeps" else float(value))
        elif name == "yawRateMax":
            p.yaw_rate_max = float(value)
        elif name == "rangerFov":
            p.ranger.fov = float(value)
        elif name == "rangerRangeMax":
            p.ranger.range_max = float(value)
        else:
            raise ValueError(f"Unknown navigator setting {name!r}; use the drone's wbnav names, e.g. vCruise")
    return p
