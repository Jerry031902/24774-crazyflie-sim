"""Missions: a room, its obstacles, and start -> waypoints -> goal.

Each mission is used three ways with the same numbers: the 2-D test
simulator (navigation/sim2d.py), the Isaac Sim scene builder
(build_mission_scene.py), and the Isaac Sim flight (run_sim.py --mission).

Coordinates are Isaac Sim world X/Y in metres. Obstacles are vertical
prisms standing on the floor:
    {"kind": "box", "name", "center": (x, y), "size": (w, d), "angle_deg"}
    {"kind": "cylinder", "name", "center": (x, y), "radius"}
"""

from dataclasses import dataclass, field

from .geometry import Environment, obstacle_circle, obstacle_rect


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

# A separate diagnostic scene: one box blocks the direct start-to-goal leg.
# There are no intermediate waypoints; the navigator must find its own detour.
SINGLE_OBSTACLE = Mission(
    name="single_obstacle",
    description="Single-box Safety OFF/ON comparison with one final goal",
    xlim=(0.0, 8.0),
    ylim=(0.0, 8.0),
    obstacles=(
        {"kind": "box", "name": "Box", "center": (4.0, 4.0), "size": (1.0, 2.0)},
    ),
    start=(1.0, 4.0),
    waypoints=(),
    goal=(7.0, 4.0),
    scene="single_obstacle.usd",
    obstacle_height=2.0,
    colors={"Box": (0.55, 0.55, 0.60)},
)

UNLOADED_EMPTY = Mission(
    name='unloaded_empty',description='Unloaded 0.5 m empty-area readiness test',
    xlim=(0.,8.),ylim=(0.,8.),obstacles=(),start=(1.,4.),waypoints=(),goal=(1.5,4.),
    scene='unloaded_empty.usd',
)

MISSIONS = {m.name: m for m in (MATLAB_MAIN, SINGLE_OBSTACLE,UNLOADED_EMPTY)}
