#!/usr/bin/env python3
"""Crazyflie single-body simulation with Python/C PID for Isaac Sim 5.1.0.

Run in the official container:
    /isaac-sim/python.sh /workspace/sim/run_sim.py
    /isaac-sim/python.sh /workspace/sim/run_sim.py --mode altitude_pid --target-z 1.0
    /isaac-sim/python.sh /workspace/sim/run_sim.py --mode free_fall
    /isaac-sim/python.sh /workspace/sim/run_sim.py --mode hover_ff
    /isaac-sim/python.sh /workspace/sim/run_sim.py --mode firmware_pid --demo
    /isaac-sim/python.sh /workspace/sim/run_sim.py --mode ekf_shadow --demo --noise off
    /isaac-sim/python.sh /workspace/sim/run_sim.py --mode ekf_closed_loop --demo --noise on
    /isaac-sim/python.sh /workspace/sim/run_sim.py --mode firmware_pid --mission matlab_main

The bundled official model comes from NVIDIA's Isaac 5.1 asset collection:
https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/Robots/Bitcraze/Crazyflie/cf2x.usd
Its body is /crazyflie/body, remapped to /World/Crazyflie/body when referenced.
The four propellers are visual-only in this single-rigid-body approximation.
"""

import argparse
import math
from pathlib import Path
import time

from controllers.constant_thrust import ConstantThrustController
from controllers.altitude_pid import AltitudePIDController
from controllers.firmware_pid import STOCK_PID_ANGLE_LIMIT_DEG, resolve_pid_angle_limit

# Editable settings. Mass is measured; inertia remains a placeholder.
# INERTIA_KGM2 is about the COM, with principal axes aligned to body XYZ.
MASS_KG = 0.033  # Measured with battery, Flow deck and Ranger deck; scale resolution 1 g.
MISSION_MASS_KG = 0.030  # Body mass used in the WedgeBug navigation and safety runs.
INERTIA_KGM2 = (1.6572e-5, 1.6656e-5, 2.9262e-5)  # Placeholder, kg*m^2.
MODE = "altitude_pid"  # Also "firmware_pid", "free_fall" or "hover_ff".
EKF_MODES = ("ekf_shadow", "ekf_closed_loop", "ekf_lqr")
MOTOR_MODES = ("firmware_pid", "firmware_lqr") + EKF_MODES
GRAVITY_M_S2 = 9.81
PHYSICS_DT = 0.001
RENDER_EVERY = 10
PRINT_HZ = 10
INITIAL_POSITION = (0.0, 0.0, 0.1)
# --mission starts on the floor, motors off, as the drone does: where the body rests (measured, --mode free_fall).
MISSION_START_Z_M = 0.015
INITIAL_ORIENTATION_WXYZ = (1.0, 0.0, 0.0, 0.0)
DEMO_HOVER_S = 5.0  # run_sim.py --demo; override with --hover-seconds.
# v0.3 altitude-only feedback. Gains act on acceleration, independent of mass.
TARGET_Z_M = 1.0
ALTITUDE_KP = 6.0  # 1/s^2
ALTITUDE_KI = 0.2  # 1/s^3
ALTITUDE_KD = 4.0  # 1/s
MAX_THRUST_N = 2.0 * MASS_KG * GRAVITY_M_S2  # Test limit, not a measured motor limit.
DRONE_PRIM_PATH = "/World/Crazyflie"
BODY_PRIM_PATH = DRONE_PRIM_PATH + "/body"
PHYSICS_PRIM_PATH = "/World/PhysicsScene"
SIM_DIR = Path(__file__).resolve().parent
ARENA_PATH = SIM_DIR / "scenes" / "arena.usd"
CRAZYFLIE_USD_PATH = SIM_DIR / "assets" / "crazyflie" / "cf2x.usd"
# Isaac's default draws the viewport at a fixed 1280 x 720 and stretches it to the window:
# blurry when maximized. 0 x 0 renders at the viewport's size on screen and follows resizes.
# Rendering does not affect the physics or the logs.
GUI_CONFIG = {"headless": False, "width": 0, "height": 0}


def mission_camera(mission):
    """(eye, target): the mission area seen from beyond its -y edge."""
    (x0, x1), (y0, y1) = mission.xlim, mission.ylim
    return (((x0 + x1) / 2, y0 - 0.6 * (y1 - y0), 0.9 * max(x1 - x0, y1 - y0)),
            ((x0 + x1) / 2, (y0 + y1) / 2, 0.0))

# Initialized after Kit and PhysX start. Forces use the body's actual local COM.
_body = None
_body_com = None
_motor_actuator = None
_ranger = None
_initial_position = INITIAL_POSITION  # A mission replaces this with its start.
_body_mass_kg = MASS_KG


def sample_ranger(state):
    """Attach held range telemetry; --mission navigates with it, the stock EKF/PID never see it."""
    if _ranger is None:
        return []
    packets = _ranger.sample(state)
    state["ranger"] = _ranger.snapshot()
    return packets


def apply_thrust(total_thrust_N):
    """Apply body +Z thrust at its COM for the next physics step, in newtons."""
    import numpy as np

    if not math.isfinite(total_thrust_N) or total_thrust_N < 0:
        raise ValueError("Thrust must be finite and nonnegative")
    if _body is None or not _body.is_physics_handle_valid():
        raise RuntimeError("Initialize/reset physics before applying thrust")
    if total_thrust_N == 0:
        return  # Free fall: no external force is submitted.
    _body.apply_forces_and_torques_at_pos(
        forces=np.array([[0.0, 0.0, total_thrust_N]], dtype=np.float32),
        positions=_body_com,
        is_global=False,  # Both force and application point are in body space.
    )


def apply_command(command):
    """Route total thrust or firmware motor commands, and return applied telemetry."""
    if "motor_commands" in command:
        if _motor_actuator is None:
            raise RuntimeError("Select firmware_pid mode to initialize motor actuators")
        command.update(_motor_actuator.apply(command["motor_commands"]))
    else:
        apply_thrust(command["total_thrust_N"])
    return command


def read_state(time_s):
    """Read live PhysX state every step, including steps without rendering."""
    position, quaternion = _body.get_world_poses()
    return {
        "time_s": time_s,
        "position_m": position[0].copy(),
        "orientation_wxyz": quaternion[0].copy(),  # Body-to-world, scalar first.
        "linear_velocity_m_s": _body.get_linear_velocities()[0].copy(),
        "angular_velocity_rad_s": _body.get_angular_velocities()[0].copy(),
    }


def _use_single_body(stage, root, body_prim, motor_positions=None):
    """Keep propeller geometry attached to body, without extra masses/joints.

    The source asset has four 0.8 g propeller bodies. Leaving them dynamic
    would require more than MASS_KG*g even after overriding the body mass.
    Runtime overrides affect only the open stage, not the source USD files.
    """
    from pxr import Gf, UsdGeom, UsdPhysics

    root.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    for index in range(1, 5):
        original = stage.GetPrimAtPath(f"{DRONE_PRIM_PATH}/m{index}_prop")
        joint = stage.GetPrimAtPath(f"{BODY_PRIM_PATH}/m{index}_joint")
        if not original or not joint:
            raise RuntimeError("Unexpected Crazyflie asset structure")
        # Reference the original propeller under body so it follows body motion.
        visual = stage.DefinePrim(f"{BODY_PRIM_PATH}/m{index}_visual", "Xform")
        visual.GetReferences().AddReference(
            str(CRAZYFLIE_USD_PATH), f"/crazyflie/m{index}_prop"
        )
        visual.RemoveAPI(UsdPhysics.RigidBodyAPI)
        visual.RemoveAPI(UsdPhysics.MassAPI)
        if motor_positions is not None:
            # NVIDIA's visual has 31 mm X/Y offsets. Match the firmware's
            # 46/sqrt(2) mm offsets at runtime; preserve visual height/orientation.
            transform = UsdGeom.Xformable(visual)
            matrix = transform.GetLocalTransformation()
            xyz = matrix.ExtractTranslation()
            xy = motor_positions[index - 1]
            matrix.SetTranslateOnly(Gf.Vec3d(float(xy[0]), float(xy[1]), xyz[2]))
            transform.MakeMatrixXform().Set(matrix)
        original.SetActive(False)
        joint.SetActive(False)

    # Keep robot metadata consistent with the simplified runtime model.
    root.GetRelationship("isaac:physics:robotLinks").SetTargets([body_prim.GetPath()])
    root.GetRelationship("isaac:physics:robotJoints").SetTargets([])
    mass = UsdPhysics.MassAPI.Apply(body_prim)
    mass.CreateMassAttr(_body_mass_kg)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.0))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*INERTIA_KGM2))
    mass.CreatePrincipalAxesAttr(Gf.Quatf(1.0))


def reset_runtime(sim, controller):
    """Reinitialize handles, pose, velocities and controller after Stop/Play."""
    global _body_com
    import numpy as np

    sim.reset()
    _body.initialize()
    # Reset after PhysX initialization so startup updates cannot create drift.
    _body.set_world_poses(
        positions=np.array([_initial_position]),
        orientations=np.array([INITIAL_ORIENTATION_WXYZ]),
    )
    _body.set_linear_velocities(np.zeros((1, 3), dtype=np.float32))
    _body.set_angular_velocities(np.zeros((1, 3), dtype=np.float32))
    _body_com = np.asarray(_body.get_coms()[0], dtype=np.float32).reshape(1, 3)
    actual_mass = float(_body.get_masses()[0])
    actual_inertia = np.asarray(_body.get_inertias()[0]).reshape(3, 3)
    print(f"PhysX total mass: {actual_mass:.9f} kg (one rigid body)", flush=True)
    print(f"PhysX inertia matrix about COM [kg*m^2]: {actual_inertia.tolist()}", flush=True)
    print(f"PhysX local COM [m]: {_body_com[0].tolist()}", flush=True)
    if not np.isclose(actual_mass, _body_mass_kg, rtol=1e-6, atol=1e-9):
        raise RuntimeError("PhysX body mass does not match the configured mass")
    if not np.allclose(actual_inertia, np.diag(INERTIA_KGM2), rtol=1e-5, atol=1e-10):
        raise RuntimeError("PhysX inertia does not match INERTIA_KGM2")
    controller.reset()
    if _ranger is not None:
        _ranger.reset()


def make_controller(mode, noise=False, seed=7, initial_xy_yaw=None, flow_fault=None, flow_audit=False,
                    flow_gate=None, flow_gate_log=False, delays_ms=None, pid_angle_limit_deg=STOCK_PID_ANGLE_LIMIT_DEG):
    """Select a controller without importing Isaac Sim into controller code."""
    if mode == "altitude_pid":
        return AltitudePIDController(
            mass_kg=MASS_KG, gravity_m_s2=GRAVITY_M_S2, dt_s=PHYSICS_DT,
            kp=ALTITUDE_KP, ki=ALTITUDE_KI, kd=ALTITUDE_KD,
            max_thrust_N=MAX_THRUST_N,
        )
    if mode in ("firmware_pid", "firmware_lqr"):
        from controllers.firmware_pid import FirmwarePIDController
        return FirmwarePIDController(dt_s=PHYSICS_DT, gravity_m_s2=GRAVITY_M_S2,
                                     horizontal_lqr=mode == "firmware_lqr", pid_angle_limit_deg=pid_angle_limit_deg)
    if mode in EKF_MODES:
        from controllers.ekf_pid import EKFPIDController
        if PHYSICS_DT != 0.001 or GRAVITY_M_S2 != 9.81:
            raise ValueError("Stock EKF baseline requires 1 ms steps and gravity 9.81")
        return EKFPIDController("ekf_closed_loop" if mode == "ekf_lqr" else mode,
                                noise=noise, seed=seed, initial_xy_yaw=initial_xy_yaw,
                                horizontal_lqr=mode == "ekf_lqr", delays_ms=delays_ms,
                                pid_angle_limit_deg=pid_angle_limit_deg, flow_fault=flow_fault,
                                flow_audit=flow_audit, flow_gate=flow_gate, flow_gate_log=flow_gate_log)
    if mode in ("free_fall", "hover_ff"):
        return ConstantThrustController(0.0 if mode == "free_fall" else MASS_KG * GRAVITY_M_S2)
    raise ValueError(f"Unknown mode: {mode}")


def setup_simulation(mode, target_z_m=TARGET_Z_M, noise=False, seed=7, ranger=False, ranger_noise=False,
                     scene_path=ARENA_PATH, initial_position=INITIAL_POSITION, camera=None,
                     ekf_initial_xy_yaw=None, flow_fault=None, flow_audit=False, contact_reports=False,
                     flow_gate=None, flow_gate_log=False, delays_ms=None, pid_angle_limit_deg=STOCK_PID_ANGLE_LIMIT_DEG):
    """Open the scene, reference the drone, and start fixed-step physics.

    Missions pass their own scene, start position and camera (eye, target),
    and ekf_initial_xy_yaw to start the EKF there (kalman.initialX/Y/Yaw).
    """
    global _body, _motor_actuator, _ranger, _initial_position, _body_mass_kg
    _ranger = None
    # All Isaac Sim/USD imports occur after main() has started SimulationApp.
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import RigidPrim
    from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage, open_stage
    from isaacsim.core.utils.viewports import set_camera_view
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

    # Both WedgeBug mission entry points supply their start pose here, including the safety smoke.
    _body_mass_kg = MISSION_MASS_KG if ekf_initial_xy_yaw is not None else MASS_KG
    _initial_position = tuple(map(float, initial_position))
    controller = make_controller(mode, noise=noise, seed=seed, initial_xy_yaw=ekf_initial_xy_yaw,
                                 delays_ms=delays_ms, pid_angle_limit_deg=pid_angle_limit_deg,
                                 flow_fault=flow_fault, flow_audit=flow_audit, flow_gate=flow_gate, flow_gate_log=flow_gate_log)
    if not math.isfinite(_body_mass_kg) or _body_mass_kg <= 0:
        raise ValueError("Body mass must be positive and finite")
    if len(INERTIA_KGM2) != 3 or any(not math.isfinite(i) or i <= 0 for i in INERTIA_KGM2):
        raise ValueError("INERTIA_KGM2 must contain three positive finite moments")
    if 2 * max(INERTIA_KGM2) > sum(INERTIA_KGM2):
        raise ValueError("Principal moments must satisfy the inertia triangle inequality")
    for path in (scene_path, CRAZYFLIE_USD_PATH):
        if not path.is_file():
            raise FileNotFoundError(f"Required USD is missing: {path}")
    if not open_stage(str(scene_path)):
        raise RuntimeError(f"Could not open {scene_path}")
    stage = get_current_stage()
    if UsdGeom.GetStageUpAxis(stage) != "Z" or UsdGeom.GetStageMetersPerUnit(stage) != 1.0:
        raise ValueError("The arena must use meters and Z up")
    if not stage.GetPrimAtPath(PHYSICS_PRIM_PATH).IsA(UsdPhysics.Scene):
        raise RuntimeError(f"Arena has no PhysicsScene at {PHYSICS_PRIM_PATH}")

    root = add_reference_to_stage(str(CRAZYFLIE_USD_PATH), DRONE_PRIM_PATH)
    body_prim = stage.GetPrimAtPath(BODY_PRIM_PATH)
    if not body_prim or not body_prim.HasAPI(UsdPhysics.RigidBodyAPI):
        raise RuntimeError(f"No rigid body at {BODY_PRIM_PATH}")
    UsdGeom.XformCommonAPI(root).SetTranslate(Gf.Vec3d(*_initial_position))
    motor_positions = None
    _motor_actuator = None
    if mode in MOTOR_MODES:
        from actuators import MOTOR_POSITIONS_BODY_M, MotorActuator
        motor_positions = MOTOR_POSITIONS_BODY_M
    _use_single_body(stage, root, body_prim, motor_positions)
    if motor_positions is not None:
        import numpy as np
        cache = UsdGeom.XformCache()
        body_inverse = cache.GetLocalToWorldTransform(body_prim).GetInverse()
        for index, expected in enumerate(motor_positions, 1):
            visual = stage.GetPrimAtPath(f"{BODY_PRIM_PATH}/m{index}_visual")
            local = (cache.GetLocalToWorldTransform(visual) * body_inverse).ExtractTranslation()
            if not np.allclose(tuple(local)[:2], expected[:2], atol=1e-7):
                raise RuntimeError(f"M{index} visual and firmware geometry disagree")
            print(f"M{index} visual position in body [m]: {tuple(local)}", flush=True)
        bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        print(f"Drone world-aligned bbox: {bbox.ComputeWorldBound(root).ComputeAlignedRange()}", flush=True)
    rigid_paths = [str(p.GetPath()) for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if rigid_paths != [BODY_PRIM_PATH] or any(p.IsA(UsdPhysics.Joint) for p in Usd.PrimRange(root)):
        raise RuntimeError("Expected exactly one rigid body and no active joints")
    # Small contact margins suit the drone's centimeter-scale collider.
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            collision = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            collision.CreateContactOffsetAttr(0.001)
            collision.CreateRestOffsetAttr(0.0)

    if contact_reports:
        from flow_test_scene import ContactLog
        ContactLog.enable(stage, BODY_PRIM_PATH)

    sim = SimulationContext(
        physics_dt=PHYSICS_DT,
        rendering_dt=PHYSICS_DT * RENDER_EVERY,
        stage_units_in_meters=1.0,
        physics_prim_path=PHYSICS_PRIM_PATH,
        backend="numpy",
        device="cpu",
    )
    sim.get_physics_context().set_gravity(-GRAVITY_M_S2)
    if ranger:
        # Verified Isaac Sim 5.1 API; required for queries in headless runs too.
        sim.get_physics_context().set_enable_scene_query_support(True)
    _body = RigidPrim(BODY_PRIM_PATH, name="crazyflie_body", reset_xform_properties=False)
    reset_runtime(sim, controller)
    if ranger:
        from ranger import MultiRanger, PhysXRaycaster
        _ranger = MultiRanger(PhysXRaycaster((DRONE_PRIM_PATH,)), noise=ranger_noise, seed=seed)
        print(f"Multi-ranger: {_ranger.settings()}", flush=True)
    if mode in MOTOR_MODES:
        _motor_actuator = MotorActuator(_body)
        print("Firmware PID: 1 kHz tick, position 100 Hz, attitude/rate 500 Hz; "
              f"gyro LPF {controller.gyro_filter_hz:g} Hz; 47-17 force model", flush=True)
    if camera is not None:
        set_camera_view(eye=list(camera[0]), target=list(camera[1]))
    elif mode in ("altitude_pid",) + MOTOR_MODES:
        # Frame takeoff and hover from -X so the +X green pillar does not
        # occlude the drone at the origin or during the demo's +X movement.
        set_camera_view(eye=[-1.5, -1.5, max(1.2, target_z_m + 0.4)],
                        target=[0.0, 0.0, (INITIAL_POSITION[2] + target_z_m) / 2])
    else:
        set_camera_view(eye=[1.0, -1.0, 0.7], target=list(INITIAL_POSITION))
    print(f"Scene: {scene_path}\nDrone: {CRAZYFLIE_USD_PATH}\nBody: {BODY_PRIM_PATH}", flush=True)
    print(f"Mode: {mode}; mass: {_body_mass_kg:.6f} kg", flush=True)
    if mode in EKF_MODES:
        print(f"Sensors: {controller.suite.settings()}", flush=True)
        print("Stock EKF: predict 100 Hz; worker 1 kHz; FIFO updates; previous worker state to PID", flush=True)
    if mode == "altitude_pid":
        print(f"Target Z: {target_z_m:.3f} m; PID gains: {ALTITUDE_KP}, {ALTITUDE_KI}, {ALTITUDE_KD}; "
              f"thrust limit: {MAX_THRUST_N:.6f} N", flush=True)
    return sim, controller


def write_mission_summary(demo, csv_path, angle_limits=None):
    """<flight CSV>.summary.json beside the flight CSV, for real/compare_runs.py."""
    if csv_path is None:
        return
    import json
    summary = dict(demo.summary(), mission_file=demo.mission.source, height_m=demo.target_z_m,
                   nav=dict(demo.mission.nav))
    summary.update(angle_limits or {})
    Path(csv_path).with_suffix(".summary.json").write_text(json.dumps(summary, indent=2, default=str) + "\n")


def main():
    # GUI is the default. Optional bounded/headless runs support smoke checks.
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("free_fall", "hover_ff", "altitude_pid") + MOTOR_MODES, default=MODE)
    parser.add_argument("--target-z", type=float,
                        help=f"Target altitude in meters (default: the mission file's height, else {TARGET_Z_M})")
    parser.add_argument("--headless", action="store_true", help="Run without a window")
    parser.add_argument("--steps", type=int, default=0, help="Exit after N physics steps; 0 runs until closed")
    parser.add_argument("--demo", action="store_true", help="Firmware PID: takeoff, hover, then move to X=0.5 m")
    parser.add_argument("--hover-seconds", type=float, default=DEMO_HOVER_S,
                        help="Hover duration for --demo, in simulation seconds (default: %(default)s)")
    parser.add_argument("--csv", type=Path, help="Firmware PID flight log, one row per physics step")
    parser.add_argument("--noise", choices=("off", "on"),
                        help="Bench-measured IMU/Flow/ToF noise (default: on in EKF modes, off otherwise)")
    parser.add_argument("--seed", type=int, default=7, help="Sensor noise seed; independent EKF and Ranger RNG streams")
    parser.add_argument("--scene", choices=("arena", "flow-empty"), default="arena")
    parser.add_argument("--ranger", choices=("off", "on"), default="on",
                        help="Five-direction geometric ranging; only --mission avoids obstacles with it (default: on)")
    parser.add_argument("--ranger-noise", choices=("off", "on"),
                        help="Bench-measured Multi-ranger noise, separate from --noise (default: on with --ranger on)")
    parser.add_argument("--ranger-csv", type=Path, help="10 Hz Ranger log; defaults beside flight CSV")
    parser.add_argument("--mission", help="WedgeBug navigation mission in its own scene, an alternative to --demo: "
                        "a name in sim/navigation/missions.py, or a real-drone mission file such as "
                        "real/missions/one_box.json")
    parser.add_argument("--nav", action="append", default=[], metavar="NAME=VALUE",
                        help="Navigator setting by the drone's wbnav name, as real/wedgebug_mission.py --nav "
                        "(e.g. --nav vCruise=0.3); repeatable")
    parser.add_argument("--baseline", action="store_true",
                        help="Baseline navigator without timestamped ranger frames, as the drone runner's --baseline")
    parser.add_argument("--navigator", choices=("firmware", "python"), default="firmware",
                        help="Mission navigator: the C core in cffirmware, or the Python reference port")
    parser.add_argument("--safety", choices=("off", "on"), default="off",
                        help="Optional horizontal Primary/Backup supervision for --mission (default: off)")
    parser.add_argument("--safety-brake-accel", type=float, default=.5,
                        help="Assumed minimum braking deceleration [m/s^2]; validate in PhysX")
    parser.add_argument("--safety-brake-response", type=float, default=.2,
                        help="Assumed PID braking response delay [s]; validate in PhysX")
    parser.add_argument("--safety-backup-brake-accel", type=float, default=.5)
    parser.add_argument("--safety-backup-brake-response", type=float, default=.25)
    parser.add_argument("--realtime", action="store_true",
                        help="Never run faster than wall-clock time (missions run somewhat slower; "
                             "replay_mission.py replays a logged run at exactly 1x)")
    parser.add_argument("--start-paused", action="store_true",
                        help="Open the window paused; the run starts when Play is pressed")
    from flow_faults import add_flow_arguments, config_from_args
    from flow_gate import add_gate_arguments, gate_from_args
    add_flow_arguments(parser)
    add_gate_arguments(parser)
    parser.add_argument("--comparison-demo", action="store_true",
                        help="Fixed-time hover and 0.5 m step for matched PID/LQR comparisons")
    parser.add_argument("--delay-ms", type=int, default=0,
                        help="Additional Flow and ToF delivery delay; EKF modes only")
    parser.add_argument("--pid-angle-limit-deg", type=float, metavar="DEG",
                        help="Horizontal PID per-axis limit in (0, 30] degrees (stock 20, comparison demo 10)")
    args = parser.parse_args()
    mission = nav_settings = None
    if args.mission:
        from navigation.missions import apply_mission_settings, get_mission, parse_nav_settings
        from navigation.params import default_params
        try:
            mission = get_mission(args.mission)
            nav_settings = parse_nav_settings(args.nav)
            apply_mission_settings(default_params(), mission, nav_settings)  # bad names fail before Isaac starts
        except (ValueError, OSError) as error:
            parser.error(str(error))
    elif args.nav or args.baseline:
        parser.error("--nav and --baseline require --mission")
    if args.target_z is None:
        args.target_z = mission.height if mission is not None and mission.height is not None else TARGET_Z_M
    if args.delay_ms < 0 or args.delay_ms > 200:
        parser.error("--delay-ms must be in [0,200]")
    if args.delay_ms and args.mode not in EKF_MODES:
        parser.error("--delay-ms requires an EKF mode")
    if args.comparison_demo:
        args.demo = True
    delays_ms = {"flow": args.delay_ms, "tof": args.delay_ms} if args.delay_ms else None
    if args.pid_angle_limit_deg is not None and args.mode not in MOTOR_MODES:
        parser.error("--pid-angle-limit-deg requires a firmware controller mode")
    try:
        pid_limit = resolve_pid_angle_limit(args.pid_angle_limit_deg, args.comparison_demo)
    except ValueError as exc:
        parser.error(str(exc))
    if args.trajectory != "hover-move":
        args.demo = True
    if (args.flow_fault != "off" or args.flow_audit or args.trajectory != "hover-move"
        or args.flow_gate or args.flow_gate_log or args.scene == "flow-empty") and (
        args.mode not in EKF_MODES or args.mission or not args.demo
    ):
        parser.error("Flow faults/audit/shuttles require an EKF demo, without --mission")
    if args.flow_fault != "off" and args.scene != "flow-empty":
        parser.error("Fault flights require --scene flow-empty")
    try:
        flow_fault = config_from_args(args, args.hover_seconds)
        flow_gate = gate_from_args(args)
    except ValueError as exc:
        parser.error(str(exc))
    if args.safety == "on" and not args.mission:
        parser.error("--safety on currently requires --mission")
    if args.safety == "on" and args.baseline:
        parser.error("--safety on uses timestamped ranger frames; it cannot run with --baseline")
    for value in (args.safety_brake_accel, args.safety_backup_brake_accel):
        if not math.isfinite(value) or value <= 0:
            parser.error("Safety braking accelerations must be finite and positive")
    for value in (args.safety_brake_response, args.safety_backup_brake_response):
        if not math.isfinite(value) or value < 0:
            parser.error("Safety response delays must be finite and nonnegative")
    if not math.isfinite(args.hover_seconds) or args.hover_seconds <= 0:
        parser.error("--hover-seconds must be positive and finite")
    if args.steps < 0:
        parser.error("--steps cannot be negative")
    if args.start_paused and args.headless:
        parser.error("--start-paused waits for the window's Play button: run without --headless")
    if not math.isfinite(args.target_z) or args.target_z <= 0:
        parser.error("--target-z must be positive and finite")
    if (args.demo or args.csv) and args.mode not in MOTOR_MODES:
        parser.error("--demo and --csv require a firmware controller mode")
    if args.noise == "on" and args.mode not in EKF_MODES:
        parser.error("--noise on requires an EKF mode")
    if args.seed < 0:
        parser.error("--seed must be nonnegative")
    if args.ranger == "off" and (args.ranger_csv or args.ranger_noise == "on"):
        parser.error("--ranger-csv and --ranger-noise on require --ranger on")
    # Measured sensor noise is on by default wherever that sensor model is used.
    if args.noise is None:
        args.noise = "on" if args.mode in EKF_MODES else "off"
    if args.ranger_noise is None:
        args.ranger_noise = args.ranger
    if mission is not None:
        if args.demo or args.mode not in MOTOR_MODES:
            parser.error("--mission needs a firmware controller mode and replaces --demo")
        if args.ranger == "off":
            parser.error("--mission navigates with the Multi-ranger and requires --ranger on")
        if mission.psi0_deg:
            parser.error("Isaac Sim missions take off facing +x: the mission's psi0_deg must be 0")
        if not (SIM_DIR / "scenes" / mission.scene).is_file():
            parser.error(f"Missing scenes/{mission.scene}; build it with "
                         f"/isaac-sim/python.sh sim/build_mission_scene.py --mission {args.mission}")

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless} if args.headless else GUI_CONFIG)
    logger = ranger_logger = contacts = None
    demo = None
    csv_path = None
    try:
        import numpy as np
        setup_kwargs = dict(ranger=args.ranger == "on", ranger_noise=args.ranger_noise == "on",
                            delays_ms=delays_ms, pid_angle_limit_deg=pid_limit)
        if mission is None:
            scene_path = ARENA_PATH
            if args.scene == "flow-empty":
                from flow_test_scene import make_empty_scene, ContactLog
                scene_path, _ = make_empty_scene(ARENA_PATH, SIM_DIR.parent/"build/demo_live/flow_empty.usda")
            sim, controller = setup_simulation(args.mode, args.target_z, noise=args.noise == "on", seed=args.seed,
                                               flow_fault=flow_fault, flow_audit=args.flow_audit,
                                               flow_gate=flow_gate, flow_gate_log=args.flow_gate_log,
                                               scene_path=scene_path, contact_reports=args.scene == "flow-empty", **setup_kwargs)
        else:
            sim, controller = setup_simulation(
                args.mode, args.target_z, noise=args.noise == "on", seed=args.seed, **setup_kwargs,
                scene_path=SIM_DIR / "scenes" / mission.scene,
                initial_position=(mission.start[0], mission.start[1], MISSION_START_Z_M),
                camera=mission_camera(mission), ekf_initial_xy_yaw=(mission.start[0], mission.start[1], 0.0))
        angle_limits = getattr(controller, "angle_limits", {})
        if mission is not None:
            from flight_demo import FlightLog
            from mission_flight import WedgeBugMission
            from navigation.missions import apply_mission_settings
            from navigation.params import default_params
            safety_config = None
            if args.safety == "on":
                from safety import SafetyConfig
                safety_config = SafetyConfig(noise_std=_ranger.std_m if _ranger.noise else 0.,
                    brake_accel=args.safety_brake_accel, brake_response=args.safety_brake_response,
                    backup_brake_accel=args.safety_backup_brake_accel,
                    backup_brake_response=args.safety_backup_brake_response)
            p = apply_mission_settings(default_params(), mission, nav_settings)
            demo = WedgeBugMission(mission, p, args.target_z, backend=args.navigator,
                                   use_estimate=args.mode in ("ekf_closed_loop", "ekf_lqr"), safety_config=safety_config,
                                   timestamped=not args.baseline)
            suffix = ("_baseline" if args.baseline else "") + ("_safety" if safety_config is not None else "")
            suffix += f"_seed{args.seed}"  # one file per noise realization: repeated seeds do not overwrite
            csv_path = args.csv or SIM_DIR.parent / f"build/missions/{mission.name}_{args.mode}{suffix}.csv"
            logger = FlightLog(csv_path)
            print(f"Mission: {mission.name}, {args.navigator} navigator"
                  f"{', baseline (no timestamped ranger frames)' if args.baseline else ''}; "
                  f"height {args.target_z:.2f} m; settings {mission.nav | nav_settings or 'default'}", flush=True)
            print(f"Flight CSV: {csv_path}", flush=True)
            if safety_config is not None:
                print("Safety: ON; horizontal-only; configured braking bounds await PhysX calibration", flush=True)
        elif args.demo or args.csv:
            from flight_demo import FlightLog, HoverMoveDemo, make_timed_demo
            if args.demo:
                demo = (make_timed_demo(args.trajectory, args.target_z, args.hover_seconds)
                        if args.comparison_demo or args.mode in EKF_MODES else HoverMoveDemo(args.target_z, args.hover_seconds))
            default_csv = (f"build/demo_live/{args.mode}_noise_{args.noise}.csv"
                           if args.mode in EKF_MODES else "build/firmware_pid/demo.csv")
            if args.trajectory != "hover-move" or flow_fault.kind != "off":
                suffix = f"_{flow_fault.spike_amplitude:g}" if flow_fault.kind == "spike" else ""
                default_csv = f"build/demo_live/{args.trajectory}_{args.mode}_noise_{args.noise}_{flow_fault.kind}{suffix}.csv"
            csv_path = args.csv or SIM_DIR.parent / default_csv
            logger = FlightLog(csv_path)
            print(f"Flight CSV: {csv_path}", flush=True)
        if args.scene == "flow-empty" and csv_path is not None:
            contacts = ContactLog(csv_path.with_suffix(".contacts.csv"), angle_limits)
        if _ranger is not None:
            from ranger import RangerLog
            ranger_path = args.ranger_csv or (csv_path.with_suffix(".ranger.csv") if csv_path else
                                             SIM_DIR.parent / "build/demo_live" / f"{args.mode}.ranger.csv")
            if csv_path is not None and ranger_path.resolve() in (
                csv_path.resolve(), csv_path.with_suffix(".measurements.csv").resolve()
            ):
                raise ValueError("Ranger CSV must differ from flight and EKF measurement CSV paths")
            ranger_logger = RangerLog(ranger_path, _ranger, angle_limits)
            print(f"Ranger CSV: {ranger_path}", flush=True)
        target = {"position_m": (INITIAL_POSITION[0], INITIAL_POSITION[1], args.target_z)}
        print_every = round(1.0 / (PRINT_HZ * PHYSICS_DT))
        if args.start_paused:
            sim.pause()  # no physics step has run: Play starts the run from the beginning
            print("Paused: press Play in the Isaac Sim window to start", flush=True)
        pace_origin = None  # --realtime: the wall-clock time of simulation time 0
        behind_s = 0.0      # --realtime: how far the simulation fell behind the wall clock
        steps = 0
        needs_reset = False
        reported = False
        while app.is_running():
            # Continue processing window events while the timeline is paused.
            if not sim.is_playing():
                needs_reset = needs_reset or sim.is_stopped()
                pace_origin = None
                sim.render()
                continue
            if needs_reset:
                if ranger_logger is not None:
                    ranger_logger.close()  # Persist counts before sensor reset.
                reset_runtime(sim, controller)
                steps = 0
                behind_s = 0.0
                needs_reset = False
                reported = False
                if demo is not None:
                    demo.reset()
                if logger is not None:
                    logger.close()
                    logger = FlightLog(csv_path)  # A fresh CSV for the restarted episode.
                if contacts is not None:
                    contacts.close()
                    contacts = ContactLog(csv_path.with_suffix(".contacts.csv"), angle_limits)
                if ranger_logger is not None:
                    ranger_logger = RangerLog(ranger_path, _ranger, angle_limits)

            state = read_state(steps * PHYSICS_DT)
            if args.scene == "flow-empty" and (not np.isfinite(state["position_m"]).all() or np.linalg.norm(state["position_m"]) > 20.):
                raise RuntimeError("Flight left the empty-scene position bound")
            ranger_packets = sample_ranger(state)
            if ranger_logger is not None:
                ranger_logger.write(ranger_packets)
            if demo is not None:
                target = demo.target(state)
            command = controller.compute(state, target)
            apply_command(command)
            if mission is not None and "estimate" in command:
                demo.observe_estimate(command["estimate"])
            if logger is not None:
                logger.write(state, target, command, demo.phase if demo else "hold",
                             demo.log_fields() if mission is not None else None)
            if contacts is not None:
                contacts.time_s = (steps+1)*PHYSICS_DT
            sim.step(render=False)  # Exactly one 1 ms physics step per command.
            steps += 1
            if steps % print_every == 0:
                state = read_state(steps * PHYSICS_DT)
                x, y, z = state["position_m"]
                vz = state["linear_velocity_m_s"][2]
                status = f"  {demo.phase} {demo.nav.mode} {demo.nav.phase}" if mission is not None else ""
                if mission is not None and demo.safety is not None:
                    status += f" Safety:{demo.safety.state} {demo.safety.reason}"
                print(f"t={state['time_s']:.3f} s  position=({x:.5f}, {y:.5f}, {z:.5f}) m  "
                      f"vz={vz:.4f} m/s  thrust={command['total_thrust_N']:.5f} N{status}", flush=True)
                if _ranger is not None and _ranger.latest is not None:
                    values = " ".join(f"{r['direction']}={r['range_mm'] if r['valid'] else 'invalid'}"
                                      for r in _ranger.latest)
                    print(f"Ranger [mm] sample t={_ranger.latest[0]['sample_time_s']:.3f}: {values}", flush=True)
            if steps % RENDER_EVERY == 0:
                sim.render()  # UI/render update only, with physics disabled.
                if args.realtime:
                    # Wait while ahead of the wall clock. When behind, carry on from there
                    # (re-anchor) rather than racing to catch up.
                    now = time.perf_counter()
                    if pace_origin is None or now > pace_origin + steps * PHYSICS_DT:
                        if pace_origin is not None:
                            behind_s += now - (pace_origin + steps * PHYSICS_DT)
                        pace_origin = now - steps * PHYSICS_DT
                    time.sleep(pace_origin + steps * PHYSICS_DT - now)
            if mission is not None and demo.done and not reported:
                print(f"Mission summary: {demo.summary()}", flush=True)
                if args.realtime:
                    print(f"Real time: {steps * PHYSICS_DT:.1f} s simulated in "
                          f"{steps * PHYSICS_DT + behind_s:.1f} s of wall-clock time", flush=True)
                write_mission_summary(demo, csv_path, angle_limits)
                reported = True
            if args.steps and steps >= args.steps:
                break
            if args.headless and demo is not None:
                limit_s = getattr(demo, "time_limit_s", args.hover_seconds + 30.0)
                if demo.done:
                    print("MISSION_COMPLETE" if mission is not None else "FIRMWARE_DEMO_COMPLETE", flush=True)
                    break
                if steps * PHYSICS_DT >= limit_s:
                    raise RuntimeError(f"Demo did not complete within {limit_s:g} simulation seconds")
        if mission is not None and not reported:
            print(f"Mission summary (incomplete): {demo.summary()}", flush=True)
            write_mission_summary(demo, csv_path, angle_limits)
        if app.is_running():
            sim.stop()
    except KeyboardInterrupt:
        pass
    except Exception:
        # Print errors before Kit shutdown, which may terminate Python itself.
        import traceback

        traceback.print_exc()
        import omni.kit.app
        omni.kit.app.get_app().post_quit(1)
        raise
    finally:
        try:
            if demo is not None and mission is not None and demo.safety is not None and csv_path is not None:
                demo.write_safety_report(csv_path.with_suffix(".safety.json"), angle_limits)
        finally:
            if logger is not None:
                logger.close()
            if ranger_logger is not None:
                ranger_logger.close()
            if contacts is not None:
                contacts.close()
                print(f"Contacts: {contacts.summary()}", flush=True)
            app.close()


if __name__ == "__main__":
    main()
