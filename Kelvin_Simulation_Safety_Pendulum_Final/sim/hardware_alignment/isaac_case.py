#!/usr/bin/env python3
"""SIMULATION ONLY. Baseline real-protocol braking or hardware-native v5 navigation.

Do not infer fitted plant parameters from the empirical stopping regression.
Keep PID, force conversion and physical baseline unchanged until this baseline
has been compared with the real reference. Save results before Kit shutdown.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import traceback

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'sim'))
from sim.hardware_alignment.reference import metrics
from sim.hardware_alignment.native_v5 import NativeV5


def clean_json(value):
    if isinstance(value, dict):
        return {str(k): clean_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean_json(v) for v in value]
    if isinstance(value, np.ndarray):
        return clean_json(value.tolist())
    if isinstance(value, np.generic):
        return clean_json(value.item())
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def run(args):
    args.output.mkdir(parents=True, exist_ok=False)
    app = None
    rows = []
    report = dict(status='failed', error='not_started', scenario=args.scenario, method=args.method,
                  feedback=args.feedback, speed_command_m_s=args.speed, hardware_ready=False,
                  estimator_exercised=args.feedback=='ekf', estimate_is_truth_alias=args.feedback=='truth',
                  physics_parameters_fitted=False, noise=args.noise, seed=args.seed)
    try:
        from isaacsim import SimulationApp
        app = SimulationApp({'headless': not args.gui})
        import run_sim as runtime
        from controllers.firmware_pid import rotation_and_rpy
        from estimators.firmware_ekf import state_dict
        from navigation.missions import Mission
        from navigation.geometry import obstacle_distance
        from build_mission_scene import build_mission_scene
        start = (3.,4.); goal = (6.,4.)
        obstacles = () if args.scenario != 'box' else (
            dict(kind='box', name='Box', center=(4.8,4.), size=(.6,.6)),)
        mission = Mission('hardware_alignment', 'Real-protocol baseline', (0.,12.), (0.,8.),
                          obstacles, start, (), goal, 'scene.usd', obstacle_height=.6)
        scene = args.output/'scene.usd'
        build_mission_scene(mission, scene)
        mode = 'firmware_pid' if args.feedback == 'truth' else 'ekf_closed_loop'
        sim, controller = runtime.setup_simulation(mode, target_z_m=.3, noise=args.noise == 'on',
            seed=args.seed, ranger=args.scenario != 'braking', ranger_noise=args.noise == 'on',
            scene_path=scene, initial_position=(*start, runtime.INITIAL_POSITION[2]),
            ekf_initial_xy_yaw=(*start,0.))
        nav = None if args.scenario == 'braking' else NativeV5(args.method == 'on', speed=args.speed,
            follow=.1, sweep=.3, start=start, goal=goal)
        phase = 'settle'; stable_since = nav_start = brake_start = None
        arrive_start = hold_start = None; hold_xy = None; hold_yaw = 0.
        target = dict(position_m=(*start,.3), yaw_rad=0.)
        minimum_gap = math.inf; collided = False; arrived = False; nav_fields = {}
        environment = mission.environment()
        last_sequence = 0; hit_diagnostics = {}
        for tick in range(150001):
            now = tick*runtime.PHYSICS_DT
            truth = runtime.read_state(now)
            for packet in runtime.sample_ranger(truth):
                hit_diagnostics[packet['direction']] = packet.get('hit_prim','')
            estimate = truth if args.feedback == 'truth' else state_dict(controller.ekf.external_state)
            pos = np.asarray(truth['position_m']); vel = np.asarray(truth['linear_velocity_m_s'])
            ep = np.asarray(estimate['position_m']); ev = np.asarray(estimate['linear_velocity_m_s'])
            _, erpy = rotation_and_rpy(estimate['orientation_wxyz'])
            R, rpy = rotation_and_rpy(truth['orientation_wxyz'])
            if not np.isfinite(np.r_[pos, vel, ep, ev, rpy, erpy]).all():
                raise RuntimeError('Nonfinite simulation / estimator state')
            if tick % 20 == 0:
                if phase == 'settle':
                    stable = np.linalg.norm(ep-np.array([*start,.3])) < .1 and np.linalg.norm(ev) < .1
                    stable_since = (now if stable_since is None else stable_since) if stable else None
                    if stable_since is not None and now-stable_since >= 1.-1e-9:
                        phase = 'cruise' if nav is None else 'navigate'
                        nav_start = now
                    elif now >= 20.:
                        raise RuntimeError('Baseline takeoff/settle did not complete in 20 s')
                if phase == 'cruise' and now-nav_start >= 3.-1e-9:
                    phase = 'brake'; brake_start = now
                if phase in ('cruise','brake'):
                    u = args.speed if phase == 'cruise' else 0.
                    target = dict(position_m=(*start,.3), velocity_body_m_s=(u,0.), yaw_rate_rad_s=0.)
                elif phase == 'navigate':
                    snapshot = truth['ranger']
                    raw = [snapshot['range.'+direction] if snapshot['ranger_frame_seq'] else math.nan
                           for direction in ('front','left','back','right')]
                    last_sequence = int(snapshot['ranger_frame_seq'])
                    delivery = snapshot['ranger_delivery_time_s']
                    nav_fields = nav.step(now-nav_start, [*ep[:2],*ev[:2],erpy[2]],raw,last_sequence,
                                          delivery-nav_start if math.isfinite(delivery) else 0.)
                    # Same final 1 m/s / pi rad/s caps as the hardware app.
                    u = np.array([nav_fields['vx_cmd'],nav_fields['vy_cmd']])
                    norm = float(np.linalg.norm(u))
                    if norm > 1.:
                        u /= norm
                    target = dict(position_m=(*start,.3), velocity_body_m_s=u,
                                  yaw_rate_rad_s=float(np.clip(nav_fields['yaw_rate_cmd'],-math.pi,math.pi)))
                    if nav_fields['landing_reason']:
                        report['landing_requested_reason'] = int(nav_fields['landing_reason'])
                        phase = 'landing_requested'
                    elif int(nav_fields['nav_mode']) == 3:
                        arrive_start = now; phase = 'arrive'
                        arrived = nav_fields['targets_reached'] == 1 and nav_fields['targets_unreachable'] == 0
                elif phase == 'arrive':
                    target = dict(position_m=(*start,.3), velocity_body_m_s=(0.,0.), yaw_rate_rad_s=0.)
                    if np.linalg.norm(ev[:2]) < .05 or now-arrive_start > 3.:
                        hold_start = now; hold_xy = ep[:2].copy(); hold_yaw = float(erpy[2]); phase = 'hold'
                elif phase == 'hold':
                    target = dict(position_m=(*hold_xy,.3), yaw_rad=hold_yaw)
            command = controller.compute(truth, target)
            runtime.apply_command(command)
            gap = None
            if args.scenario == 'box':
                gap = float(obstacle_distance(environment, pos[:2])[0])-.07
                minimum_gap = min(minimum_gap,gap)
                collided = collided or gap <= 0.
            if tick % 20 == 0 or collided:
                body_u = target.get('velocity_body_m_s',(0.,0.))
                row = dict(t=now, phase=phase, x=float(pos[0]), y=float(pos[1]), z=float(pos[2]),
                           vx=float(vel[0]), vy=float(vel[1]), vz=float(vel[2]), yaw_deg=math.degrees(float(rpy[2])),
                           ex=float(ep[0]), ey=float(ep[1]), ez=float(ep[2]), evx=float(ev[0]), evy=float(ev[1]),
                           eyaw_deg=math.degrees(float(erpy[2])), command_forward_m_s=float(body_u[0]),
                           command_left_m_s=float(body_u[1]), command_yaw_rate_rad_s=float(target.get('yaw_rate_rad_s',0.)),
                           tilt_deg=math.degrees(math.acos(float(np.clip(R[2,2],-1,1)))),
                           saturated=bool(command['saturated']), ranger_sequence=last_sequence,
                           body_gap_m=gap)
                for key in NativeV5.fields:
                    row[key] = nav_fields.get(key)
                # Motor telemetry identifies clipping; don't infer it from tilt.
                for i,value in enumerate(command['motor_commands_applied']):
                    row[f'motor_{i+1}'] = int(value)
                if args.scenario != 'braking':
                    for key, value in truth['ranger'].items():
                        row[key] = value
                    row['front_hit_diagnostic'] = hit_diagnostics.get('front','')
                rows.append(row)
            if collided or phase == 'landing_requested':
                break
            if brake_start is not None and now-brake_start >= 4.-1e-9:
                break
            if hold_start is not None and now-hold_start >= 3.-1e-9:
                break
            if nav_start is not None and now-nav_start >= 120.-1e-9:
                break
            sim.step(render=args.gui and tick % 20 == 0)
        report.update(status='measured',error='', arrived=bool(arrived), collision=bool(collided),
            terminal_phase=phase, min_geometric_body_gap_m=minimum_gap if math.isfinite(minimum_gap) else None,
            nav_start_s=nav_start, brake_start_s=brake_start,
            nav_seconds=arrive_start-nav_start if arrive_start is not None else (now-nav_start if nav_start is not None else None),
            final_true_goal_distance_m=float(np.linalg.norm(pos[:2]-goal)),
            final_estimated_goal_distance_m=float(np.linalg.norm(ep[:2]-goal)),
            model=dict(mass_kg=runtime.MASS_KG, inertia_kgm2=list(runtime.INERTIA_KGM2),
                       motor_profile='47-17 / CONFIG_CRAZYFLIE_21_PLUS', motor_lag_s=0., drag_model='none',
                       pid_gains_changed=False, d_sweep_m=.3, follow_speed_m_s=.1, height_m=.3),
            startup_scope='Existing Isaac position-controlled takeoff/settle; hardware mode-transition equivalence not established.',
            collision_scope='7 cm horizontal geometric body envelope; not a PhysX contact-event claim.',
            safety_scope='Hardware NAVIGATE C code reused; hardware supervisor / radio / landing state machine not emulated.',
            native_v5=nav.manifest if nav else None, final_navigation=nav_fields)
        if args.scenario == 'braking':
            if brake_start is None:
                raise RuntimeError('No zero-reference event')
            tt = np.array([r['t']-brake_start for r in rows])
            for name, fields in (('truth',('x','y','z','vx','vy','yaw_deg')),
                                 ('estimate',('ex','ey','ez','evx','evy','eyaw_deg'))):
                result, _ = metrics(tt, *[[r[k] for r in rows] for k in fields])
                report[name+'_metrics'] = result
            report['actual_cruise_seconds'] = brake_start-nav_start
            report['protocol_complete'] = abs(brake_start-nav_start-3.) < .001 and now-brake_start >= 3.99
    except BaseException as error:
        report.update(status='failed', error=f'{type(error).__name__}: {error}')
        (args.output/'exception.txt').write_text(traceback.format_exc())
        traceback.print_exc()
    finally:
        if rows:
            with (args.output/'trace.csv').open('w') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        sources = [Path(__file__), Path(__file__).with_name('reference.py'), ROOT/'sim/run_sim.py',
                   ROOT/'sim/controllers/firmware_pid.py',ROOT/'sim/controllers/ekf_pid.py',
                   ROOT/'sim/actuators.py',ROOT/'sim/sensors.py',ROOT/'sim/ranger.py',
                   ROOT/'src/modules/src/controller/controller_pid.c',
                   ROOT/'src/modules/src/controller/position_controller_pid.c',
                   ROOT/'build/include/generated/autoconf.h']
        report['source_sha256'] = {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                                   for p in sources if p.is_file()}
        try:
            import _cffirmware
            binary = Path(_cffirmware.__file__)
            report['firmware_binding'] = dict(path=str(binary),sha256=hashlib.sha256(binary.read_bytes()).hexdigest())
        except ImportError:
            report['firmware_binding'] = None
        temporary = args.output/'result.json.tmp'
        temporary.write_text(json.dumps(clean_json(report),indent=2,allow_nan=False)+'\n')
        temporary.replace(args.output/'result.json')
        print('HARDWARE_ALIGNMENT_CASE='+str(args.output/'result.json'),flush=True)
        if app is not None:
            app.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--scenario',choices=('braking','empty','box'),default='braking')
    parser.add_argument('--method',choices=('off','on'),default='off')
    parser.add_argument('--speed',type=float,choices=(.1,.3,.5),default=.1)
    parser.add_argument('--feedback',choices=('truth','ekf'),default='truth')
    parser.add_argument('--noise',choices=('off','on'),default='off')
    parser.add_argument('--seed',type=int,default=1206)
    parser.add_argument('--gui',action='store_true')
    args = parser.parse_args()
    if args.feedback == 'truth' and args.noise == 'on':
        parser.error('IMU/Flow/ToF noise requires --feedback ekf')
    run(args)


if __name__ == '__main__':
    main()
