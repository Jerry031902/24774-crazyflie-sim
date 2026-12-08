#!/usr/bin/env python3
"""Simulation-only popup transfer after the nominal v5 integration baseline.

OFF writes one world schedule; ON reuses it. An identical ramp/steady-cruise
fixture establishes the initial condition before either navigator is tested.
No PID, WedgeBug, Safety source, sensor period or physical parameter is tuned.
"""
import argparse
import csv
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import sys
import traceback

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'sim'))
from sim.hardware_alignment.native_v5 import NativeV5
from sim.hardware_alignment.isaac_case import clean_json
from sim.hardware_alignment.recovery import RetreatRecovery,raw_meters


def appearance_time(nav_start,delay=2.,period=.1):
    # Toggle two physics ticks before a normal sensor sample, so USD/PhysX
    # synchronization is not mistaken for an extra 100 ms ranging delay.
    return math.ceil((nav_start+delay)/period-1e-8)*period-.002


def protocol(speed,gap):
    return dict(speed_m_s=speed,gap_m=gap,height_m=.3,body_radius_m=.07,box_size_m=[.6,.6,.6],
                goal_xy_m=[15.,4.],follow_m_s=.1,d_sweep_m=.3,ramp_command_slope_m_s2=.2,
                steady_cruise_s=2.,popup_delay_from_nav_s=2.,random_noise=False)


def run(args):
    args.output.mkdir(parents=True,exist_ok=False)
    app=None;recorder=None;record_start_tick=None;rows=[];report=dict(status='failed',error='not_started',method=args.method,
        hardware_ready=False,physics_parameters_fitted=False,protocol=protocol(args.speed,args.gap))
    report['safety_policy']='OFF' if args.method=='off' else (
        'native_v5_plus_experimental_retreat' if getattr(args,'recovery','none')=='retreat' else 'native_v5')
    settings=protocol(args.speed,args.gap)
    given=None
    prefix=hashlib.sha256();event=None;first_packet=None;interventions_before=0
    try:
        given=json.loads(args.schedule.read_text()) if args.schedule else None
        if given and given['protocol']!=settings:raise ValueError('OFF schedule uses a different protocol')
        from isaacsim import SimulationApp
        recording=bool(getattr(args,'record',False))
        app=SimulationApp({'headless':not args.gui,'width':1280,'height':720,
            **({'disable_viewport_updates':True} if recording else {})})
        import run_sim as runtime
        from controllers.firmware_pid import rotation_and_rpy
        from estimators.firmware_ekf import state_dict
        from navigation.missions import Mission
        from navigation.geometry import obstacle_distance
        from build_mission_scene import build_mission_scene
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import UsdGeom,UsdPhysics,Gf
        box=dict(kind='box',name='Box',center=(12.,4.),size=(.6,.6))
        mission=Mission('native_v5_popup','Exploratory native v5 popup',(0.,24.),(0.,8.),
                        (box,),(3.,4.),(),(15.,4.),'popup.usd',obstacle_height=.6)
        scene=args.output/'scene.usd';build_mission_scene(mission,scene)
        sim,pid=runtime.setup_simulation('ekf_closed_loop',target_z_m=.3,noise=False,ranger=True,
            ranger_noise=False,seed=1206,scene_path=scene,initial_position=(3.,4.,runtime.INITIAL_POSITION[2]),
            ekf_initial_xy_yaw=(3.,4.,0.))
        prim=get_current_stage().GetPrimAtPath('/World/Obstacles/Box')
        def toggle(value):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(bool(value))
            UsdGeom.Imageable(prim).GetVisibilityAttr().Set('inherited' if value else 'invisible')
        translate=next(op for op in UsdGeom.Xformable(prim).GetOrderedXformOps()
                       if op.GetOpType()==UsdGeom.XformOp.TypeTranslate)
        toggle(False)
        if recording:
            from sim.hardware_alignment.viewport_recording import ViewportRecording
            recorder=ViewportRecording(sim,app,args.output,args.record_fps,args.ffmpeg)
        nav=NativeV5(args.method=='on',speed=args.speed,follow=.1,sweep=.3,start=(3.,4.),goal=(15.,4.))
        recovery=RetreatRecovery() if args.method=='on' and getattr(args,'recovery','none')=='retreat' else None
        phase='settle';stable_since=ramp_start=nav_start=spawn_time=arrive_start=hold_start=None
        fields={};hit_paths={};hold_xy=None;hold_yaw=0.;arrived=collision=False;minimum=math.inf;environment=None
        target=dict(position_m=(3.,4.,.3),yaw_rad=0.)
        for tick in range(int((args.timeout+35)/.001)+1):
            now=tick*.001;truth=runtime.read_state(now)
            pos=np.asarray(truth['position_m']);vel=np.asarray(truth['linear_velocity_m_s'])
            if spawn_time is not None and event is None and now>=spawn_time-1e-9:
                if given:
                    center=given['box_center_m']
                else:
                    center=[float(pos[0]+.07+args.gap+.3),4.,.3]
                translate.Set(Gf.Vec3d(*center));toggle(True)
                environment=replace(mission,obstacles=({**box,'center':tuple(center[:2])},)).environment()
                event=dict(protocol=settings,appearance_requested_world_s=now,nav_start_world_s=nav_start,
                           box_center_m=list(center),box_near_face_x_m=center[0]-.3,
                           actual_requested_body_gap_m=float(center[0]-.3-pos[0]-.07),
                           synchronization_scope='USD enable requested 2 ms before normal range sample; '
                                                 'PhysX consumes stage updates on subsequent step.',
                           native_source_sha256=nav.manifest['firmware_sha256'])
                (args.output/'popup_plan.json').write_text(json.dumps(event,indent=2)+'\n')
                interventions_before=int(fields.get('interventions',0))
            packets=runtime.sample_ranger(truth)
            for packet in packets:hit_paths[packet['direction']]=packet.get('hit_prim','')
            if event:
                for p in packets:
                    if first_packet is None and p['direction']=='front' and p.get('hit_prim','').startswith('/World/Obstacles/Box'):
                        first_packet={k:p[k] for k in ('sample_time_s','delivery_time_s','range_mm','hit_prim')}
            estimate=state_dict(pid.ekf.external_state)
            ep=np.asarray(estimate['position_m']);ev=np.asarray(estimate['linear_velocity_m_s'])
            _,rpy=rotation_and_rpy(estimate['orientation_wxyz'])
            if not np.isfinite(np.r_[pos,vel,ep,ev,rpy]).all():raise RuntimeError('Nonfinite simulation state')
            if tick%20==0:
                if phase=='settle':
                    stable=np.linalg.norm(ep-[3.,4.,.3])<.1 and np.linalg.norm(ev)<.1
                    stable_since=(now if stable_since is None else stable_since) if stable else None
                    if stable_since is not None and now-stable_since>=1.-1e-9:
                        phase='precondition';ramp_start=now
                    elif now>=20.:raise RuntimeError('Precondition takeoff did not settle')
                if phase=='precondition':
                    speed=min(args.speed,.2*(now-ramp_start))
                    target=dict(position_m=(3.,4.,.3),velocity_body_m_s=(speed,0.),yaw_rate_rad_s=0.)
                    if now-ramp_start>=args.speed/.2+2.-1e-9:
                        phase='navigate';nav_start=now
                        spawn_time=given['appearance_requested_world_s'] if given else appearance_time(now)
                        if given and abs(given['nav_start_world_s']-now)>.001:
                            report['nav_start_schedule_mismatch']=True
                if phase=='navigate':
                    s=truth['ranger'];raw=[s['range.'+d] for d in ('front','left','back','right')]
                    paused=recovery is not None and recovery.paused
                    override=None
                    if paused:
                        override,rescan=recovery.update(now,ep[:2],ev[:2],[raw_meters(v) for v in raw],
                            s['ranger_frame_seq'],now-s['ranger_delivery_time_s'])
                        if rescan:nav.request_scan(*ep[:2],rpy[2],now-nav_start)
                        if recovery.state=='FAILED':phase='recovery_failed'
                    else:
                        fields=nav.step(now-nav_start,[*ep[:2],*ev[:2],rpy[2]],raw,s['ranger_frame_seq'],
                                        s['ranger_delivery_time_s']-nav_start)
                        if recovery is not None and recovery.trigger(now,fields):override=np.zeros(2)
                    fields.update(nav.diagnostics())
                    u=np.array([fields['vx_cmd'],fields['vy_cmd']]);norm=float(np.linalg.norm(u))
                    if norm>1.:u/=norm
                    if recovery is not None:u=recovery.filter(u)
                    if override is not None:u=override
                    target=dict(position_m=(3.,4.,.3),velocity_body_m_s=u,
                                yaw_rate_rad_s=0. if override is not None else float(np.clip(fields['yaw_rate_cmd'],-math.pi,math.pi)))
                    if not paused and fields['landing_reason']:phase='landing_requested'
                    elif not paused and fields['nav_mode']==3:
                        arrived=fields['targets_reached']==1 and fields['targets_unreachable']==0
                        phase='arrive' if arrived else 'unreachable';arrive_start=now
                elif phase=='arrive':
                    target=dict(position_m=(3.,4.,.3),velocity_body_m_s=(0.,0.),yaw_rate_rad_s=0.)
                    if np.linalg.norm(ev[:2])<.05 or now-arrive_start>3.:
                        hold_xy=ep[:2].copy();hold_yaw=float(rpy[2]);hold_start=now;phase='hold'
                elif phase=='hold':target=dict(position_m=(*hold_xy,.3),yaw_rad=hold_yaw)
            command=pid.compute(truth,target);runtime.apply_command(command)
            if event is None:
                prefix.update(np.r_[pos,vel,truth['orientation_wxyz'],truth['angular_velocity_rad_s'],
                                    command['motor_commands']].astype('<f8').tobytes())
            gap=float(obstacle_distance(environment,pos[:2])[0])-.07 if environment is not None else None
            if gap is not None:minimum=min(minimum,gap);collision=collision or gap<=0.
            terminal=collision or phase in ('unreachable','landing_requested','recovery_failed') or (
                hold_start is not None and now-hold_start>=3.-1e-9) or (
                nav_start is not None and now-nav_start>=args.timeout-1e-9)
            capture_due=False
            if recorder is not None and nav_start is not None:
                from sim.hardware_alignment.viewport_recording import frame_due
                if record_start_tick is None:record_start_tick=tick
                capture_due=frame_due(tick,record_start_tick,args.record_fps) or terminal
            if tick%20==0 or collision or capture_due:
                u=target.get('velocity_body_m_s',(0.,0.));s=truth['ranger']
                _,true_rpy=rotation_and_rpy(truth['orientation_wxyz'])
                row=dict(t=now,phase=phase,x=float(pos[0]),y=float(pos[1]),z=float(pos[2]),
                         vx=float(vel[0]),vy=float(vel[1]),ex=float(ep[0]),ey=float(ep[1]),
                         evx=float(ev[0]),evy=float(ev[1]),command_forward_m_s=float(u[0]),
                         command_left_m_s=float(u[1]),body_gap_m=gap,popup_active=event is not None,
                         yaw_deg=math.degrees(float(true_rpy[2])),eyaw_deg=math.degrees(float(rpy[2])),
                         front_raw_mm=s['range.front'],ranger_sequence=s['ranger_frame_seq'],
                         recovery_state=recovery.state if recovery else 'DISABLED',
                         ranger_sample_s=s['ranger_sample_time_s'],ranger_delivery_s=s['ranger_delivery_time_s'])
                for key in NativeV5.fields+NativeV5.diagnostic_fields:row[key]=fields.get(key)
                row.update(s)
                for direction in ('front','left','back','right','up'):
                    row['source_'+direction+'_hit']=hit_paths.get(direction,'')
                if tick%20==0 or collision:rows.append(row)
                if capture_due:recorder.capture(tick,row)
            if collision or phase in ('unreachable','landing_requested','recovery_failed'):break
            if hold_start is not None and now-hold_start>=3.-1e-9:break
            if nav_start is not None and now-nav_start>=args.timeout-1e-9:break
            sim.step(render=args.gui and tick%20==0)
        if event is None:raise RuntimeError('Popup did not occur; missing cases are not passes')
        report.update(status='measured',error='',arrived=arrived,collision=collision,terminal_phase=phase,
            nav_seconds=arrive_start-nav_start if arrive_start is not None else now-nav_start,
            min_geometric_body_gap_m=minimum,final_true_goal_distance_m=float(np.linalg.norm(pos[:2]-[15.,4.])),
            final_true_horizontal_speed_m_s=float(np.linalg.norm(vel[:2])),
            final_navigation=fields,popup=event,first_box_front_packet=first_packet,
            pre_popup_state_motor_sha256=prefix.hexdigest(),interventions_before_popup=interventions_before,
            native_v5=nav.manifest,speed_above_real_braking_campaign=args.speed>.5,
            navigation_diagnostics='Read-only getters of original C state; hit identities are diagnostic only, never controller inputs.',
            recovery=recovery.report() if recovery else None,
            model=dict(mass_kg=runtime.MASS_KG,inertia_kgm2=list(runtime.INERTIA_KGM2),
                       motor_profile='47-17',motor_lag_s=0.,drag_model='none',pid_gains_changed=False),
            scope='Exploratory Isaac stock EKF/no random noise + native v5, with optional simulation-only '
                  'retreat recovery explicitly identified by safety_policy and recovery fields. Shared ramp/steady-cruise '
                  'precondition precedes tested navigation. Instantaneous box insertion is a surrogate, '
                  'not a measured human insertion. Collision means a 7 cm geometric envelope overlaps '
                  'the box/walls, not a measured PhysX contact. Higher speed is not hardware calibrated.')
    except BaseException as error:
        report.update(status='failed',error=f'{type(error).__name__}: {error}')
        (args.output/'exception.txt').write_text(traceback.format_exc());traceback.print_exc()
    finally:
        if recorder is not None:
            try:report['viewport_capture']=recorder.finish()
            except BaseException as error:
                report['viewport_capture']={'status':'failed','error':f'{type(error).__name__}: {error}'}
                traceback.print_exc()
        if rows:
            with (args.output/'trace.csv').open('w') as stream:
                w=csv.DictWriter(stream,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
        sources=[Path(__file__),Path(__file__).with_name('recovery.py'),Path(__file__).with_name('viewport_recording.py'),ROOT/'sim/run_sim.py',ROOT/'sim/controllers/firmware_pid.py',
                 ROOT/'sim/controllers/ekf_pid.py',ROOT/'sim/sensors.py',ROOT/'sim/ranger.py',ROOT/'sim/actuators.py']
        report['source_sha256']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
        try:
            import _cffirmware
            report['firmware_binding_sha256']=hashlib.sha256(Path(_cffirmware.__file__).read_bytes()).hexdigest()
        except ImportError:report['firmware_binding_sha256']=None
        temporary=args.output/'result.json.tmp';temporary.write_text(json.dumps(clean_json(report),indent=2,allow_nan=False)+'\n')
        temporary.replace(args.output/'result.json');print('NATIVE_POPUP_RESULT='+str(args.output/'result.json'),flush=True)
        if app is not None:app.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--method',choices=('off','on'),required=True)
    parser.add_argument('--speed',type=float,default=.8);parser.add_argument('--gap',type=float,default=.29)
    parser.add_argument('--schedule',type=Path);parser.add_argument('--timeout',type=float,default=90.)
    parser.add_argument('--recovery',choices=('none','retreat'),default='none',help='Experimental ON-only recovery; default retains original v5')
    parser.add_argument('--gui',action='store_true')
    parser.add_argument('--record',action='store_true',help='Capture actual Isaac viewport during this closed-loop run')
    parser.add_argument('--record-fps',type=int,choices=(10,20,25),default=20)
    parser.add_argument('--ffmpeg',type=Path,default=ROOT/'build/video_tools/ffmpeg');args=parser.parse_args()
    if not .05<=args.speed<=1. or not .1<=args.gap<=1.5 or not 5<=args.timeout<=120:
        parser.error('Expected simulation speed .05..1, gap .1..1.5, timeout 5..120')
    if args.method=='on' and args.schedule is None:parser.error('ON must reuse the OFF world schedule')
    if args.record:
        if not args.ffmpeg.is_file():parser.error('Recording encoder missing: '+str(args.ffmpeg))
        import subprocess
        subprocess.run([str(args.ffmpeg),'-version'],check=True,stdout=subprocess.DEVNULL)
    run(args)
