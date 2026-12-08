#!/usr/bin/env python3
"""Actual coupled PhysX payload case with native C PID/v5. No trajectory replay."""
import argparse,csv,hashlib,json,math,sys,traceback
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3];sys.path[:0]=[str(ROOT),str(ROOT/'sim')]
from sim.hardware_alignment.isaac_case import clean_json
from sim.hardware_alignment.native_v5 import NativeV5
from sim.hardware_alignment.recovery import RetreatRecovery,raw_meters
from sim.hardware_alignment.payload_length_safety import LengthSafety
from sim.hardware_alignment.loaded_isaac.native_pid import LoadedPID
from sim.hardware_alignment.loaded_isaac.geometry import state13,kinematics,score,ANCHOR,LENGTH
from sim.controllers.firmware_pid import rotation_and_rpy

def run(args):
 args.output.mkdir(parents=True,exist_ok=False);app=recorder=None;rows=[];prefix=[];history=[];load=None
 report=dict(status='failed',error='not_started',experiment=args.experiment,method=args.method,hardware_changed=False,feedback='truth',actual_physx=True)
 try:
  original=json.loads(args.plan.read_text());p=original['protocol'];speed=args.speed if args.speed is not None else p['speed_m_s'];initial_speed=0. if args.experiment=='hover' else speed
  center=np.array([*p['box_center'],.3]);center[0]+=args.gap-p['requested_gap_m'];appearance=float(p['appearance_s']) if args.appearance is None else args.appearance;warm_n=500;dt=.001
  guard=LengthSafety(args.length_table,args.length) if args.method=='payload' else None
  protocol=dict(speed_m_s=speed,initial_speed_m_s=initial_speed,start=[3.,4.],goal=[9.,4.],height_m=.3,load_mass_kg=.005,cable_length_m=args.length,box_center_m=center.tolist(),appearance_s=appearance,gap_requested_m=args.gap,physics_dt_s=dt,nav_dt_s=.02,ranger_period_s=.1,ranger_delay_s=.1,stop_at_goal_arrival=True,navigation_sweep_m=args.sweep)
  if args.length_table is not None:protocol['length_table_sha256']=hashlib.sha256(args.length_table.read_bytes()).hexdigest()
  report['protocol']=protocol
  from isaacsim import SimulationApp
  app=SimulationApp({'headless':True,'disable_viewport_updates':True,'width':1920,'height':1080})
  import run_sim as runtime
  from navigation.missions import Mission
  from build_mission_scene import build_mission_scene
  from isaacsim.core.utils.stage import get_current_stage
  from pxr import UsdGeom,UsdPhysics,Gf
  from ranger import MultiRanger,PhysXRaycaster
  from sim.hardware_alignment.loaded_isaac.physical_load import PhysicalLoad,PAYLOAD
  from actuators import MOTOR_POSITIONS_BODY_M,BODY_YAW_SIGNS,THRUST_TO_TORQUE_M
  mission=Mission('coupled_payload','Physical suspended load',[0.,12.],[0.,8.],(dict(kind='box',name='Box',center=tuple(center[:2]),size=(.6,.6)),),(3.,4.),(),(9.,4.),'loaded.usd',obstacle_height=.6)
  scene=args.output/'scene.usd';build_mission_scene(mission,scene)
  initial=np.array([3.-initial_speed*.5,4.,.3]);sim,_=runtime.setup_simulation('hover_ff',target_z_m=.3,ranger=False,scene_path=scene,initial_position=initial)
  load=PhysicalLoad(runtime,sim,initial,[initial_speed,0.,0.],length=args.length);report['model']=load.model
  stage=get_current_stage();box=stage.GetPrimAtPath('/World/Obstacles/Box');UsdPhysics.CollisionAPI(box).CreateCollisionEnabledAttr(False);UsdGeom.Imageable(box).GetVisibilityAttr().Set('invisible')
  # Payload exclusion matches MATLAB self-sensing assumptions; its dynamics/contact remain active.
  ranger=MultiRanger(PhysXRaycaster((runtime.DRONE_PRIM_PATH,PAYLOAD)),noise=False,seed=1206)
  pid=LoadedPID();report['pid']=pid.manifest
  target=np.array([initial_speed,0.,.3,0.,0.]);pid.trim(state13(runtime.read_state(0.)),target,.035*9.81)
  def apply(out):
   for pos,F,sign in zip(MOTOR_POSITIONS_BODY_M,out[4:8],BODY_YAW_SIGNS):
    runtime._body.apply_forces_and_torques_at_pos(forces=np.array([[0,0,F]],dtype=np.float32),torques=np.array([[0,0,sign*THRUST_TO_TORQUE_M*F]],dtype=np.float32),positions=np.array([pos],dtype=np.float32),is_global=False)
  for tick in range(warm_n):
   truth=runtime.read_state(tick*dt);ranger.sample(truth);out=pid.step(state13(truth),target);apply(out);load.time_s=(tick+1)*dt-.5;sim.step(render=False)
  nav=NativeV5(args.method!='off',speed=speed,follow=.1,sweep=args.sweep,start=(3.,4.),goal=(9.,4.)) if args.experiment=='popup' else None
  recovery=RetreatRecovery(guard.recovery_config() if guard else None) if nav is not None and args.method!='off' else None
  if nav:report['native_v5']=nav.manifest
  fields={k:0. for k in NativeV5.fields};u=np.array([initial_speed,0.]);yaw_rate=0.;active=False;first_box_packet=None;first_intervention=None;early=0
  duration=args.duration if args.experiment=='hover' else (7.02 if args.experiment=='braking' else args.timeout)
  if args.record:
   from sim.hardware_alignment.loaded_isaac.recording import HDRecording
   recorder=HDRecording(sim,app,args.output,args.ffmpeg,args.fps)
  minimum=np.full(3,np.inf);box_min=np.full(3,np.inf);min_floor=math.inf;max_swing=max_tilt=max_rope_error=max_height_error=0.;min_tension=math.inf;saturation=0;steps=0;arrived=False;collision=False;component='';status='timeout';brake_x=None;peak_brake=0.;arrival_s=None;physical_event=None
  for tick in range(round(duration/dt)+1):
   t=tick*dt;world=(tick+warm_n)*dt;truth=runtime.read_state(world);lp=load.read();k=kinematics(truth,lp,args.length)
   if args.experiment=='popup' and t>=appearance-1e-10 and not active:
    UsdPhysics.CollisionAPI(box).CreateCollisionEnabledAttr(True);UsdGeom.Imageable(box).GetVisibilityAttr().Set('inherited');active=True
   packets=ranger.sample(truth);s=ranger.snapshot()
   for packet in packets:
    if active and first_box_packet is None and packet['direction']=='front' and '/World/Obstacles/Box' in packet.get('hit_prim',''):
     first_box_packet=dict(sample_s=packet['sample_time_s']-.5,delivery_s=packet['delivery_time_s']-.5,range_mm=packet['range_mm'])
   pos=np.asarray(truth['position_m']);vel=np.asarray(truth['linear_velocity_m_s']);R,rpy=rotation_and_rpy(truth['orientation_wxyz'])
   g=score(truth,lp,center if active else None,length_limit=args.length);minimum=np.minimum(minimum,[g[x] for x in ('body_gap_m','load_gap_m','cable_gap_m')]);box_min=np.minimum(box_min,[g[x] for x in ('body_box_gap_m','load_box_gap_m','cable_box_gap_m')]);min_floor=min(min_floor,g['payload_floor_gap_m']);max_swing=max(max_swing,k['swing_deg']);max_tilt=max(max_tilt,k['tilt_deg']);max_rope_error=max(max_rope_error,abs(k['length_error_m']));max_height_error=max(max_height_error,abs(pos[2]-.3))
   inferred_tension=float(.005*np.dot(np.array([0,0,-9.81])-lp['acceleration_m_s2'],k['q']));min_tension=min(min_tension,inferred_tension)
   if args.experiment=='braking' and t>=3.02-1e-9:
    if brake_x is None:brake_x=float(pos[0])
    peak_brake=max(peak_brake,float(pos[0]-brake_x))
   if tick%20==0:
    if nav is not None:
     raw=[s['range.'+d] for d in ('front','left','back','right')];paused=recovery is not None and recovery.paused;override=None
     if paused:
      override,rescan=recovery.update(t,pos[:2],vel[:2],[raw_meters(v) for v in raw],s['ranger_frame_seq'],world-s['ranger_delivery_time_s'])
      if rescan:nav.request_scan(*pos[:2],rpy[2],t)
      if recovery.state=='FAILED':status='recovery_failed'
     else:
      fields=nav.step(t,[*pos[:2],*vel[:2],rpy[2]],raw,s['ranger_frame_seq'],s['ranger_delivery_time_s']-.5)
      payload_stop=False;trigger_fields=fields
      if guard is not None and fields['safety_state']!=2 and s['ranger_frame_seq'] and world-s['ranger_delivery_time_s']<=.35:
       payload_stop,_=guard.check(t,raw_meters(raw[0]),float(R[:,0]@vel),fields['vx_nominal'])
       if payload_stop:trigger_fields=dict(fields,safety_state=2)
      if recovery is not None and recovery.trigger(t,trigger_fields):
       override=np.zeros(2)
       if payload_stop and recovery.state=='BRAKE':recovery.reason='payload_length_stop';recovery.events[-1]['reason']=recovery.reason
     u=np.array([fields['vx_cmd'],fields['vy_cmd']]);n=float(np.linalg.norm(u));u=u/n if n>1 else u
     if recovery is not None:u=recovery.filter(u)
     yaw_rate=float(np.clip(fields['yaw_rate_cmd'],-math.pi,math.pi))
     if override is not None:u=override;yaw_rate=0.
     count=fields['interventions']+(len(guard.events) if guard else 0)
     if count>0 and first_intervention is None:first_intervention=t
     if t<appearance:early=max(early,int(count))
     if not paused and fields['landing_reason']:status='landing_requested'
     if not paused and fields['nav_mode']==3:
      arrived=fields['targets_reached']==1 and fields['targets_unreachable']==0;status='goal_reached' if arrived else 'unreachable';arrival_s=t if arrived else None
    else:u=np.array([speed if args.experiment=='braking' and t<3.02-1e-9 else 0.,0.]);yaw_rate=0.
   target=np.array([u[0],u[1],.3,yaw_rate,0.]);out=pid.step(state13(truth),target)
   if args.record_physics:history.append(np.r_[t,pos,vel,truth['orientation_wxyz'],truth['angular_velocity_rad_s'],lp['position_m'],lp['linear_velocity_m_s'],target,out[:8]])
   if args.experiment=='popup' and t<appearance-1e-10:prefix.append(np.r_[t,pos,vel,truth['orientation_wxyz'],truth['angular_velocity_rad_s'],lp['position_m'],lp['linear_velocity_m_s'],target,out[:8]])
   physical_component,contact=load.box_contact()
   if physical_component:collision=True;component=physical_component;physical_event=contact;status='physical_contact'
   elif g['minimum_gap_m']<=0:
    collision=True;component=('body','load','cable')[int(np.argmin([g['body_gap_m'],g['load_gap_m'],g['cable_gap_m']]))];status='geometric_collision'
   elif k['tilt_deg']>45 or k['swing_deg']>80 or abs(k['length_error_m'])>.01:status='model_domain_failed'
   terminal=status!='timeout' or tick==round(duration/dt)
   if terminal and status=='timeout':status='observation_complete' if args.experiment!='popup' else 'timeout'
   row=dict(t=t,phase=status if terminal else ('navigate' if nav else args.experiment),recovery_state=recovery.state if recovery else 'DISABLED',
    x=float(pos[0]),y=float(pos[1]),z=float(pos[2]),vx=float(vel[0]),vy=float(vel[1]),vz=float(vel[2]),load_x=float(lp['position_m'][0]),load_y=float(lp['position_m'][1]),load_z=float(lp['position_m'][2]),load_vx=float(lp['linear_velocity_m_s'][0]),load_vy=float(lp['linear_velocity_m_s'][1]),
    command_forward_m_s=float(u[0]),command_left_m_s=float(u[1]),yaw_rate_rad_s=yaw_rate,swing_deg=k['swing_deg'],rope_error_m=k['length_error_m'],tension_inferred_N=inferred_tension,front_mm=s['range.front'],popup_active=active,interventions=fields['interventions']+(len(guard.events) if guard else 0),payload_required_distance_m=guard.distance(float(R[:,0]@vel)) if guard else None,**g)
   if tick%20==0 or terminal:rows.append(row)
   if recorder is not None and (tick%(1000//args.fps)==0 or terminal):recorder.capture(tick,row,k['anchor'])
   if terminal:break
   apply(out);saturation+=int(out[8]>0);steps+=1;load.time_s=t+dt;sim.step(render=False)
  np.save(args.output/'pre_event_physics.npy',np.asarray(prefix))
  if args.record_physics:np.save(args.output/'physics_history.npy',np.asarray(history))
  stage.GetRootLayer().Export(str(args.output/'final_scene.usd'))
  report.update(status='measured',error='',outcome=status,arrived=arrived,collision=collision,collision_component=component,physical_box_contact=physical_event,arrival_s=arrival_s,end_s=t,
   min_body_gap_m=float(minimum[0]),min_load_gap_m=float(minimum[1]),min_cable_gap_m=float(minimum[2]),min_body_box_gap_m=float(box_min[0]),min_load_box_gap_m=float(box_min[1]),min_cable_box_gap_m=float(box_min[2]),
   min_payload_floor_gap_m=min_floor,max_swing_deg=max_swing,max_tilt_deg=max_tilt,max_rope_error_m=max_rope_error,max_height_error_m=max_height_error,min_inferred_tension_N=min_tension,final_horizontal_speed_m_s=float(np.linalg.norm(vel[:2])),body_peak_after_zero_m=peak_brake,
   first_box_packet=first_box_packet,first_intervention_s=first_intervention,interventions_before_popup=early,interventions=fields['interventions'],saturation_fraction=saturation/max(1,steps),recovery=recovery.report() if recovery else None,
   payload_safety=guard.report() if guard else None,contact_reports=load.contacts,scope='Two coupled dynamic PhysX bodies, massless unilateral distance joint, native C PID/v5; truth feedback. Actual impulse contacts and geometric envelopes scored separately. Rope-surface collision is geometric only. Not hardware validation.')
  print('LOADED_RESULT '+json.dumps(clean_json({k:report[k] for k in ('experiment','method','outcome','collision','collision_component','arrived','min_load_box_gap_m','max_rope_error_m','end_s')})),flush=True)
 except BaseException as e:
  report.update(status='failed',error=f'{type(e).__name__}: {e}');(args.output/'exception.txt').write_text(traceback.format_exc());traceback.print_exc()
 finally:
  if recorder is not None:
   try:report['capture']=recorder.finish()
   except BaseException as e:report['capture']=dict(status='failed',error=str(e));traceback.print_exc()
  if rows:
   with (args.output/'trace.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
  files=[Path(__file__)]+list(Path(__file__).parent.glob('*.py'))+[ROOT/'sim/run_sim.py',ROOT/'sim/ranger.py',ROOT/'sim/hardware_alignment/recovery.py',ROOT/'sim/hardware_alignment/payload_length_safety.py']
  report['source_sha256']={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in set(files)}
  (args.output/'result.json').write_text(json.dumps(clean_json(report),indent=2,allow_nan=False)+'\n')
  if app is not None:app.close()
 return 0 if report.get('status')=='measured' else 1
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--experiment',choices=['hover','braking','popup'],required=True);p.add_argument('--method',choices=['off','on','payload'],default='off');p.add_argument('--plan',type=Path,default=ROOT/'output/native_pendulum_boundary_20261206/SELECTED_FOR_ISAAC.json');p.add_argument('--speed',type=float);p.add_argument('--gap',type=float,default=.51);p.add_argument('--duration',type=float,default=2.);p.add_argument('--timeout',type=float,default=120.);p.add_argument('--record',action='store_true');p.add_argument('--fps',type=int,choices=[10,20,25],default=20);p.add_argument('--ffmpeg',type=Path,default=ROOT/'build/video_tools/ffmpeg');p.add_argument('--length',type=float,default=.2);p.add_argument('--sweep',type=float,default=.3);p.add_argument('--appearance',type=float);p.add_argument('--length-table',type=Path);p.add_argument('--record-physics',action='store_true');a=p.parse_args();raise SystemExit(run(a))
