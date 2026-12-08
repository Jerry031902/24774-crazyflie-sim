#!/usr/bin/env python3
"""Offline unloaded C PID + CPU rigid body + virtual wall. NOT Isaac/PhysX.

Uses compiled unmodified firmware PID/mixer and ideal 47-17 actuator conversion.
No radio imports. Start in an airborne .3 m hover; no contact/takeoff model.
Each case MUST run in a fresh process because C PID state is global.
"""
import argparse
import csv
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'build/cbf_host312'))
sys.path.insert(1,str(ROOT/'build'))
from controllers.firmware_pid import FirmwarePIDController,rotation_and_rpy
from actuators import MotorActuator,MOTOR_POSITIONS_BODY_M,BODY_YAW_SIGNS,THRUST_TO_TORQUE_M
from ranger import cone_directions
from safety import SafetyConfig,SafetySupervisor,Observation,RangeFrame
from safety.core import AXES_BODY


class ConstantIntent:
    def __init__(self,speed):self.speed=speed
    def checkpoint(self):return None
    def restore(self,_):pass
    def resume(self,*args):pass
    def step(self,*args,**kwargs):return np.array([self.speed,0.]),0.


class RigidBody:
    def __init__(self,authority=1.,motor_tau=0.):
        self.p=np.array([0.,0.,.3]);self.v=np.zeros(3);self.q=np.array([1.,0.,0.,0.]);self.omega=np.zeros(3)
        self.mass=.03;self.inertia=np.array([1.6572e-5,1.6656e-5,2.9262e-5])
        self.authority,self.motor_tau=authority,motor_tau;self.forces=np.zeros(4)

    def state(self,t):
        R,_=rotation_and_rpy(self.q)
        return dict(time_s=t,position_m=self.p.copy(),linear_velocity_m_s=self.v.copy(),
                    orientation_wxyz=self.q.copy(),angular_velocity_rad_s=R@self.omega)

    def step(self,forces,dt=.001):
        target=forces*self.authority
        if self.motor_tau:self.forces+=(1-math.exp(-dt/self.motor_tau))*(target-self.forces)
        else:self.forces=target.copy()
        F=self.forces;R,_=rotation_and_rpy(self.q)
        torque=np.array([MOTOR_POSITIONS_BODY_M[:,1]@F,-MOTOR_POSITIONS_BODY_M[:,0]@F,
                         (BODY_YAW_SIGNS*THRUST_TO_TORQUE_M)@F])
        self.v+=dt*(R[:,2]*sum(F)/self.mass-np.array([0.,0.,9.81]));self.p+=dt*self.v
        self.omega+=dt*(torque-np.cross(self.omega,self.inertia*self.omega))/self.inertia
        w,x,y,z=self.q;ox,oy,oz=self.omega
        self.q+=.5*dt*np.array([-x*ox-y*oy-z*oz,w*ox+y*oz-z*oy,
                               w*oy+z*ox-x*oz,w*oz+x*oy-y*ox])
        self.q/=np.linalg.norm(self.q)


def measurement(body,wall,now,seq,latency,rng):
    R,_=rotation_and_rpy(body.q);values=[]
    for axis,offset in zip(AXES_BODY,(.01625,.0163,.01625,.0163)):
        origin=body.p+R@(axis*offset)
        rays=cone_directions(axis)@R.T
        valid=rays[:,0]>1e-9
        distance=(wall-origin[0])/rays[valid,0]
        distance=distance[distance>0]
        value=min(distance) if len(distance) else math.inf
        if value<=4:value=round(max(0.,value+rng.normal(0,.002)),3)
        else:value=math.inf
        values.append(value)
    values=np.array(values)
    return RangeFrame(seq,now,now+latency,values,np.where(np.isfinite(values),1,2),body.p.copy(),R)


def run_case(args):
    directory=args.output;directory.mkdir(parents=True,exist_ok=False)
    authority=.85 if args.condition=='lag_authority' else 1.
    motor_tau=.04 if args.condition=='lag_authority' else 0.
    latency=.2 if args.condition=='delay' else .1
    body=RigidBody(authority,motor_tau);pid=FirmwarePIDController();actuator=MotorActuator(None)
    method='cbf_scalar' if args.method=='activation_override' else args.method
    c=SafetyConfig(filter_method=method,cruise_speed=args.speed,ranger_latency=latency,
        noise_std=.002,require_motion_coverage=True,preserve_coverage_plan=True)
    if args.method=='activation_override':
        # Isolated research worker: same CBF predicate, discrete zero-target
        # override instead of executing its continuous modification.
        from safety import cbf as module
        original=module.filter_command
        def activation_override(frame,ranges,observation,nominal,now,config):
            selected,info=original(frame,ranges,observation,nominal,now,config)
            if info.feasible and info.active:
                info.feasible=False;info.reason='activation_matched_override'
                selected=nominal
            return selected,info
        module.filter_command=activation_override
    supervisor=SafetySupervisor(c);supervisor.state='NORMAL';nav=ConstantIntent(args.speed)
    rng=np.random.default_rng(args.seed);prefix=hashlib.sha256();pending=[]
    frame=RangeFrame.unavailable();wall=None;seq=0;u=np.zeros(2);rows=[];error='';collision=False
    started=time.perf_counter();next_read=6.;hold_xy=None
    try:
        for tick in range(12001):
            t=tick*.001;state=body.state(t);R,rpy=rotation_and_rpy(body.q)
            if tick<2000:target=dict(position_m=(0,0,.3),yaw_rad=0.)
            elif tick<6000:
                u=np.array([args.speed,0.]);target=dict(position_m=(0,0,.3),velocity_body_m_s=u,yaw_rate_rad_s=0.)
            else:
                if wall is None:
                    wall=body.p[0]+.07+args.gap
                    frame=measurement(body,wall,t,1,0.,rng);seq=1
                    next_read=t+.1  # Never enqueue a second sequence with the same sample time.
                if t>=next_read-1e-9:
                    seq+=1;pending.append(measurement(body,wall,t,seq,latency,rng));next_read+=.1
                while pending and pending[0].delivery_time<=t+1e-9:frame=pending.pop(0)
                if tick%20==0:
                    o=Observation(body.p.copy(),body.v.copy(),R,float(rpy[2]))
                    if hold_xy is None and np.linalg.norm(body.v[:2])<=c.stop_speed:
                        hold_xy=body.p[:2].copy()
                    u,_=supervisor.step(o,frame,t,nav,mission_hold=hold_xy is not None,hold_target=hold_xy)
                target=dict(position_m=(0,0,.3),velocity_body_m_s=u,yaw_rate_rad_s=0.)
            command=pid.compute(state,target);applied=actuator.convert(command['motor_commands'])
            if tick<6000:
                prefix.update(np.r_[body.p,body.v,body.q,body.omega,command['motor_commands']].astype('<f8').tobytes())
            if tick%10==0:
                gap=wall-body.p[0]-.07 if wall is not None else math.nan
                d=supervisor.cbf_result
                rows.append(dict(t=t,x=body.p[0],y=body.p[1],z=body.p[2],vx=body.v[0],vy=body.v[1],
                    roll_deg=math.degrees(rpy[0]),pitch_deg=math.degrees(rpy[1]),
                    ux=u[0],uy=u[1],gap=gap,state=supervisor.state,reason=supervisor.reason,
                    thrust_N=applied['total_thrust_N'],saturated=int(applied['saturated']),
                    cbf_feasible=int(d.feasible) if d else 1,cbf_solve_ms=1000*d.solve_seconds if d else 0.))
            if wall is not None and wall-body.p[0]-.07<0:
                collision=True;break
            if max(abs(rpy[0]),abs(rpy[1]))>math.radians(35) or not .05<body.p[2]<.55:
                error='plant_height_or_tilt_gate';break
            body.step(applied['motor_forces_N'])
    except Exception as exc:
        error=f'{type(exc).__name__}: {exc}'
    with (directory/'trace.csv').open('w') as handle:
        writer=csv.DictWriter(handle,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    active=[r for r in rows if r['t']>=6.]
    first_stop=next((r['t']-6 for r in active if math.hypot(r['vx'],r['vy'])<=.03),None)
    initial=active[0] if active else None
    result=dict(method=args.method,condition=args.condition,speed=args.speed,gap=args.gap,
        seed=args.seed,
        error=error,collision=collision,prefix_sha256=prefix.hexdigest(),initial=initial,
        first_stop_s=first_stop,min_gap=min(r['gap']for r in active) if active else None,
        max_forward_travel=max(r['x']-initial['x']for r in active) if active else None,
        max_reverse_speed=max(0.,-min(r['vx']for r in active)) if active else None,
        max_altitude_error=max(abs(r['z']-.3)for r in rows),
        max_tilt_deg=max(max(abs(r['roll_deg']),abs(r['pitch_deg']))for r in rows),
        final_speed=math.hypot(rows[-1]['vx'],rows[-1]['vy']),
        terminal_hold_latched=hold_xy is not None,
        brake_reasons=[e['reason']for e in supervisor.events if e['type']=='brake'],
        saturated_fraction=sum(r['saturated']for r in rows)/len(rows),
        solve_p95_ms=float(np.percentile([r['cbf_solve_ms']for r in active],95)) if active else 0,
        wall_seconds=time.perf_counter()-started,config=asdict(c),
        scope='CPU rigid body, unchanged C PID/mixer, ideal forces with optional lag; NOT Isaac/PhysX or hardware')
    (directory/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:result[k]for k in ('method','condition','speed','error','collision','min_gap','first_stop_s')}),flush=True)
    return 1 if error else 0


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--method',choices=('supervisor','cbf_scalar','cbf_vector','activation_override'),default='supervisor')
    parser.add_argument('--speed',type=float,default=.1)
    parser.add_argument('--gap',type=float,default=.25)
    parser.add_argument('--condition',choices=('nominal','lag_authority','delay'),default='nominal')
    parser.add_argument('--campaign',action='store_true')
    parser.add_argument('--seed',type=int,default=713)
    parser.add_argument('--include-activation-override',action='store_true')
    args=parser.parse_args()
    if not .05<=args.speed<=.5 or not .1<=args.gap<=2:parser.error('Invalid bench speed/gap')
    if not args.campaign:return run_case(args)
    args.output.mkdir(parents=True,exist_ok=False);results=[]
    methods=['supervisor','cbf_scalar','cbf_vector']
    if args.include_activation_override:methods.append('activation_override')
    for condition in ('nominal','lag_authority','delay'):
        for speed,gap in ((.1,.25),(.2,.4),(.5,.8)):
            for method in methods:
                destination=args.output/f'{condition}_v{speed}_{method}'
                command=[sys.executable,__file__,'--output',str(destination),'--method',method,
                         '--speed',str(speed),'--gap',str(gap),'--condition',condition,'--seed',str(args.seed)]
                run=subprocess.run(command,text=True,capture_output=True,timeout=240)
                print(run.stdout[-1000:],flush=True)
                if not (destination/'result.json').exists():
                    raise RuntimeError(f'Case failed without a report: {run.stderr[-1000:]}')
                result=json.loads((destination/'result.json').read_text());results.append(result)
                (args.output/'results.json').write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
    comparisons=[]
    for condition in ('nominal','lag_authority','delay'):
        for speed in (.1,.2,.5):
            rr=[r for r in results if r['condition']==condition and r['speed']==speed]
            comparisons.append(dict(condition=condition,speed=speed,
                matched_prefix=len({r['prefix_sha256']for r in rr})==1,
                all_no_collision=all(not r['collision'] for r in rr),
                all_no_error=all(not r['error'] for r in rr)))
    (args.output/'comparisons.json').write_text(json.dumps(comparisons,indent=2)+'\n')
    print('CPU_PID_CBF_CAMPAIGN_COMPLETE',flush=True)
    return 0


if __name__=='__main__':raise SystemExit(main())
