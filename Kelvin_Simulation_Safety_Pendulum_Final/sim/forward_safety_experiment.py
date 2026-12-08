#!/usr/bin/env python3
"""Small forward Safety experiment; model checks or actual Isaac PID/EKF.

No WedgeBug, radio or hardware commands. Run each Isaac case in a fresh process.
The model backend is only a functional check and is never labeled PhysX.
"""
import argparse
import csv
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import sys
import numpy as np
from safety import SafetyConfig,EstimatedRangeTransport,Observation,RangeFrame
from safety.forward import ForwardConfig,ForwardSafety


def json_numeric(value):
    """Convert Isaac/NumPy numeric types without hiding invalid measurements."""
    if isinstance(value,np.bool_):return bool(value)
    if isinstance(value,np.integer):return int(value)
    if isinstance(value,np.floating):return float(value)
    if isinstance(value,np.ndarray):return value.tolist()
    raise TypeError(f'Unsupported result type: {type(value).__name__}')


def finish_case(output, rows, result, app=None):
    """Kit fast shutdown can exit the interpreter: persist BEFORE app.close()."""
    if rows:
        with (output/'trace.csv').open('w') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    result['sources']={str(p.relative_to(Path(__file__).parent)):hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in (Path(__file__),Path(__file__).parent/'safety/forward.py')}
    encoded=json.dumps(result,indent=2,allow_nan=False,default=json_numeric)+'\n'
    temporary=output/'result.json.tmp'
    temporary.write_text(encoded)
    temporary.replace(output/'result.json')
    print(json.dumps(result,allow_nan=False,default=json_numeric),flush=True)
    if app is not None:app.close()


def run(args):
    args.output.mkdir(parents=True,exist_ok=False)
    c=ForwardConfig();s=SafetyConfig(noise_std=.002)
    monitor=ForwardSafety(args.method,s,c,auto_resume=args.scenario=='remove')
    rng=np.random.default_rng(args.seed);rows=[];pending=[];seq=0;next_sample=0.
    held=RangeFrame.unavailable();transport=EstimatedRangeTransport()
    app=sim=controller=None;estimate=None
    p=np.array([1.,4.,.3]);v=np.zeros(3);u=0.;started=None;stable=None;goal_hold=None
    wall=1.8;goal=1.5 if args.scenario=='empty' else 2.2
    max_speed=0.;collision=False;error='';min_gap=math.inf;d=None;hold_start=None;goal_command=False
    try:
        if args.backend=='isaac':
            from isaacsim import SimulationApp
            app=SimulationApp({'headless':not args.gui})
            import run_sim as runtime
            from build_mission_scene import build_mission_scene
            from navigation.missions import Mission
            obstacles=() if args.scenario=='empty' else (
                dict(kind='box',name='ForwardPlate',center=(wall+.05,4.),size=(.1,2.)),)
            m=Mission('forward_'+args.scenario,'Restricted forward Safety test',
                      (0.,5.),(0.,8.),obstacles,(1.,4.),(),(goal,4.),'forward.usd')
            scene=args.output/'scene.usd';build_mission_scene(m,scene)
            sim,controller=runtime.setup_simulation('ekf_closed_loop',target_z_m=.3,noise=True,
                seed=args.seed,ranger=True,ranger_noise=True,scene_path=scene,
                initial_position=(1.,4.,runtime.INITIAL_POSITION[2]),ekf_initial_xy_yaw=(1.,4.,0.),
                camera=((1.,1.,3.),(1.8,4.,.3)))
        for tick in range(55001):
            now=tick*.001
            if sim is not None:
                state=runtime.read_state(now);runtime.sample_ranger(state)
                from estimators.firmware_ekf import state_dict
                # Same previous external EKF output consumed by the PID, never truth for Safety.
                estimate=state_dict(controller.ekf.external_state)
                o=transport.observe(now,estimate)
                p=np.asarray(state['position_m']);v=np.asarray(state['linear_velocity_m_s'])
                held=transport.frame(state['ranger'])
            else:
                state=None;o=Observation(p.copy(),v.copy(),np.eye(3),0.)
            if started is None:
                settled=np.linalg.norm(o.position-[1,4,.3])<.05 and np.linalg.norm(o.velocity)<.05
                stable=(now if stable is None else stable) if settled else None
                if (args.backend=='model' and now>=.3) or (stable is not None and now-stable>=1.):started=now
                elif now>=20.:error='takeoff_did_not_settle';break
            navtime=now-started if started is not None else 0.
            present=args.scenario!='empty' and not (args.scenario=='remove' and navtime>=14.)
            if args.backend=='model' and now>=next_sample-1e-9:
                seq+=1;next_sample+=.1
                r=max(0.,wall-p[0]-s.offsets[0])+rng.normal(0,.002) if present else math.inf
                vals=np.array([max(0.,r),math.inf,math.inf,math.inf])
                f=RangeFrame(seq,now,now+.1,vals,np.where(np.isfinite(vals),1,2),p.copy(),np.eye(3))
                pending.append(f)
            while pending and pending[0].delivery_time<=now+1e-9:held=pending.pop(0)
            if sim is not None and args.scenario=='remove' and navtime>=14. and present_last:
                from pxr import UsdGeom
                from isaacsim.core.utils.stage import get_current_stage
                # Move collision geometry as well as visuals; fixed schedule independent of mode.
                prim=get_current_stage().GetPrimAtPath('/World/Obstacles/ForwardPlate')
                if not prim:raise RuntimeError('Removal plate prim missing')
                for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
                    if op.GetOpType()==UsdGeom.XformOp.TypeTranslate:
                        translation=op.Get();translation[2]=-10.;op.Set(translation);break
                else:raise RuntimeError('Plate translation op missing')
            present_last=present
            if started is not None and tick%20==0:
                goal_command |= o.position[0]>=goal
                nominal=0. if goal_command else c.speed
                d=monitor.step(o,held,now,nominal);u=d.command
                if d.state=='ABORT':error=d.reason
                if o.position[0]>=goal-.03 and np.linalg.norm(o.velocity[:2])<=c.stop_enter:
                    if goal_hold is None:goal_hold=now
                else:goal_hold=None
                if d.state=='HOLD' and d.stopped:
                    if hold_start is None:hold_start=now
                else:hold_start=None
            if sim is not None:
                target=dict(position_m=(1.,4.,.3),yaw_rad=0.)
                if started is not None:target.update(velocity_body_m_s=np.array([u,0.]),yaw_rate_rad_s=0.)
                runtime.apply_command(controller.compute(state,target))
            if started is not None:
                max_speed=max(max_speed,float(v[0]));true_gap=wall-p[0]-s.radius if present else math.inf
                min_gap=min(min_gap,true_gap);collision|=true_gap<=0
                if tick%10==0 and d is not None:
                    row=dict(t=now,nav_t=navtime,x=p[0],y=p[1],z=p[2],vx=v[0],vy=v[1],
                             est_x=o.position[0],est_vx=o.velocity[0],est_vy=o.velocity[1],
                             true_gap=true_gap,**asdict(d))
                    rows.append(row)
                if collision or error:break
                if goal_hold is not None and now-goal_hold>=1.:break
                if args.scenario=='wall' and hold_start is not None and now-hold_start>=2.:break
                if navtime>=30.:break
            if sim is not None:sim.step(render=args.gui and tick%20==0)
            else:
                v[0]+=.001*(u-v[0])/.25;p+=.001*v
        stopped=hold_start is not None and now-hold_start>=2.-1e-6
        arrived=goal_hold is not None and now-goal_hold>=1.-1e-6
        success=(stopped if args.scenario=='wall' else arrived) and not collision and not error
        if args.scenario=='wall':success=success and max_speed>=.07 and min_gap>=c.reserve
        intervention=next((r for r in rows if r['cbf_active'] or r['state'] in ('BRAKE','HOLD')),None)
        settled=next((r for r in rows if intervention is not None and r['t']>=intervention['t'] and r['stopped']),None)
        result=dict(backend=args.backend,scenario=args.scenario,method=args.method,seed=args.seed,
            success=bool(success),arrived=bool(arrived),stable_hold=bool(stopped),collision=bool(collision),
            error=error,min_true_gap=None if not math.isfinite(min_gap) else min_gap,
            max_forward_speed=max_speed,nav_seconds=navtime,interventions=monitor.interventions,
            reasons=sorted(set(r['reason'] for r in rows if r['reason'])),
            cbf_active_samples=int(sum(r['cbf_active'] for r in rows)),
            max_solve_ms=max((r['solve_seconds']*1000 for r in rows),default=0),
            max_estimate_speed_error=max((abs(r['est_vx']-r['vx']) for r in rows),default=0),
            intervention_to_confirmed_stop_s=(settled['t']-intervention['t']) if settled is not None else None,
            travel_after_first_intervention_m=max((r['x']-intervention['x'] for r in rows
                if intervention is not None and r['t']>=intervention['t']
                and (settled is None or r['t']<=settled['t'])),default=0.) if intervention is not None else None,
            max_reverse_speed=max((max(0.,-r['vx']) for r in rows),default=0.),
            max_altitude_error=max((abs(r['z']-.3) for r in rows),default=0.),
            config=asdict(c),sensing=asdict(s),hardware_ready=False,
            scope='First-order functional check, not PID/PhysX' if args.backend=='model' else 'Isaac PID/EKF restricted forward experiment')
    except Exception as exc:
        import traceback
        (args.output/'exception.txt').write_text(traceback.format_exc())
        result=dict(backend=args.backend,scenario=args.scenario,method=args.method,seed=args.seed,
                    success=False,error=f'{type(exc).__name__}: {exc}',hardware_ready=False)
    finally:
        # Also retain a manifest on interruption, without swallowing it.
        if 'result' not in locals():
            result=dict(backend=args.backend,scenario=args.scenario,method=args.method,seed=args.seed,
                        success=False,error='interrupted_before_summary',hardware_ready=False)
        finish_case(args.output,rows,result,app)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--backend',choices=('model','isaac'),required=True)
    p.add_argument('--scenario',choices=('empty','wall','remove'),required=True)
    p.add_argument('--method',choices=('off','rule','cbf'),required=True)
    p.add_argument('--seed',type=int,default=1226)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--gui',action='store_true')
    run(p.parse_args())


if __name__=='__main__':main()
