"""Truth-only scoring and kinematics, independent of Isaac imports."""
import math
import numpy as np
from sim.controllers.firmware_pid import rotation_and_rpy
BODY_RADIUS=.07;BODY_HALF_HEIGHT=.025;LOAD_RADIUS=.01;LENGTH=.2;ANCHOR=np.array([0.,0.,-.015])
def box_sdf(points,center):
 points=np.asarray(points);d=np.abs(points-np.array(center))-np.array([.3,.3,.3]);return np.linalg.norm(np.maximum(d,0),axis=-1)+np.minimum(np.max(d,axis=-1),0)
def kinematics(state,load,length_limit=LENGTH):
 R,_=rotation_and_rpy(state['orientation_wxyz']);anchor=np.asarray(state['position_m'])+R@ANCHOR;delta=np.asarray(load['position_m'])-anchor;length=float(np.linalg.norm(delta));q=delta/length
 return dict(anchor=anchor,q=q,length=length,length_error_m=length-length_limit,swing_deg=math.degrees(math.acos(float(np.clip(-q[2],-1,1)))),tilt_deg=math.degrees(math.acos(float(np.clip(R[2,2],-1,1)))))
def state13(state):
 R,_=rotation_and_rpy(state['orientation_wxyz']);return np.r_[state['position_m'],state['linear_velocity_m_s'],state['orientation_wxyz'],R.T@state['angular_velocity_rad_s']]
def score(state,load,center=None,length_limit=LENGTH):
 p=np.asarray(state['position_m']);lp=np.asarray(load['position_m']);R,_=rotation_and_rpy(state['orientation_wxyz']);k=kinematics(state,load,length_limit)
 room=lambda P:np.min(np.stack([P[...,0],12-P[...,0],P[...,1],8-P[...,1]],axis=-1),axis=-1)
 extent=BODY_RADIUS*np.linalg.norm(R[2,:2])+BODY_HALF_HEIGHT*abs(R[2,2]);body=min(float(room(p))-BODY_RADIUS,p[2]-extent,2-p[2]-extent)
 lg=min(float(room(lp))-LOAD_RADIUS,lp[2]-LOAD_RADIUS,2-lp[2]-LOAD_RADIUS)
 s=np.linspace(0,1,41)[:,None];cable=k['anchor']+s*(lp-k['anchor']);capsule=.0005+length_limit/40/2
 cg=min(float(np.min(room(cable))),float(np.min(cable[:,2])),float(np.min(2-cable[:,2])))-capsule
 bg=lgbox=cgbox=math.inf
 if center is not None:
  c=np.asarray(center);d=np.abs(p[:2]-c[:2])-.3;bg=float(np.linalg.norm(np.maximum(d,0))+min(float(np.max(d)),0))-BODY_RADIUS
  lgbox=float(box_sdf(lp,c))-LOAD_RADIUS;cgbox=float(min(box_sdf(cable,c)))-capsule
  body=min(body,bg);lg=min(lg,lgbox);cg=min(cg,cgbox)
 return dict(body_gap_m=body,load_gap_m=lg,cable_gap_m=cg,body_box_gap_m=bg,load_box_gap_m=lgbox,cable_box_gap_m=cgbox,payload_floor_gap_m=float(lp[2]-LOAD_RADIUS),minimum_gap_m=min(body,lg,cg))
