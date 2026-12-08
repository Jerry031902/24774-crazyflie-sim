"""Optional unloaded horizontal CBF-QP candidate, no physics/radio dependency.

First-order prediction + conservative stopping horizon, NOT a PID certificate.
Every selected command is checked by the original Primary and RAW Backup.
Unknown ranges and infeasible solves fail closed. No safety slack.
"""
from dataclasses import dataclass,field
import math
import time
import numpy as np
from navigation.geometry import rot2d
from .core import AXES_BODY,primary_monitor


@dataclass
class CBFResult:
    checked: bool=False
    feasible: bool=True
    active: bool=False
    reason: str=''
    residual: np.ndarray=field(default_factory=lambda:np.full(4,np.nan))
    solve_seconds: float=0.


def project_2d(z,A,b,tolerance=1e-9):
    """Exact candidate enumeration for a 2-D Euclidean convex QP."""
    z=np.asarray(z,float);A=np.asarray(A,float);b=np.asarray(b,float)
    if not np.isfinite(np.r_[z,A.ravel(),b]).all():return None
    if np.all(A@z<=b+tolerance):return z.copy()
    norm2=np.einsum('ij,ij->i',A,A)
    if np.any((norm2<1e-24)&(b < -tolerance)):return None
    good=norm2>1e-24;A,b,norm2=A[good],b[good],norm2[good]
    candidates=[z-(A@z-b)[:,None]*A/norm2[:,None],np.zeros((1,2))]
    i,j=np.triu_indices(len(b),1)
    det=A[i,0]*A[j,1]-A[i,1]*A[j,0];valid=np.abs(det)>1e-12
    i,j,det=i[valid],j[valid],det[valid]
    if len(det):
        candidates.append(np.column_stack(((b[i]*A[j,1]-A[i,1]*b[j])/det,
                                           (A[i,0]*b[j]-b[i]*A[j,0])/det)))
    points=np.vstack(candidates)
    feasible=np.all(points@A.T<=b+tolerance,axis=1)
    if not np.any(feasible):return None
    points=points[feasible]
    return points[np.argmin(np.sum((points-z)**2,axis=1))]


def cone_supports(normal,half_fov):
    """Projected 3-D cone enclosure; keeps tilt effects, never convexifies gaps."""
    normal=np.asarray(normal,float)
    tangent=np.cross(normal,[0.,0.,1.])
    if np.linalg.norm(tangent)<1e-8:tangent=np.cross(normal,[1.,0.,0.])
    tangent/=np.linalg.norm(tangent);other=np.cross(normal,tangent)
    rows=[np.zeros(2)]
    for scale in (1.,math.cos(half_fov)):
        for a in (-1,1):
            for b in (-1,1):
                rows.append((scale*normal+math.sin(half_fov)*(a*tangent+b*other))[:2])
    return np.unique(np.asarray(rows),axis=0)


def filter_command(frame,ranges,observation,nominal,now,c):
    started=time.perf_counter();info=CBFResult()
    def done(u):
        info.solve_seconds=time.perf_counter()-started
        # Soft deadline on RETURN, not an independent execution watchdog.
        # Never execute an optimizer result already late for its control slot.
        if info.checked and info.solve_seconds>c.cbf_deadline:
            info.feasible=False;info.reason='cbf_deadline';u=nominal
        return np.asarray(u,float),info
    probe=primary_monitor(frame,ranges,observation,nominal,now,c)
    if probe.trip and probe.reason not in ('stopping_distance','unobserved_direction'):
        info.feasible=False;info.reason=probe.reason;return done(nominal)
    if c.filter_method=='cbf_scalar' and probe.reason=='unobserved_direction':
        info.feasible=False;info.reason=probe.reason;return done(nominal)
    info.checked=True
    nominal=np.asarray(nominal,float);world=rot2d(observation.yaw)@nominal
    velocity=observation.velocity[:2];speed=np.linalg.norm(world)
    tau=max(c.cbf_tau,c.dt);beta=c.dt/tau;base=(1-beta)*velocity
    V=max(np.linalg.norm(velocity),min(c.max_speed,max(c.cruise_speed,c.hold_speed,speed)))
    # Include transport/response travel before either existing monitor trips.
    # This horizon is conservative shaping, not a measured acceleration bound.
    T=max(tau-c.dt,c.braking_distance(V)/max(V,1e-12)+c.ranger_period+c.ranger_latency+c.dt,
          c.backup_brake_response+V/(2*c.backup_brake_accel)+c.ranger_period+c.ranger_latency+c.dt)
    gamma=1-math.exp(-c.cbf_rate*c.dt)
    normals=AXES_BODY@frame.rotation.T
    available=np.minimum(ranges,c.range_max)+np.asarray(c.offsets)*math.cos(c.half_fov)-c.radius-c.margin-c.noise_sigma*c.noise_std
    A=[];b=[];gap=[];closing=[];supports=[];h=[]
    for i,n in enumerate(normals):
        R=cone_supports(n,c.half_fov);supports.append(R)
        g=available[i]-max(R@(observation.position[:2]-frame.position[:2]))
        close=max(R@velocity);barrier=g-T*close
        gap.append(g);closing.append(close);h.append(barrier)
        if barrier < -1e-9:
            info.feasible=False;info.reason='cbf_outside_set';return done(nominal)
        A.extend((T+c.dt)*beta*R)
        b.extend(gamma*g+(1-gamma)*T*close-(T+c.dt)*R@base)
    angles=np.arange(16)*2*math.pi/16+math.pi/16
    N=np.column_stack((np.cos(angles),np.sin(angles)));inset=math.cos(math.pi/16)
    # Rotate inscribed polygons to avoid arbitrary axis-direction bias.
    Ns=N@rot2d(math.atan2(world[1],world[0])).T
    delta=world-velocity;Na=N@rot2d(math.atan2(delta[1],delta[0])).T
    A.extend(Ns);b.extend(np.full(16,min(speed,c.max_speed)*inset))
    A.extend(Na);b.extend(Na@velocity+c.cbf_accel*tau*inset)
    A,b=np.asarray(A),np.asarray(b)
    selected=None
    if c.filter_method=='cbf_scalar':
        direction=world/speed if speed>1e-12 else np.array([1.,0.])
        coefficient=A@direction;lower=0.;upper=min(speed,c.max_speed)
        for a,rhs in zip(coefficient,b):
            if abs(a)<=1e-12:
                if rhs < -1e-9:upper=-math.inf;break
            elif a>0:upper=min(upper,rhs/a)
            else:lower=max(lower,rhs/a)
        if upper>=lower-1e-9 and upper>=0:selected=max(0.,upper)*direction
    else:
        best=math.inf
        if speed<1e-12 and np.linalg.norm(velocity)<=c.stop_speed and np.all(b>=-1e-9):
            selected=np.zeros(2)
        else:
            for n in normals:
                length=np.linalg.norm(n[:2])
                if length<math.cos(c.half_fov):continue
                half=math.acos(np.clip(math.cos(c.half_fov)/length,-1,1))
                half=max(0.,half-1e-6)
                axis=n[:2]/length;q=np.array([-axis[1],axis[0]])
                sector=np.array([q-math.tan(half)*axis,-q-math.tan(half)*axis,-axis])
                Ai=np.vstack((A,sector,beta*sector));bi=np.r_[b,np.zeros(3),-sector@base]
                candidate=project_2d(world,Ai,bi)
                if candidate is not None:
                    cost=np.sum((candidate-world)**2)
                    if cost<best:best=cost;selected=candidate
                    if cost<1e-18:break
    if selected is None:
        info.feasible=False;info.reason='cbf_infeasible';return done(nominal)
    next_velocity=base+beta*selected
    info.residual=np.array([gap[i]-(T+c.dt)*max(R@next_velocity)-(1-gamma)*h[i] for i,R in enumerate(supports)])
    if np.min(info.residual)<-1e-8 or np.linalg.norm(selected)>c.max_speed+1e-8 or np.linalg.norm(selected-velocity)>c.cbf_accel*tau+1e-8:
        info.feasible=False;info.reason='cbf_numerical_failure';return done(nominal)
    info.active=np.linalg.norm(selected-world)>1e-8
    return done(rot2d(observation.yaw).T@selected)
