"""Restricted unloaded forward experiment. No radio, planner or PID changes.

Static wide plate normal to the fixed world heading; lateral space is cleared.
The discrete CBF is a model-based filter, NOT a certificate for firmware PID.
This module deliberately does not modify the historical 2-D supervisor.
"""
from dataclasses import dataclass, asdict
import math
import time
import numpy as np
from .core import raw_problem


@dataclass(frozen=True)
class ForwardConfig:
    dt: float = .02
    speed: float = .1
    tau: float = .25
    horizon: float = .6
    rate: float = 4.
    velocity_error: float = .01
    step_error: float = .0001
    reserve: float = .1
    backup_reserve: float = .04
    response: float = .25
    decel: float = .5
    stop_enter: float = .03
    stop_exit: float = .04
    stop_dwell: float = .3
    clear_frames: int = 3
    deadline: float = .02
    lateral_limit: float = .15
    lateral_speed_limit: float = .08
    yaw_limit: float = math.radians(8)
    tilt_limit: float = math.radians(20)
    z_min: float = .15
    z_max: float = .45

    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0 for v in asdict(self).values()):
            raise ValueError('Forward parameters must be finite and positive')
        if not (self.dt <= self.tau and self.stop_enter < self.stop_exit
                and self.backup_reserve < self.reserve and self.z_min < self.z_max
                and self.speed <= .2 and self.clear_frames == int(self.clear_frames)):
            raise ValueError('Invalid forward experiment bounds')
        # Covers the configured speed envelope, not a measured plant bound.
        if self.horizon < self.response+self.speed/(2*self.decel):
            raise ValueError('CBF horizon does not cover configured stopping envelope')


@dataclass
class ForwardDecision:
    command: float = 0.
    state: str = 'BRAKE'
    reason: str = ''
    source: str = ''
    gap: float = math.nan
    barrier: float = math.nan
    residual: float = math.nan
    boundary_buffer: float = 0.
    cbf_active: bool = False
    solve_seconds: float = 0.
    stopped: bool = False


def solve_forward(gap, velocity, nominal, c):
    """Analytic solution of min (u-nominal)^2 with affine DCBF and box bounds.

v is increased by a configured error allowance. A worst one-step h error is
subtracted from the predicted barrier. Both allowances require calibration.
Returns (command,h,residual,reason), never a nominal command on failure.
"""
    if not all(math.isfinite(x) for x in (gap, velocity, nominal)) or not 0 <= nominal <= c.speed:
        return 0., math.nan, math.nan, 'invalid_cbf_input'
    v = max(velocity+c.velocity_error, 0.)
    h = gap-c.horizon*v
    if h < 0:
        return 0., h, math.nan, 'cbf_outside_set'
    beta = c.dt/c.tau
    gamma = 1-math.exp(-c.rate*c.dt)
    # h_next = gap - (dt+T)*[(1-beta)*v + beta*u].
    upper = (gamma*gap+(1-gamma)*c.horizon*v
             -(c.dt+c.horizon)*(1-beta)*v-c.step_error)/((c.dt+c.horizon)*beta)
    if upper < -1e-10:
        return 0., h, math.nan, 'cbf_infeasible'
    u = min(nominal, max(0., upper))
    residual = gap-(c.dt+c.horizon)*((1-beta)*v+beta*u)-c.step_error-(1-gamma)*h
    if residual < -1e-9:
        return 0., h, residual, 'cbf_numerical_failure'
    return u, h, residual, ''


class ForwardSafety:
    def __init__(self, method, sensing, config=None, origin=(1.,4.), heading=0., auto_resume=False):
        if method not in ('off','rule','cbf'):
            raise ValueError('Unknown forward method')
        if sensing.require_motion_coverage:
            raise ValueError('Forward mode has explicit domain bounds, not a 2-D coverage gate')
        self.method,self.sensing,self.config = method,sensing,config or ForwardConfig()
        if not math.isclose(self.config.dt,sensing.dt,abs_tol=1e-12):
            raise ValueError('Forward model and sensing control periods must agree')
        self.origin=np.asarray(origin,float);self.axis=np.array([math.cos(heading),math.sin(heading)])
        self.side=np.array([-self.axis[1],self.axis[0]]);self.heading=heading
        self.auto_resume=auto_resume
        self.state='RUN';self.last_time=None;self.last_frame=None
        self.slow_since=None;self.stop_confirmed=False;self.clear_count=0;self.clear_seq=0
        self.interventions=0;self.latched_reason='';self.latched_source=''

    def step(self, observation, frame, now, nominal=None):
        c=self.config;s=self.sensing;d=ForwardDecision(state=self.state)
        nominal=c.speed if nominal is None else nominal
        fault='';source='health'
        if not math.isfinite(now) or now < 0:
            raise ValueError('Invalid control time')
        if self.last_time is not None and (now<=self.last_time or now-self.last_time>s.heartbeat_timeout+1e-9):
            fault='control_tick_timeout'
        elif self.last_time is not None and not math.isclose(now-self.last_time,c.dt,abs_tol=1e-7):
            fault='control_period_mismatch'
        self.last_time=now
        if not observation.finite(): fault='invalid_estimate'
        elif (abs((observation.position[:2]-self.origin)@self.side)>c.lateral_limit
              or abs(observation.velocity[:2]@self.side)>c.lateral_speed_limit
              or abs(math.atan2(math.sin(observation.yaw-self.heading),math.cos(observation.yaw-self.heading)))>c.yaw_limit
              or not c.z_min<=observation.position[2]<=c.z_max
              or math.acos(np.clip(observation.rotation[2,2],-1,1))>c.tilt_limit
              or np.linalg.norm(observation.velocity[:2])>s.max_speed):
            fault='experiment_boundary'
        if not math.isfinite(nominal) or not 0<=nominal<=c.speed:
            fault='invalid_intent'
        fault=fault or raw_problem(frame,now,s)
        if not fault:
            signature=(frame.seq,frame.sample_time,frame.delivery_time,tuple(frame.ranges),tuple(frame.status),
                       tuple(frame.position),tuple(frame.rotation.ravel()))
            if self.last_frame is not None:
                prev=self.last_frame
                if (frame.seq<prev[0] or (frame.seq==prev[0] and signature!=prev)
                        or (frame.seq>prev[0] and frame.sample_time<=prev[1])):
                    fault='nonmonotonic_frame'
            if not fault:self.last_frame=signature
        if fault:
            # A domain/health violation requires a new experiment, not automatic retry.
            self.state='ABORT';d.state='ABORT';d.reason=fault;d.source=source
            return d
        if self.state=='ABORT':
            d.state='ABORT';d.reason='abort_latched';d.source='health';return d
        axis3=np.r_[self.axis,0.]
        angle=math.acos(np.clip(frame.rotation[:,0]@axis3,-1,1))+s.half_fov
        if angle>=math.pi/2:
            self.state='ABORT';d.state='ABORT';d.reason='sample_orientation';d.source='health';return d
        # Nearest-hit cone to fixed normal plate: conservative projected gap.
        age=max(0.,now-frame.sample_time)
        travel=max(0.,(observation.position[:2]-frame.position[:2])@self.axis)+c.velocity_error*age
        d.gap=(min(frame.ranges[0],s.range_max)+s.offsets[0])*math.cos(angle)-s.radius-travel-s.noise_sigma*s.noise_std
        v=float(observation.velocity[:2]@self.axis)
        speed=float(np.linalg.norm(observation.velocity[:2]));closure=max(0.,v+c.velocity_error)
        # Stopping dwell uses a separate Schmitt threshold; it does not release motion.
        if self.stop_confirmed:
            if speed>=c.stop_exit:self.stop_confirmed=False;self.slow_since=None
        elif speed<=c.stop_enter:
            if self.slow_since is None:self.slow_since=now
            self.stop_confirmed=now-self.slow_since>=c.stop_dwell-1e-9
        else:self.slow_since=None
        d.stopped=self.stop_confirmed
        stop=closure*c.response+closure**2/(2*c.decel)
        trip='';u=nominal
        if self.method!='off':
            if d.gap<=s.hard_gap:trip='hard_distance';source='backup'
            elif d.gap<=c.backup_reserve+stop:trip='backup_distance';source='backup'
            elif self.method=='rule' and d.gap<=c.reserve+stop:
                trip='stopping_distance';source='rule'
            elif self.method=='cbf':
                started=time.perf_counter()
                u,d.barrier,d.residual,trip=solve_forward(d.gap-c.reserve,v,nominal,c)
                d.solve_seconds=time.perf_counter()-started
                if d.solve_seconds>c.deadline:trip='cbf_deadline'
                d.cbf_active=bool(not trip and u<nominal-1e-9);source='cbf'
                # Stop BEFORE the model-set boundary becomes comparable with a
                # two-packet range change. This is an explicit hybrid terminal
                # rule, not a new feasibility claim or a tuned smaller margin.
                d.boundary_buffer=(2*s.noise_sigma*s.noise_std
                                   +c.velocity_error*s.ranger_period+c.step_error)
                if (not trip and nominal>0 and 0<=d.barrier<=d.boundary_buffer):
                    trip='cbf_boundary_stop'
        if trip:
            if self.state=='RUN':self.interventions+=1
            self.state='BRAKE';self.latched_reason=trip;self.latched_source=source
        if self.state=='BRAKE' and d.stopped:self.state='HOLD'
        if self.state=='RUN' and d.cbf_active and d.stopped:
            self.state='HOLD';self.latched_reason='cbf_stop';self.latched_source='cbf'
        if self.state=='HOLD':
            # Recovery requires sufficient room for intended cruise, not just zero-speed clearance.
            cruise=nominal+c.velocity_error
            clear_gap=c.reserve+max(cruise*c.response+cruise**2/(2*c.decel),c.horizon*cruise)+.02
            clear=not trip and d.stopped and d.gap>clear_gap
            if not clear:self.clear_count=0
            elif frame.seq>self.clear_seq:self.clear_count+=1
            self.clear_seq=max(self.clear_seq,frame.seq)
            if self.auto_resume and self.clear_count>=c.clear_frames:
                self.state='RUN';self.clear_count=0;self.latched_reason=self.latched_source=''
        d.state=self.state;d.command=u if self.state=='RUN' else 0.
        d.cbf_active=bool(d.cbf_active and self.state=='RUN')
        d.reason=trip or (self.latched_reason if self.state!='RUN' else '')
        d.source=source if trip else (self.latched_source if self.state!='RUN' else ('cbf' if d.cbf_active else ''))
        return d
