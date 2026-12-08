"""Experimental simulation-only recovery after a native-v5 emergency stop.

No object identity/map/truth inputs. The original navigator is paused only
while braking/backing off, then receives its original scan request. Existing
v5 remains the default; this candidate is not deployed hardware firmware.
"""
from dataclasses import dataclass,asdict
import math
import numpy as np


@dataclass(frozen=True)
class RecoveryConfig:
    stop_speed_m_s: float=.03
    stop_dwell_s: float=.3
    scan_front_range_m: float=.45
    retreat_speed_m_s: float=.1
    minimum_back_range_m: float=.6
    maximum_age_s: float=.35
    maximum_retreat_m: float=.5
    maximum_phase_s: float=8.
    maximum_cycles: int=2
    recovery_speed_cap_m_s: float=.2


def raw_meters(raw):
    raw=float(raw)
    if math.isnan(raw) or raw<0:return math.nan
    return math.inf if raw>=32767 or raw>4000 else raw/1000


class RetreatRecovery:
    """The outputs are velocity references, never edits to physical state."""
    def __init__(self,config=None):
        self.config=config or RecoveryConfig();self.state='RUN';self.reason=''
        self.cycles=0;self.scan_requests=0;self.started=None;self.stopped_since=None
        self.anchor=None;self.maximum_observed_retreat=0.;self.events=[]

    @property
    def paused(self):return self.state in ('BRAKE','BACKOFF','BACKOFF_STOP','FAILED')

    def trigger(self,now,native):
        if int(native.get('safety_state',0))!=2 or self.paused:return False
        self.cycles+=1;self.started=float(now);self.stopped_since=None;self.anchor=None
        if self.cycles>self.config.maximum_cycles:self.fail(now,'cycle_limit')
        else:self.transition(now,'BRAKE','native_v5_stop')
        return True

    def transition(self,now,state,reason):
        self.state=state;self.reason=reason
        self.events.append(dict(t=float(now),state=state,reason=reason))

    def fail(self,now,reason):self.transition(now,'FAILED',reason)

    def confirmed_stop(self,now,velocity):
        if np.linalg.norm(velocity)<self.config.stop_speed_m_s:
            if self.stopped_since is None:self.stopped_since=float(now)
            return now-self.stopped_since>=self.config.stop_dwell_s-1e-8
        self.stopped_since=None;return False

    def update(self,now,position,velocity,ranges,sequence,age):
        """Return (override body XY reference, request original scan).

        Only estimated XY position/velocity and decoded range registers are
        accepted. Heading stays under the existing zero-yaw-rate PID target.
        """
        if not self.paused:return None,False
        zero=np.zeros(2);c=self.config
        if self.state=='FAILED':return zero,False
        if not sequence or not math.isfinite(age) or age>c.maximum_age_s:
            self.fail(now,'stale_ranger');return zero,False
        if now-self.started>c.maximum_phase_s:
            self.fail(now,'recovery_timeout');return zero,False
        front,back=float(ranges[0]),float(ranges[2])
        if math.isnan(front):self.fail(now,'unknown_front');return zero,False
        if self.anchor is not None:
            distance=float(np.linalg.norm(np.asarray(position)-self.anchor))
            self.maximum_observed_retreat=max(self.maximum_observed_retreat,distance)
            if distance>c.maximum_retreat_m:
                self.fail(now,'retreat_distance_limit');return zero,False
        if self.state=='BRAKE':
            if self.confirmed_stop(now,velocity):
                self.stopped_since=None
                if front>=c.scan_front_range_m:self.transition(now,'BACKOFF_STOP','already_clear')
                elif math.isnan(back) or back<c.minimum_back_range_m:self.fail(now,'back_not_clear')
                else:
                    self.anchor=np.asarray(position,dtype=float).copy()
                    self.transition(now,'BACKOFF','restore_scan_clearance')
            return zero,False
        if self.state=='BACKOFF':
            if front>=c.scan_front_range_m:
                self.stopped_since=None;self.transition(now,'BACKOFF_STOP','scan_clearance_reached')
                return zero,False
            if math.isnan(back) or back<c.minimum_back_range_m:
                self.fail(now,'back_not_clear');return zero,False
            return np.array([-c.retreat_speed_m_s,0.]),False
        if self.state=='BACKOFF_STOP':
            if front<c.scan_front_range_m-.03:
                self.fail(now,'clearance_lost');return zero,False
            if self.confirmed_stop(now,velocity):
                self.scan_requests+=1;self.transition(now,'RECOVER','original_scan_requested')
                return zero,True
            return zero,False
        raise RuntimeError('Unknown recovery state '+self.state)

    def filter(self,command):
        command=np.asarray(command,dtype=float)
        if self.state!='RECOVER':return command.copy()
        norm=float(np.linalg.norm(command));cap=self.config.recovery_speed_cap_m_s
        return command*(cap/norm) if norm>cap else command.copy()

    def report(self):
        return dict(state=self.state,reason=self.reason,cycles=self.cycles,scan_requests=self.scan_requests,
                    maximum_observed_retreat_m=self.maximum_observed_retreat,events=self.events,
                    config=asdict(self.config),scope='Experimental simulation-only policy, not hardware-native v5 firmware')
