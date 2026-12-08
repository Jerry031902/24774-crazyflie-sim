"""Simulation/replay health interlock. Never connects to aircraft.

Candidate thresholds are experimental, not battery protection calibration.
Inhibit/request-land is distinct from horizontal braking. A latched fault
requires a new monitor/explicit reset; voltage rebound cannot auto-resume.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class HealthEvidence:
    sequence: int
    sample_time: float
    voltage: float
    flow_status: int
    flow_quality: float
    supervisor_info: int


@dataclass(frozen=True)
class HealthDecision:
    trip: bool
    reason: str = ''
    inhibit: bool = False
    request_land: bool = False


class HealthInterlock:
    def __init__(self, low_voltage=3.3, critical_voltage=3.0,
                 persistence=.2, max_age=.15):
        if not 0 < critical_voltage < low_voltage or persistence <= 0 or max_age <= 0:
            raise ValueError('Invalid health thresholds')
        if not all(math.isfinite(x) for x in (low_voltage,critical_voltage,persistence,max_age)):
            raise ValueError('Nonfinite health threshold')
        self.low_voltage,self.critical_voltage = low_voltage,critical_voltage
        self.persistence,self.max_age = persistence,max_age
        self.last_time = self.last_sample = -math.inf
        self.last_sequence = 0
        self.voltage_since = self.flow_since = None
        self.latched = ''

    def step(self, evidence, now, airborne=False):
        def fail(reason):
            self.latched = self.latched or reason
            return HealthDecision(True,self.latched,True,bool(airborne))
        if self.latched:
            return fail(self.latched)
        e=evidence
        values=(now,e.sample_time,e.voltage,e.flow_quality,e.flow_status,e.supervisor_info)
        if not all(math.isfinite(x) for x in values) or e.voltage<=0 or e.flow_quality<0:
            return fail('health_invalid')
        if e.flow_status!=int(e.flow_status) or e.supervisor_info!=int(e.supervisor_info):
            return fail('health_invalid')
        if now<self.last_time or not isinstance(e.sequence,int) or e.sequence<1 or \
                e.sequence<self.last_sequence or e.sample_time>now+1e-8 or \
                (e.sequence==self.last_sequence and e.sample_time!=self.last_sample) or \
                (e.sequence>self.last_sequence and e.sample_time<=self.last_sample):
            return fail('health_time_or_sequence')
        self.last_time,self.last_sample,self.last_sequence=now,e.sample_time,e.sequence
        if now-e.sample_time>self.max_age+1e-8:
            return fail('health_stale')
        if int(e.supervisor_info)&0x8e0:
            return fail('health_supervisor_interlock')
        if e.voltage<self.critical_voltage:
            return fail('health_critical_voltage')
        low=e.voltage<self.low_voltage
        bad_flow=int(e.flow_status) not in (0x30,0xb0) or e.flow_quality<=0
        self.voltage_since=(self.voltage_since if self.voltage_since is not None else now) if low else None
        self.flow_since=(self.flow_since if self.flow_since is not None else now) if bad_flow else None
        if self.voltage_since is not None and now-self.voltage_since>=self.persistence-1e-9:
            return fail('health_sustained_voltage')
        if self.flow_since is not None and now-self.flow_since>=self.persistence-1e-9:
            return fail('health_sustained_flow')
        # No motion authorization from one bad preflight sample. During flight,
        # temporal qualification prevents a short quality glitch commanding land.
        inhibit=(low or bad_flow) and not airborne
        return HealthDecision(False,'health_qualifying' if low or bad_flow else '',inhibit,False)
