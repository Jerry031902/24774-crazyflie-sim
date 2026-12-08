"""Simulation-only length guard, matched to payload_length_safety.m.

No payload state or obstacle map enters this guard. A calibrated nominal body
stopping model and a full cable-reach sphere replace v5's old extent assumption.
"""
import json,math
from dataclasses import asdict
from pathlib import Path
from .recovery import RecoveryConfig

def nominal_distance(v):
    v=max(0.,float(v));d=.3368956679*v+.01*min(v/.03,1.)
    return max(d,v*v) if v>1.006252289 else d

class LengthSafety:
    def __init__(self,table,length,load_mass=.005,body_mass=.03):
        if isinstance(table,(str,Path)):table=json.loads(Path(table).read_text())
        if abs(load_mass-table['load_mass_kg'])>1e-12 or abs(body_mass-table['body_mass_kg'])>1e-12:
            raise ValueError('Payload/body mass outside identified model')
        r=next((x for x in table['records'] if abs(x['length_m']-length)<1e-10),None)
        if r is None:raise ValueError('Uncalibrated cable length')
        if not r['calibration_passed'] or not r['validation_passed']:raise ValueError('Identification/held-out gate failed')
        if table['anchor_body_m']!=[0,0,-.015]:raise ValueError('Unexpected anchor geometry')
        self.length=float(length);self.radius=max(math.hypot(.07,.025),.015+length+.01)
        self.gain=float(r['gain_s']);self.margin=float(table['distance_margin_m']);self.max_speed=float(table['max_speed_m_s'])
        self.events=[]

    def distance(self,v):
        v=max(0.,float(v))
        if not math.isfinite(v) or v>self.max_speed+1e-5:raise ValueError('Speed outside length-model calibration domain')
        loaded=self.gain*v+self.margin*min(v/.03,1.)
        return .03+max(.25+.055,self.radius+.05)+.35*v+max(nominal_distance(v),loaded)

    def recovery_config(self,base=None):
        c=asdict(base or RecoveryConfig());v=c['recovery_speed_cap_m_s']
        target=c['scan_front_range_m']+max(0,self.distance(v)-(.335+.35*v+nominal_distance(v)))
        extra=target-c['scan_front_range_m'];c['scan_front_range_m']=target;c['maximum_retreat_m']+=extra
        c['maximum_phase_s']+=extra/c['retreat_speed_m_s'];v=c['retreat_speed_m_s']
        c['minimum_back_range_m']=max(c['minimum_back_range_m'],self.distance(v))
        return RecoveryConfig(**c)

    def check(self,t,range_m,v,requested):
        demand=self.distance(v)
        stop=requested>0 and not (math.isinf(range_m) and range_m>0) and (math.isnan(range_m) or range_m<=demand)
        if stop:self.events.append(dict(t=float(t),range_m=float(range_m),velocity_m_s=float(v),required_m=demand))
        return stop,demand

    def report(self):
        return dict(version='length-envelope-v3',length_m=self.length,radius_m=self.radius,gain_s=self.gain,
                    interventions=len(self.events),events=self.events,
                    scope='Length-only nominal forward guard; no angle/map input; not deployed hardware')
