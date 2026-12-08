#!/usr/bin/env python3
"""Export the exact native-v5 adapter, sensor rays and recovery fixtures for MATLAB.
No simulation launch, firmware mutation or radio access.
"""
import argparse,json,hashlib,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT),str(ROOT/'sim')]
from sim.hardware_alignment.native_v5 import generated_source,build,NativeV5,FIRMWARE
from sim.hardware_alignment.recovery import RecoveryConfig,RetreatRecovery
from dataclasses import asdict
from sim.ranger import cone_directions,RANGER_ORIGINS_BODY_M,RANGER_DIRECTIONS_BODY

def main(output):
 output.mkdir(parents=True,exist_ok=True)
 source=generated_source();(output/'native_v5_adapter.c').write_text(source)
 _,native=build()
 schema=dict(native=native,native_fields=list(NativeV5.fields),diagnostic_fields=list(NativeV5.diagnostic_fields),
  recovery=asdict(RecoveryConfig()),model=dict(mass_kg=.03,inertia_kgm2=[1.6572e-5,1.6656e-5,2.9262e-5],motor_profile='47-17',physics_dt_s=.001,control_dt_s=.02,
  ranger_period_s=.1,ranger_delay_s=.1,ranger_max_m=4.,invalid_mm=32767),
  rays={d:cone_directions(RANGER_DIRECTIONS_BODY[d]).tolist() for d in ['front','left','back','right']},
  origins={d:RANGER_ORIGINS_BODY_M[d] for d in ['front','left','back','right']},
  original_sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [FIRMWARE/'wedgebug.c',FIRMWARE/'front_safety.c',FIRMWARE/'pair_app.inc',ROOT/'sim/hardware_alignment/recovery.py']},
  scope='Code/config alignment only; MATLAB plant and estimator assumptions are recorded separately.')
 (output/'alignment_manifest.json').write_text(json.dumps(schema,indent=2)+'\n')
 fixtures=[]
 for enabled in [False,True]:
  nav=NativeV5(enabled,speed=.1,follow=.1,sweep=.3,start=(1.,2.),goal=(4.,2.));steps=[]
  for i in range(81):
   t=i*.02;seq=i//5+1;delivery=(i//5)*.1
   if t>=.8:seq=8;delivery=.7
   raw=[32767 if t<.3 else (600 if t<.5 else 250),32767,32767,32767]
   est=[1.+.1*min(t,.6),2.,.1 if t<.6 else 0.,0.,0.]
   result=nav.step(t,est,raw,seq,delivery);a=np.array(list(result.values()));valid=np.isfinite(a)
   steps.append(dict(t=t,estimate=est,raw=raw,seq=seq,delivery=delivery,expected=np.where(valid,a,0).tolist(),finite=valid.tolist()))
  fixtures.append(dict(enabled=enabled,steps=steps))
 (output/'native_fixtures.json').write_text(json.dumps(fixtures,indent=2)+'\n')
 fixtures=[]
 for scenario in ['clearance','rear_blocked','stale','distance_limit','timeout']:
  recovery=RetreatRecovery();recovery.trigger(0,{'safety_state':2});steps=[]
  for i in range(101):
   t=i*.02;pos=[-.1*max(0,min(t-.34,.86)),0];vel=[0.,0.] if t<.34 or t>=1.2 else [-.1,0.]
   front=.1 if t<1.2 else .5;back=.9;age=.02
   if scenario=='rear_blocked':back=.3
   if scenario=='stale' and t>=.2:age=.4
   if scenario=='distance_limit' and t>.6:pos=[-.6,0.]
   if scenario=='timeout':
    front=.1
    if i==100:t=8.1
   u,rescan=recovery.update(t,pos,vel,[front,float('inf'),back,float('inf')],1,age)
   filtered=recovery.filter([.8,0.])
   steps.append(dict(t=t,position=pos,velocity=vel,front=front,back=back,age=age,state=recovery.state,reason=recovery.reason,
     override_valid=u is not None,override=[0.,0.] if u is None else u.tolist(),rescan=rescan,filtered=filtered.tolist()))
  fixtures.append(dict(scenario=scenario,steps=steps))
 (output/'recovery_fixtures.json').write_text(json.dumps(fixtures,indent=2)+'\n')
 print(output/'alignment_manifest.json')
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);args=p.parse_args();main(args.output)
