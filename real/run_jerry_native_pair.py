#!/usr/bin/env python3
"""Jerry's pinned onboard runner, dSweep=.3; optional onboard rule Safety.
No host control loop, no added shared flight guards, no bench prerequisite.
Default dry-run, original --fly prompts for Enter before starting the app.
"""
import argparse,hashlib,importlib.util,json,re,sys
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
RUNNER=ROOT/'real/wedgebug_mission.py'
RUNNER_SHA='b0c6f63334efab4efe0a61efb026ce7d82e4375abc2cacf9dadd744199d74e21'
URI='radio://0/80/2M/E7E7E7E701'

def native_params(original,enabled,freeze):
    def parameters(m,args):
        p=original(m,args)
        p['wedgebug.zMax']=.45 # Same as Kelvin's prior jerry_low_speed.py.
        p['wbsafety.enable']=int(enabled);p['wbsafety.freeze']=int(freeze)
        return p
    return parameters

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--safety',choices=('off','on'),required=True)
    p.add_argument('--name',required=True);p.add_argument('--uri',default=URI)
    p.add_argument('--mission',choices=('clear','one_box'),default='one_box')
    p.add_argument('--freeze',action='store_true');p.add_argument('--fly',action='store_true')
    p.add_argument('--dry-seconds',type=float,default=15.)
    p.add_argument('--fan-note',default='',help='Operator description only; does not control a fan')
    a=p.parse_args(argv)
    if not re.fullmatch(r'[A-Za-z0-9_-]+',a.name):p.error('Invalid name')
    if not 1<=a.dry_seconds<=60:p.error('--dry-seconds must be1..60')
    if not RUNNER.is_file() or hashlib.sha256(RUNNER.read_bytes()).hexdigest()!=RUNNER_SHA:
        p.error('Pinned Jerry runner missing or modified')
    spec=importlib.util.spec_from_file_location('jerry_native_original',RUNNER)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    from jerry_telemetry import guarded_telemetry
    original_check=module.check_drone
    def check_drone(cf):
        original_check(cf)
        # Configuration identity, before writes/arming. Not a flight guard.
        if cf.param.values.get('wbsafety',{}).get('version') is None:
            raise RuntimeError('Flash build/jerry_native_pair/cf2.bin first; onboard Safety firmware absent')
        if int(cf.param.get_value('wbsafety.version'))!=5:
            raise RuntimeError('Native Safety v5 required; flash build/jerry_native_pair/cf2.bin')
    module.check_drone=check_drone
    module.REASONS[17]='Safety could not continue; landed'
    module.mission_params=native_params(module.mission_params,a.safety=='on',a.freeze)
    module.LOG_BLOCKS={**module.LOG_BLOCKS,'safety':(100,[
        'wbsafety.enabled','wbsafety.state','wbsafety.reason','wbsafety.brakes',
        'wbsafety.resumes','wbsafety.gap','wbsafety.age','wbsafety.freeze',
        'wbsafety.front','wbsafety.stopDist'])}
    module.Telemetry=guarded_telemetry(module.Telemetry,module.LOG_BLOCKS,module.LogConfig)
    mission=ROOT/'real/jerry_native_pair/one_box.json'
    options=[str(mission)] if a.mission=='one_box' else []
    target='3' if a.mission=='one_box' else '.5'
    fence=['-.5','3.8','-1.5','1.5'] if a.mission=='one_box' else ['-.2','.8','-.3','.3']
    source_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest()
                   for f in (ROOT/'real/jerry_native_pair/firmware/src').iterdir() if f.is_file()}
    note=json.dumps(dict(architecture='Jerry onboard + optional onboard rule Safety',
        native_safety_version=5,sensor_policy='front_brake_and_packet_age_only',
        safety=a.safety,freeze=a.freeze,fan_note=a.fan_note,dSweep=.3,source_sha256=source_hashes,
        no_added_host_flight_guards=True,hardware_validated=False))
    options+=['--name',a.name,'--uri',a.uri,'--start','0','0','--target',target,'0',
        '--psi0-deg','0','--height','.3','--fence',*fence,'--max-time','120',
        '--hold-time','2','--nav','vCruise=.1','--nav','vFollow=.1','--nav','dSweep=.3',
        '--out',str(ROOT/'real/data'),'--note',note]
    if not a.fly:options+=['--dry-run','--dry-seconds',str(a.dry_seconds)]
    return module.main(options)

if __name__=='__main__':raise SystemExit(main())
