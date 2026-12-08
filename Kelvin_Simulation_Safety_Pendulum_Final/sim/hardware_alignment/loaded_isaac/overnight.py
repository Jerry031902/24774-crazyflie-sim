"""Bounded overnight physics screening + HD recording, with a final report even on failure."""
import argparse,json,os,subprocess,sys,time,traceback,shutil,signal,hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
def read(p):return json.loads(p.read_text()) if p.is_file() else dict(status='failed',error='Missing result.json; inspect process log')
def model_gate(r,kind):
 checks=dict(measured=r.get('status')=='measured',no_collision=not r.get('collision',True),constraint=r.get('max_rope_error_m',1)<.002,
  height=r.get('max_height_error_m',1)<.025,floor=r.get('min_payload_floor_gap_m',-1)>0)
 if kind=='hover':checks['quiet']=r.get('final_horizontal_speed_m_s',1)<.03;checks['rendered']=r.get('capture',{}).get('status')=='encoded'
 else:checks['stopped']=r.get('final_horizontal_speed_m_s',1)<.05
 return dict(checks=checks,passed=all(checks.values()),scope='Declared numerical usability checks; not hardware safety bounds')
def pair_review(folder):
 off,on=(read(folder/m/'result.json') for m in ('off','on'));checks=dict(both_measured=off.get('status')==on.get('status')=='measured',same_protocol=off.get('protocol')==on.get('protocol'),same_pid=off.get('pid')==on.get('pid'),same_sources=off.get('source_sha256')==on.get('source_sha256'),no_early_intervention=off.get('interventions_before_popup',1)==on.get('interventions_before_popup',1)==0)
 checks['same_native_sources']=bool(off.get('native_v5')) and off.get('native_v5')==on.get('native_v5')
 checks['same_physics_model']=bool(off.get('model')) and off.get('model')==on.get('model')
 packets=[r.get('first_box_packet') for r in (off,on)]
 checks['same_packet_schedule']=bool(all(packets)) and all(abs(packets[0][k]-packets[1][k])<1e-8 for k in ('sample_s','delivery_s'))
 checks['packet_range_within_1mm']=bool(all(packets)) and abs(packets[0]['range_mm']-packets[1]['range_mm'])<=1
 try:
  a,b=(np.load(folder/m/'pre_event_physics.npy') for m in ('off','on'));checks['same_prefix_shape']=a.shape==b.shape==(3020,33);checks['same_prefix_1e_5']=checks['same_prefix_shape'] and bool(np.allclose(a,b,rtol=0,atol=1e-5));delta=float(np.max(np.abs(a-b))) if checks['same_prefix_shape'] else None
 except Exception as e:checks['same_prefix_1e_5']=False;delta=None
 valid=all(checks.values());contrast=valid and off.get('collision') and not on.get('collision',True) and on.get('arrived') and on.get('outcome')=='goal_reached'
 box_hit=off.get('physical_box_contact') is not None or min([v for v in (off.get('min_body_box_gap_m'),off.get('min_load_box_gap_m'),off.get('min_cable_box_gap_m')) if v is not None] or [1])<=0
 contrast=bool(contrast and box_hit)
 result=dict(controls_valid=valid,checks=checks,max_prefix_abs_difference=delta,collision_contrast=contrast,off=off,on=on,scope='PhysX prefix tolerance 1e-5 in recorded SI state/target/wrench columns; native source/physics inputs must also match')
 (folder/'comparison.json').write_text(json.dumps(result,indent=2)+'\n');return result

def validate_reusable_hover(folder):
 r=read(folder/'result.json')
 if r.get('experiment')!='hover' or not r.get('actual_physx') or not model_gate(r,'hover')['passed']:
  raise RuntimeError('Saved hover did not pass the unchanged physics/render gate')
 # Only recorder/orchestrator/reporting code may differ. The physics/control
 # source fingerprints of the saved run must still match this workspace.
 required=['sim/hardware_alignment/loaded_isaac/'+n+'.py' for n in ('case','geometry','physical_load','native_pid')]
 required+=['sim/ranger.py','sim/run_sim.py','sim/hardware_alignment/recovery.py']
 hashes={**r.get('source_sha256',{}),**r.get('pid',{}).get('sources',{})}
 for name in set(required+list(r.get('pid',{}).get('sources',{}))):
  path=ROOT/name
  if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=hashes.get(name):
   raise RuntimeError('Saved hover physics/control source changed: '+name)
 capture=r['capture']
 for camera,name in [('close','close_1920x1080.mp4'),('overview','overview.mp4')]:
  path=folder/name
  if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=capture.get(camera+'_sha256'):
   raise RuntimeError('Saved hover movie missing or changed: '+name)
 return r

def main(out,reuse_hover=None):
 out.mkdir(parents=True,exist_ok=True);deadline=time.monotonic()+7.5*3600;report=dict(workflow='running',stages=[],recordings=[]);ffmpeg=ROOT/'build/video_tools/ffmpeg'
 def save():
  (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
 def job(name,argv,record=False):
  remaining=deadline-time.monotonic()
  if remaining<60:raise RuntimeError('Declared 7.5 hour overnight budget reached')
  target=out/name;target.parent.mkdir(parents=True,exist_ok=True);log=out/(name.replace('/','_')+'.log')
  cmd=[sys.executable,'-m','sim.hardware_alignment.loaded_isaac.case','--output',str(target),'--ffmpeg',str(ffmpeg),*argv]
  print('OVERNIGHT_START='+name,flush=True)
  with log.open('w') as stream:
   proc=subprocess.Popen(cmd,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
   try:code=proc.wait(timeout=min(5400 if record else 1800,remaining))
   except subprocess.TimeoutExpired:
    os.killpg(proc.pid,signal.SIGKILL);proc.wait();code=-999
  result=read(target/'result.json');report['stages'].append(dict(name=name,returncode=code,status=result.get('status'),outcome=result.get('outcome'),error=result.get('error')));save();print('OVERNIGHT_END='+name+' '+str(result.get('outcome',result.get('error'))),flush=True);return result
 try:
  from sim.hardware_alignment.loaded_isaac.native_pid import build
  from sim.hardware_alignment.native_v5 import build as build_nav
  from sim.hardware_alignment.compose_viewport_pair import font
  build();build_nav();font(40);font(40,True);subprocess.run([str(ffmpeg),'-version'],check=True,stdout=subprocess.DEVNULL)
  print('OUTPUT='+str(out),flush=True);print('DISK_FREE_GB='+str(round(shutil.disk_usage(out).free/1e9,1)),flush=True)
  if reuse_hover:
   hover=validate_reusable_hover(reuse_hover)
   shutil.copytree(reuse_hover,out/'hover_render_check')
   report['hover_reused_from']=str(reuse_hover)
   report['stages'].append(dict(name='hover_render_check',returncode=0,status=hover['status'],outcome=hover['outcome'],error='',reused=True))
   print('REUSED_VALIDATED_HOVER='+str(reuse_hover),flush=True)
  else: hover=job('hover_render_check',['--experiment','hover','--speed','0','--duration','2','--record'],True)
  report['hover_gate']=model_gate(hover,'hover');save()
  if not report['hover_gate']['passed']:raise RuntimeError('Coupled hover/render gate failed; inspect hover_render_check.log/result.json')
  for speed in (.5,1.):
   r=job('braking_'+str(speed).replace('.','p'),['--experiment','braking','--speed',str(speed)]);report['braking_'+str(speed)+'_gate']=model_gate(r,'braking');save()
   if not report['braking_'+str(speed)+'_gate']['passed']:raise RuntimeError('Coupled braking gate failed at '+str(speed)+' m/s')
  pairs=[]
  gaps=[.51,.50,.52,.49,.53];(out/'declared_plan.json').write_text(json.dumps(dict(screening_gaps_m=gaps,world_event_s=3.02,speed_m_s=1.,recording_selection='Up to two valid contrasts, ranked by minimum ON component box clearance. If none, record .51 as an explicitly unsuccessful diagnostic.',max_wall_hours=7.5),indent=2)+'\n')
  for gap in gaps:
   name=f'screen/gap_{round(gap*1000):04d}mm'
   for mode in ('off','on'):job(name+'/'+mode,['--experiment','popup','--method',mode,'--gap',str(gap)])
   r=pair_review(out/name);pairs.append((gap,r));print(f'PAIR {gap:.3f} valid={r["controls_valid"]} contrast={r["collision_contrast"]}',flush=True)
  valid=[(g,r) for g,r in pairs if r['collision_contrast']];valid.sort(key=lambda x:min(x[1]['on'][k] for k in ('min_body_box_gap_m','min_load_box_gap_m','min_cable_box_gap_m')),reverse=True)
  selected=valid[:2] if valid else [next(x for x in pairs if abs(x[0]-.51)<1e-9)]
  report['screening']=dict(total_pairs=len(pairs),valid_pairs=sum(r['controls_valid'] for _,r in pairs),contrast_gaps_m=[g for g,r in pairs if r['collision_contrast']]);save()
  for gap,screen in selected:
   name=f'recordings/gap_{round(gap*1000):04d}mm'
   for mode in ('off','on'):job(name+'/'+mode,['--experiment','popup','--method',mode,'--gap',str(gap),'--record'],True)
   folder=out/name;r=pair_review(folder);entry=dict(gap_m=gap,controls_valid=r['controls_valid'],collision_contrast=r['collision_contrast'],folder=name)
   try:
    if r['off'].get('capture',{}).get('status')!='encoded' or r['on'].get('capture',{}).get('status')!='encoded':raise RuntimeError('One camera recording did not encode')
    cmd=[sys.executable,'-m','sim.hardware_alignment.loaded_isaac.compose',str(folder),'--ffmpeg',str(ffmpeg)]
    if os.environ.get('KEEP_LOADED_PNG')=='1':cmd.append('--keep-frames')
    with (folder/'compose.log').open('w') as stream:
     proc=subprocess.Popen(cmd,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
     try:code=proc.wait(timeout=min(2700,max(1,deadline-time.monotonic())))
     except subprocess.TimeoutExpired:
      os.killpg(proc.pid,signal.SIGKILL);proc.wait();raise RuntimeError('Comparison encoding timeout; individual camera movies remain')
    if code:raise RuntimeError('Comparison encoding failed; inspect compose.log')
    entry['video']=read(folder/'video_manifest.json')
    entry['same_screening_outcomes']=all(r[m].get(k)==screen[m].get(k) for m in ('off','on') for k in ('collision','arrived','outcome','collision_component'))
   except BaseException as e:entry['video_error']=str(e);traceback.print_exc()
   report['recordings'].append(entry);save()
  report['workflow']='finished';report['result']='contrast_confirmed' if any(r.get('collision_contrast') and r.get('same_screening_outcomes') and r.get('video',{}).get('actual_rtx') for r in report['recordings']) else 'no_confirmed_recorded_contrast'
 except BaseException as e:
  report.update(workflow='finished_with_error',result='review_needed',error=f'{type(e).__name__}: {e}');(out/'orchestrator_exception.txt').write_text(traceback.format_exc());traceback.print_exc()
 finally:
  save();lines=['# Coupled Isaac overnight results','',f"Workflow: {report['workflow']}",f"Result: {report.get('result','incomplete')}",'',report.get('error',''),'','## Stages','']
  lines += [f"- {s['name']}: {s.get('status')} / {s.get('outcome')} / exit {s['returncode']}" for s in report['stages']]
  lines+=['','## Recordings','']+[f"- {r['folder']}/comparison_4k.mp4; contrast={r['collision_contrast']}; video error={r.get('video_error','none')}" for r in report['recordings']]
  lines+=['','Actual coupled PhysX runs and actual RTX images. A failed gate or missing video is not a successful experiment. No hardware was connected. Raw trace/result/contact files and individual HD movies are retained. After successful composition, PNG frames are removed unless KEEP_LOADED_PNG=1.']
  (out/'REPORT_EN.md').write_text('\n'.join(lines)+'\n');(out/'COMPLETE').write_text(report['workflow']+'\n');print('OVERNIGHT_COMPLETE='+str(out),flush=True)
 return 0 if report['workflow']=='finished' else 1
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--reuse-hover',type=Path);a=p.parse_args();raise SystemExit(main(a.output,a.reuse_hover))
