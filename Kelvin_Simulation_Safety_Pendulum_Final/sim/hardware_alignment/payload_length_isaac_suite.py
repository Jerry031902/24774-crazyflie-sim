"""Transfer length-aware rule to actual PhysX; never count MATLAB as Isaac."""
import argparse,json,os,signal,subprocess,sys,traceback
from pathlib import Path
import numpy as np
from .loaded_isaac.overnight import model_gate
from .payload_length_safety import LengthSafety

ROOT=Path(__file__).resolve().parents[2]

def run(out,table):
    out.mkdir(parents=True,exist_ok=False);report=dict(workflow='running',cases=[],checks=[],hardware_changed=False)
    def save(): (out/'SUMMARY.json').write_text(json.dumps(report,indent=2)+'\n')
    def job(name,argv):
        folder=out/name;folder.parent.mkdir(parents=True,exist_ok=True)
        print('LENGTH_ISAAC_START='+name,flush=True)
        cmd=[sys.executable,'-m','sim.hardware_alignment.loaded_isaac.case','--output',str(folder),'--length-table',str(table),*argv]
        with (out/(name.replace('/','_')+'.log')).open('w') as stream:
            proc=subprocess.Popen(cmd,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
            try: code=proc.wait(timeout=1800)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL);proc.wait();raise RuntimeError('Case timeout: '+name)
        p=folder/'result.json'
        if code or not p.exists():raise RuntimeError('Missing/failed case: '+name)
        r=json.loads(p.read_text());report['cases'].append(dict(name=name,result=r));save()
        print('LENGTH_ISAAC_END='+name+' '+str(r.get('outcome')),flush=True)
        return r
    try:
        for L in (.1,.2,.25):
            LengthSafety(table,L) # Reject unidentified/failed model before GPU work.
            stem=f'length_{round(1000*L):03d}mm';common=['--length',str(L)]
            h=job(stem+'/hover',['--experiment','hover','--speed','0','--duration','2','--record',*common])
            gate=model_gate(h,'hover');report['checks'].append(dict(name=stem+'/hover',**gate));save()
            if not gate['passed']:raise RuntimeError('Hover/render gate failed: '+stem)
            b=job(stem+'/braking',['--experiment','braking','--speed','1',*common])
            gate=model_gate(b,'braking');report['checks'].append(dict(name=stem+'/braking',**gate));save()
            if not gate['passed']:raise RuntimeError('Braking gate failed: '+stem)
            modes={m:job(stem+'/'+m,['--experiment','popup','--method',m,'--speed','1','--gap','.51',
                     '--appearance','0','--sweep','.3','--record-physics',*common]) for m in ('off','on','payload')}
            rs=list(modes.values());checks={k:all(r.get(k)==rs[0].get(k) for r in rs[1:]) for k in ('protocol','pid','model','source_sha256','native_v5')}
            interventions=[r['first_intervention_s'] for r in rs if r.get('first_intervention_s') is not None]
            stop=min(interventions) if interventions else min(r['end_s'] for r in rs)
            histories=[np.load(out/stem/m/'physics_history.npy') for m in ('off','on','payload')]
            prefix=[a[a[:,0]<stop-1e-9] for a in histories]
            checks['common_prefix']=all(a.shape==prefix[0].shape and np.allclose(a,prefix[0],rtol=0,atol=1e-5) for a in prefix[1:])
            checks['all_measured']=all(r.get('status')=='measured' for r in rs)
            review=dict(length_m=L,controls_valid=all(checks.values()),checks=checks,
                        payload_arrived_without_collision=modes['payload']['arrived'] and not modes['payload']['collision'])
            report['checks'].append(review);save()
            if not review['controls_valid']:raise RuntimeError('Pair controls failed: '+stem)
        report['workflow']='finished'
    except BaseException as e:
        report.update(workflow='finished_with_error',error=f'{type(e).__name__}: {e}');traceback.print_exc()
    finally:
        save();(out/'COMPLETE').write_text(report['workflow']+'\n')
        print('PAYLOAD_LENGTH_ISAAC_COMPLETE='+str(out),flush=True)
    return 0 if report['workflow']=='finished' else 1

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--table',type=Path,required=True)
    a=p.parse_args();raise SystemExit(run(a.output,a.table))
