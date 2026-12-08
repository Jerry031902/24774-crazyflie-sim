#!/usr/bin/env python3
"""Reporting-only audit for unloaded revision D and valid CPU-PID round B."""
import argparse
import csv
import hashlib
import json
import statistics
from pathlib import Path
import numpy as np


def read(path):
    with Path(path).open() as f:return list(csv.DictReader(f))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    root=Path('build/final_project_safety');d=root/'run-20261125-D';cpu=root/'cpu-pid-cbf-20261125-B'
    rows=read(d/'results.csv');cases=json.loads((cpu/'results.json').read_text())
    evaluations=[r for r in rows if r['stage']=='E3_evaluation'];aggregate=[]
    methods=['off','legacy','motion_guard','cbf_scalar','cbf_vector']
    for m in methods:
        rr=[r for r in evaluations if r['method']==m]
        one=dict(method=m,trials=len(rr),completed=sum(r['success']=='1'for r in rr),
                 collisions=sum(r['collided']=='1'for r in rr))
        for scenario in ['multi','late_drift']:
            ss=[r for r in rr if r['scenario']==scenario]
            one[scenario+'_mean_duration_s']=statistics.mean(float(r['duration_s'])for r in ss)
            one[scenario+'_min_gap_m']=min(float(r['min_clearance'])for r in ss)
        aggregate.append(one)
    bench=[]
    for case in cases:
        name=f'{case["condition"]}_v{case["speed"]}_{case["method"]}'
        trace=read(cpu/name/'trace.csv');active=[r for r in trace if float(r['t'])>=6]
        brake=next((r for r in active if r['state']=='BRAKE'),None)
        row={k:case[k]for k in ('condition','speed','method','collision','error','min_gap','first_stop_s',
             'max_reverse_speed','max_altitude_error','max_tilt_deg','final_speed','solve_p95_ms')}
        row['handover_to_stop_s']=row.pop('first_stop_s')
        row['brake_to_stop_s']=case['first_stop_s']-(float(brake['t'])-6) if brake and case['first_stop_s'] is not None else None
        row['brake_forward_travel_m']=max(float(r['x'])for r in active if float(r['t'])>=float(brake['t']))-float(brake['x']) if brake else None
        row['cbf_model_set_exit']='cbf_outside_set'in case['brake_reasons']
        row['protocol_valid']=not any(r in ('nonmonotonic_frame','invalid_raw_frame','ranger_timeout')for r in case['brake_reasons'])
        bench.append(row)
    for name,rr in [('mission_evaluation_summary.csv',aggregate),('cpu_pid_summary.csv',bench)]:
        with (a.output/name).open('w') as f:
            w=csv.DictWriter(f,fieldnames=list(rr[0]));w.writeheader();w.writerows(rr)
    report=dict(matlab_rollouts=len(rows),matlab_aggregate=aggregate,cpu_pid_cases=len(cases),
        cpu_collisions=sum(r['collision']for r in cases),cpu_errors=sum(bool(r['error'])for r in cases),
        cpu_protocol_valid=all(r['protocol_valid']for r in bench),
        cpu_cbf_model_set_exit_count=sum(r['cbf_model_set_exit']for r in bench),
        prefix_comparisons=json.loads((cpu/'comparisons.json').read_text()),
        hardware_cbf_flight_ready=False,
        reason='Model-set exits require Backup; raw real Ranger status/sample age unverified; no new PhysX/EKF validation.')
    (a.output/'analysis.json').write_text(json.dumps(report,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    labels=['Legacy','Motion guard','Scalar CBF','Vector CBF']
    fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
    for ax,scenario in zip(axes,['multi','late_drift']):
        vals=[r[scenario+'_mean_duration_s']for r in aggregate[1:]]
        ax.bar(labels,vals,color=['#607d8b','#35967c','#4386c6','#b06ab6'])
        ax.set(ylabel='Mean duration (s)',title=scenario+' — 3 evaluation seeds');ax.tick_params(axis='x',rotation=20)
        for i,v in enumerate(vals):ax.text(i,v,f'{v:.2f}',ha='center',va='bottom')
    fig.suptitle('MATLAB first-order plant: same common checks, bounded plan pause')
    fig.savefig(a.output/'D_mission_times.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(11,7),layout='constrained')
    for col,speed in enumerate([.1,.5]):
        for method,label in zip(['supervisor','cbf_scalar','cbf_vector'],['Override','Scalar CBF','Vector CBF']):
            trace=read(cpu/f'nominal_v{speed}_{method}'/'trace.csv');trace=[r for r in trace if float(r['t'])>=6]
            t=np.array([float(r['t'])-6 for r in trace])
            axes[0,col].plot(t,[float(r['vx'])for r in trace],label=label,lw=1.3)
            axes[1,col].plot(t,[float(r['gap'])for r in trace],label=label,lw=1.3)
        axes[0,col].set(title=f'Initial cruise {speed} m/s',ylabel='Forward velocity (m/s)',xlim=(0,4))
        axes[1,col].set(ylabel='Body-to-wall gap (m)',xlabel='Time from wall observation/handover (s)',xlim=(0,4))
        for ax in axes[:,col]:ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=8)
    fig.suptitle('Unmodified firmware PID + CPU rigid body; all CBF cases needed Backup; NOT Isaac')
    fig.savefig(a.output/'CPU_PID_braking.png',dpi=170);plt.close(fig)
    # Include unfiltered original formal tables and CPU per-case metrics.
    (a.output/'all_mission_results_D.csv').write_bytes((d/'results.csv').read_bytes())
    (a.output/'all_cpu_pid_results_B.json').write_bytes((cpu/'results.json').read_bytes())
    manifest={str(f):hashlib.sha256(f.read_bytes()).hexdigest()for f in sorted(d.rglob('*'))if f.is_file()}
    for f in sorted(cpu.rglob('*')):
        if f.is_file():manifest[str(f)]=hashlib.sha256(f.read_bytes()).hexdigest()
    (a.output/'experiment_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
