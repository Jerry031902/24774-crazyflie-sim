#!/usr/bin/env python3
"""Compare saved Isaac braking runs with the pinned hardware reference; no fitting."""
import argparse
import csv
import json
import os
from pathlib import Path

import numpy as np


def compare(directory, reference, speeds=(.1,.3,.5)):
    directory, reference = Path(directory), Path(reference)
    ref = json.loads(reference.read_text())
    cases = []
    if not speeds or len(set(speeds)) != len(speeds) or any(s not in (.1,.3,.5) for s in speeds):
        raise ValueError('Request distinct speeds from 0.1 / 0.3 / 0.5 m/s')
    for speed in speeds:
        case = directory/f'v{speed:.1f}'
        path = case/'result.json'
        if not path.is_file():
            cases.append(dict(speed_m_s=speed, runtime_ok=False, error='Missing result.json'))
            continue
        result = json.loads(path.read_text())
        if result['status'] != 'measured' or not result.get('protocol_complete'):
            cases.append(dict(speed_m_s=speed, runtime_ok=False, error=result.get('error','Incomplete protocol')))
            continue
        real = [r for r in ref['records'] if r['speed_command_m_s'] == speed]
        row = dict(speed_m_s=speed, runtime_ok=True, feedback=result['feedback'],
                   estimator_exercised=result['feedback']=='ekf',
                   estimate_is_truth_alias=result['feedback']=='truth',
                   real_final_settled_count=sum(r['final_settling_pass'] for r in real),
                   real_trial_count=len(real), metrics={})
        for name in ('initial_forward_speed_m_s','max_forward_travel_m',
                     'max_forward_before_stop_confirmation_m','confirmed_below_3cm_s','max_reverse_speed_m_s'):
            rr = [r['metrics'][name] for r in real if r['metrics'][name] is not None]
            mean = float(np.mean(rr)) if rr else None
            truth = result['truth_metrics'][name]; estimate = result['estimate_metrics'][name]
            row['metrics'][name] = dict(real_mean=mean, real_min=min(rr) if rr else None,
                real_max=max(rr) if rr else None, simulation_truth=truth, simulation_estimate=estimate,
                estimate_minus_real_mean=estimate-mean if estimate is not None and mean is not None else None)
        cases.append(row)
    report = dict(cases=cases, requested_speeds_m_s=list(speeds), all_recordings_complete=all(r['runtime_ok'] for r in cases),
                  plant_calibrated=False, hardware_ready=False,
                  scope='Baseline discrepancy report, not an automatic pass/fail calibration certificate. '
                        'Real positions are EKF estimates; simulation truth and estimate are reported separately.')
    (directory/'comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    plot(directory, reference, ref, speeds)
    return report


def plot(directory, reference, ref, speeds=(.1,.3,.5)):
    os.environ.setdefault('MPLCONFIGDIR','/tmp/crazyflie-matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2,len(speeds),figsize=(max(5.,4*len(speeds)),6.5),layout='constrained',squeeze=False)
    for column,speed in enumerate(speeds):
        for r in ref['records']:
            if r['speed_command_m_s'] != speed:
                continue
            with (reference.parent/(r['run']+'.csv')).open() as stream:
                trace = list(csv.DictReader(stream))
            t = [float(v['t']) for v in trace]
            axes[0,column].plot(t,[float(v['forward_velocity']) for v in trace],color='.65',lw=.9)
            axes[1,column].plot(t,[float(v['travel'])*100 for v in trace],color='.65',lw=.9)
        case = directory/f'v{speed:.1f}'
        if (case/'result.json').is_file() and (case/'trace.csv').is_file():
            result = json.loads((case/'result.json').read_text())
            if result.get('brake_start_s') is not None:
                with (case/'trace.csv').open() as stream:
                    rr = list(csv.DictReader(stream))
                all_t = np.array([float(r['t'])-result['brake_start_s'] for r in rr])
                use = (all_t >= 0)&(all_t <= 4.00001)
                curves=[('Isaac truth','tab:blue','x','y','vx','vy','yaw_deg')]
                # Truth feedback has no separate estimator; don't draw an
                # identical red curve labelled as an EKF estimate.
                if result['feedback']=='ekf':
                    curves.append(('Isaac EKF feedback','tab:red','ex','ey','evx','evy','eyaw_deg'))
                for label,color,x,y,vx,vy,yaw in curves:
                    angle = np.deg2rad(np.interp(0,all_t,[float(r[yaw]) for r in rr]))
                    xx = np.array([float(r[x]) for r in rr]); yy = np.array([float(r[y]) for r in rr])
                    velocity = np.array([float(r[vx])*np.cos(angle)+float(r[vy])*np.sin(angle) for r in rr])
                    travel = (xx-np.interp(0,all_t,xx))*np.cos(angle)+(yy-np.interp(0,all_t,yy))*np.sin(angle)
                    axes[0,column].plot(all_t[use],velocity[use],label=label,color=color,ls='--' if x=='ex' else '-')
                    axes[1,column].plot(all_t[use],travel[use]*100,color=color,ls='--' if x=='ex' else '-')
        axes[0,column].set(title=f'{speed:.1f} m/s command',ylabel='Forward velocity (m/s)')
        axes[1,column].set(xlabel='Time since zero-reference event (s)',ylabel='Forward travel (cm)')
        if axes[0,column].get_legend_handles_labels()[0]:
            axes[0,column].legend(fontsize=7)
    for ax in axes.flat:
        ax.grid(alpha=.2)
    fig.suptitle('Hardware EKF recordings (gray) versus unchanged Isaac baseline' if len(speeds)>1
                 else 'Hardware EKF recordings (gray)\nversus unchanged Isaac baseline')
    fig.savefig(directory/'hardware_vs_isaac.png',dpi=180);plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--reference',type=Path,required=True)
    parser.add_argument('--speeds',type=float,nargs='+',default=[.1,.3,.5])
    args = parser.parse_args()
    report = compare(args.directory,args.reference,args.speeds)
    print(json.dumps(report,indent=2))
    if not report['all_recordings_complete']:
        raise SystemExit(1)
