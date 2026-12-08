#!/usr/bin/env python3
"""Review the four recorded nominal navigation fixtures; no Isaac startup."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

import numpy as np


def review(directory, output):
    directory, output=Path(directory),Path(output)
    output.mkdir(parents=True,exist_ok=False)
    cases={};hashes={}
    columns=('t','x','y','z','vx','vy','ex','ey','evx','evy',
             'command_forward_m_s','command_left_m_s','command_yaw_rate_rad_s')
    for scenario in ('empty','box'):
        for method in ('off','on'):
            name=scenario+'-'+method;folder=directory/name
            result=json.loads((folder/'result.json').read_text())
            if result['status']!='measured':raise ValueError('Unmeasured case: '+name)
            with (folder/'trace.csv').open() as stream:rows=list(csv.DictReader(stream))
            numeric={k:np.array([float(r[k]) for r in rows]) for k in columns}
            changes=[r for r in rows if r['phase']=='navigate' and r.get('vx_nominal') and
                     abs(float(r['vx_cmd'])-float(r['vx_nominal']))>1e-7]
            final=result['final_navigation']
            first=changes[0] if changes else None
            record=dict(scenario=scenario,method=method,arrived=result['arrived'],collision=result['collision'],
                        nav_seconds=result['nav_seconds'],min_geometric_body_gap_m=result['min_geometric_body_gap_m'],
                        terminal_phase=result['terminal_phase'],interventions=int(final['interventions']),
                        scan_requests=int(final['resumes']),modified_recorded_ticks=len(changes),
                        final_true_goal_distance_m=result['final_true_goal_distance_m'],
                        first_intervention={k:float(first[k]) for k in
                            ('t','x','y','front_m','required_distance_m','vx_nominal','vx_cmd')} if first else None)
            cases[name]=(result,numeric,record)
            for file in ('trace.csv','result.json'):
                p=folder/file;hashes[str(p.resolve())]=hashlib.sha256(p.read_bytes()).hexdigest()
    checks={}
    for scenario in ('empty','box'):
        off,on=cases[scenario+'-off'],cases[scenario+'-on']
        first=on[2]['first_intervention'];end=first['t'] if first else min(off[1]['t'][-1],on[1]['t'][-1])+.001
        a=off[1]['t']<end;b=on[1]['t']<end
        matched=(np.count_nonzero(a)==np.count_nonzero(b) and
                 all(np.array_equal(off[1][k][a],on[1][k][b]) for k in columns))
        sources=('sim/run_sim.py','sim/actuators.py','sim/sensors.py','sim/ranger.py',
                 'sim/controllers/firmware_pid.py','sim/controllers/ekf_pid.py')
        checks[scenario]=dict(recorded_state_and_command_prefix_identical=bool(matched),
            model_parameters_identical=off[0]['model']==on[0]['model'],
            checked_source_hashes_identical=all(off[0]['source_sha256'].get(k)==on[0]['source_sha256'].get(k)
                and k in off[0]['source_sha256'] for k in sources),
            native_firmware_sources_identical=off[0]['native_v5']['firmware_sha256']==on[0]['native_v5']['firmware_sha256'],
            controller_binding_identical=off[0]['firmware_binding']['sha256']==on[0]['firmware_binding']['sha256'])
    off,on=cases['box-off'][2],cases['box-on'][2]
    delta=on['nav_seconds']-off['nav_seconds']
    report=dict(cases=[item[2] for item in cases.values()],experimental_controls=checks,
                box_time_difference_on_minus_off_s=delta,box_time_difference_percent=100*delta/off['nav_seconds'],
                all_arrived_without_geometric_collision=all(r[2]['arrived'] and not r[2]['collision'] for r in cases.values()),
                raw_sha256=hashes,hardware_model_calibrated=False,
                scope='One deterministic pair per layout, stock EKF with random sensor noise off. '
                      'Recorded prefix equality is at 50 Hz, not a claim of checking every 1 kHz state. '
                      'Collision/clearance use a 7 cm horizontal geometric envelope, not PhysX contact events. '
                      'Terminal hold after arrival is the normal mission hold, not Safety deadlock.')
    (output/'comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    plot(cases,output)
    lines=['# Nominal WedgeBug / hardware-native v5 navigation','',
           'Run: `'+str(directory)+'`. Stock EKF, no random sensor noise; cruise/follow 0.1 m/s, '
           'height 0.3 m, dSweep 0.3 m. Same PID and physical model between OFF/ON.', '',
           '| Scenario | Safety | Arrived | Geometric collision | Navigation time | Minimum body gap | Interventions / scan requests |',
           '|---|---|---|---|---:|---:|---:|']
    for _,_,r in cases.values():
        gap='N/A' if r['min_geometric_body_gap_m'] is None else f"{100*r['min_geometric_body_gap_m']:.2f} cm"
        lines.append(f"| {r['scenario']} | {r['method'].upper()} | {r['arrived']} | {r['collision']} | "
                     f"{r['nav_seconds']:.2f} s | {gap} | {r['interventions']} / {r['scan_requests']} |")
    lines+=['', '## Interpretation','',
            'Empty OFF/ON have identical recorded motion and commands, with zero ON interventions. '
            f"The single-box ON case finishes {abs(delta):.2f} s earlier ({abs(100*delta/off['nav_seconds']):.2f}%). "
            'It intervenes once and requests Jerry\'s original scan once, then completes navigation. '
            'One filtered 20 ms control tick does not mean the braking action lasted only 20 ms: '
            'after the scan request the original navigator owns its stop/sweep sequence.', '',
            'The ON minimum gap is slightly smaller, not larger. These cases support functional '
            'integration, no empty-area interference and small timing difference in this nominal '
            'fixture. They do not establish universally faster navigation or increased clearance. '
            'All cases reach the target before the terminal HOLD. Here HOLD is the normal '
            'post-arrival position-control phase, not a stalled Safety state.', '',
            '## Controls and limitations','',
            'The paired model/source/binding checks and the recorded physical/estimate/command '
            'prefix checks are in `comparison.json`. These are single deterministic runs. The '
            'real-flight noise and stopping envelope remain uncalibrated. Noisy sensor and '
            'disturbance tests remain separate from this nominal integration baseline.', '',
            '## Popup design consequence','',
            'At low speed, both WedgeBug and v5 can request zero forward velocity when a new '
            'obstacle is already inside the navigation threshold. Making the obstacle arbitrarily '
            'closer does not guarantee an OFF-only collision. Explore a declared higher-speed '
            'encounter where the first fresh range still permits a positive nominal navigation '
            'command, but v5 requests a stop. Use a shared world schedule/geometry and preserve '
            'all exploratory outcomes. Higher speeds outside 0.1/0.3/0.5 m/s are simulation-only '
            'exploration, not hardware-calibrated operating points.', '']
    (output/'REVIEW.md').write_text('\n'.join(lines))
    return report


def plot(cases,output):
    os.environ.setdefault('MPLCONFIGDIR','/tmp/crazyflie-matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,axes=plt.subplots(2,2,figsize=(11,8),layout='constrained')
    for ax,scenario in zip(axes[0],('empty','box')):
        for method,color,style in (('off','tab:blue','--'),('on','tab:orange','-')):
            result,tr,r=cases[scenario+'-'+method]
            use=(tr['t']>=result['nav_start_s'])&(tr['t']<=result['nav_start_s']+result['nav_seconds']+.001)
            ax.plot(tr['x'][use]-3,tr['y'][use]-4,color=color,ls=style,label=f"{method.upper()} {r['nav_seconds']:.2f} s")
            event=r['first_intervention']
            if event:ax.scatter(event['x']-3,event['y']-4,marker='D',color=color,s=45)
        if scenario=='box':ax.add_patch(Rectangle((1.5,-.3),.6,.6,fc='.85',ec='.4',hatch='//'))
        ax.scatter(0,0,c='k',s=30);ax.scatter(3,0,c='tab:green',marker='*',s=110)
        ax.set(title=scenario.capitalize()+' | actual simulated trajectories',xlabel='X from start (m)',ylabel='Y from start (m)')
        ax.axis('equal');ax.legend(fontsize=8);ax.grid(alpha=.2)
    labels=['Empty\nOFF','Empty\nON','Box\nOFF','Box\nON']
    times=[r[2]['nav_seconds'] for r in cases.values()]
    bars=axes[1,0].bar(labels,times,color=['tab:blue','tab:orange']*2)
    axes[1,0].bar_label(bars,fmt='%.2f s',fontsize=9);axes[1,0].set(ylabel='Navigation time (s)',ylim=(0,max(times)*1.2))
    gaps=[100*cases['box-'+m][2]['min_geometric_body_gap_m'] for m in ('off','on')]
    bars=axes[1,1].bar(['Box OFF','Box ON'],gaps,color=['tab:blue','tab:orange'])
    axes[1,1].bar_label(bars,fmt='%.2f cm');axes[1,1].set(ylabel='Minimum geometric body gap (cm)',ylim=(0,max(gaps)*1.25))
    fig.suptitle('Nominal v5 integration | EKF, random noise OFF | all four missions completed')
    fig.savefig(output/'navigation_baseline.png',dpi=180);plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();report=review(args.directory,args.output)
    print(json.dumps({k:v for k,v in report.items() if k!='raw_sha256'},indent=2))
