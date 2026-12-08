#!/usr/bin/env python3
"""Review collision avoidance separately from navigation progress in a saved pair."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

import numpy as np


def review(directory,output):
    directory,output=Path(directory),Path(output);output.mkdir(parents=True,exist_ok=False)
    comparison=json.loads((directory/'comparison.json').read_text())
    cases={};hashes={}
    for mode in ('off','on'):
        d=directory/mode;r=json.loads((d/'result.json').read_text())
        with (d/'trace.csv').open() as stream:rows=list(csv.DictReader(stream))
        cases[mode]=(r,rows)
        for name in ('result.json','trace.csv','popup_plan.json'):
            p=d/name
            if p.exists():hashes[str(p.resolve())]=hashlib.sha256(p.read_bytes()).hexdigest()
    off,orows=cases['off'];on,nrows=cases['on'];appearance=off['popup']['appearance_requested_world_s']
    first_change=next(r for r in nrows if r.get('vx_nominal') and
                      abs(float(r['vx_cmd'])-float(r['vx_nominal']))>1e-7)
    first_off_zero=next(r for r in orows if float(r['t'])>=appearance and r.get('vx_cmd') and
                        abs(float(r['vx_cmd']))<1e-7)
    scan_index=next(i for i,r in enumerate(nrows) if r.get('sweeps') and float(r['sweeps'])>=1)
    sr=nrows[scan_index];tail=nrows[scan_index:]
    positions=np.array([[float(r['ex']),float(r['ey'])] for r in tail])
    distance=np.linalg.norm(positions-positions[0],axis=1)
    travel=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(positions,axis=0),axis=1))]
    final=nrows[-1]
    reconstruction=dict(first_scan_completed_world_s=float(sr['t']),
        first_scan_estimated_xy=positions[0].tolist(),final_estimated_xy=positions[-1].tolist(),
        distance_to_first_scan_m=float(distance[-1]),estimated_travel_since_scan_m=float(travel[-1]),
        final_estimated_speed_m_s=float(np.hypot(float(final['evx']),float(final['evy']))),
        original_repeat_scan_radius_m=.3,original_min_travel_m=1.,
        repeated_scan_predicate_matches=bool(distance[-1]<.3 and travel[-1]>1.),
        evidence='Reconstructed from 50 Hz estimates and unchanged C sweep STOP rule; original run did not log internal scan history.')
    report=dict(original_comparison=comparison,first_front_packet=off['first_box_front_packet'],
        appearance_world_s=appearance,first_on_override_world_s=float(first_change['t']),
        first_on_override_nominal_m_s=float(first_change['vx_nominal']),first_off_zero_world_s=float(first_off_zero['t']),
        earlier_zero_reference_s=float(first_off_zero['t'])-float(first_change['t']),
        off_overlap_world_s=off['popup']['nav_start_world_s']+off['nav_seconds'],
        unreachable_reconstruction=reconstruction,original_sha256=hashes,
        scope='Matched exploratory Isaac pair. Envelope overlap is not physical contact evidence. '
              'ON collision avoidance succeeded, mission recovery did not. Source/trace reconstruction is '
              'distinguished from internal navigator state that was not recorded.')
    (output/'review.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    plot(cases,appearance,reconstruction,tail,distance,travel,output)
    lines=['# Isaac popup: collision avoidance observed, navigation recovery failed','',
        'Run: `'+str(directory)+'`. Shared 0.8 m/s / 0.29 m body-envelope-gap exposure, '
        'stock EKF, no random noise. All experimental-control checks passed, including '
        'identical complete 1 kHz state/motor prefix before appearance.','',
        '| Outcome | OFF | ON |','|---|---|---|',
        f"| 7 cm envelope overlap | {off['collision']} | {on['collision']} |",
        f"| Minimum geometric gap | {1000*off['min_geometric_body_gap_m']:.3f} mm | {1000*on['min_geometric_body_gap_m']:.3f} mm |",
        '| Goal arrival | No | No |','| Termination | Envelope overlap | Navigator unreachable |','',
        '## What caused the initial difference','',
        f"The box was enabled at {appearance:.3f} s. Its first front measurement was sampled at "
        f"{off['first_box_front_packet']['sample_time_s']:.3f} s and delivered at "
        f"{off['first_box_front_packet']['delivery_time_s']:.3f} s, with range 342 mm. "
        f"WedgeBug still requested {float(first_change['vx_nominal']):.3f} m/s. v5 replaced that request "
        f"with zero at {float(first_change['t']):.3f} s and requested the original scan. OFF first "
        f"requested zero at {float(first_off_zero['t']):.3f} s, approximately "
        f"{report['earlier_zero_reference_s']:.3f} s later. These are zero-reference event times, not instantaneous physical stopping.", '',
        'The ON minimum gap is only 7.68 mm, so this is a narrow boundary case, not robust clearance. '
        'OFF crosses the 7 cm scoring envelope by about 0.011 mm before the run stops. This does '
        'not prove a PhysX mesh/rotor contact occurred; a video must label the envelope criterion.', '',
        '## Why ON did not finish','',
        'The first scan completed, then the vehicle moved about 0.9 m away from the target instead '
        'of getting around the box. It reapproached and incurred two more v5 interventions. '
        'At termination it was close to the original completed-scan position.', '',
        f"The trace reconstructs a return distance of {100*distance[-1]:.2f} cm and estimated travel "
        f"since that scan of {travel[-1]:.3f} m. The unchanged `sweep()` STOP rule gives up when "
        'it returns within `2*loopTol = 0.30 m` after more than `loopMinTravel = 1 m`. '
        'These inequalities match. Only one scan completed, so maxSweeps=12 is not the explanation. '
        'The recorded route stays to one side of the goal, inconsistent with a large winding around it.', '',
        'This is a source/trajectory reconstruction, not an internal give-up reason recorded in the '
        'original trace. The next diagnostic adds read-only internal history, scan subgoal/edges, '
        'yaw, all raw ranges and hit identities to verify the earliest route decision. Hit identities '
        'are diagnostic only; the real controller still receives ranges, not object labels.', '',
        'Data age was 0.04 s at termination, below the 0.35 s stale threshold. Final Safety state was '
        'inactive, and the navigator explicitly reported one unreachable target. This is not a '
        'stale-data landing or a terminal Safety HOLD.', '',
        '## Decision and next step','',
        'Preserve this pair as **collision-envelope protection without task completion**. Do not label '
        'it a complete mission success or replace it with the CPU result that arrived. Keep the OFF '
        'baseline and all original thresholds. Diagnose scan/subgoal/follow handoff before changing '
        'recovery behavior; reducing the repeat-scan threshold just enough to pass would not establish '
        'a sound recovery strategy.', '',
        'One ON-only observational replay is prepared. It reuses the original OFF world schedule; '
        'there is no new control policy or PID change:', '',
        '```bash','sudo docker exec cf_sim_dev bash /workspace/sim/hardware_alignment/run_popup_diagnostic_isaac.sh','```','',
        'This replay is for diagnosis, not a new OFF/ON effectiveness pair. The original failed '
        'pair and source hashes remain intact. High-speed results remain simulation-only and '
        'outside the real braking campaign.', '']
    (output/'REVIEW.md').write_text('\n'.join(lines))
    return report


def plot(cases,appearance,reconstruction,tail,distance,travel,output):
    os.environ.setdefault('MPLCONFIGDIR','/tmp/crazyflie-matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    face=cases['off'][0]['popup']['box_near_face_x_m']
    axes[0,0].add_patch(Rectangle((0,-.3),.6,.6,fc='.85',ec='.4',hatch='//'))
    for mode,color in (('off','tab:blue'),('on','tab:orange')):
        result,rows=cases[mode];rr=[r for r in rows if float(r['t'])>=appearance]
        t=np.array([float(r['t'])-appearance for r in rr]);use=t<=1.
        x=np.array([float(r['x'])-face for r in rr]);y=np.array([float(r['y'])-4 for r in rr])
        axes[0,0].plot(x,y,color=color,label=mode.upper());axes[0,0].scatter(x[-1],y[-1],color=color,marker='x')
        axes[0,1].plot(t[use],[float(r['command_forward_m_s']) for r in rr if float(r['t'])-appearance<=1.],color=color,label=mode.upper())
        axes[1,0].plot(t[use],[100*float(r['body_gap_m']) for r in rr if float(r['t'])-appearance<=1.],color=color,label=mode.upper())
    axes[0,0].set(xlabel='X from box near face (m)',ylabel='Y from box center (m)',title='ON retreats, then returns near its scan point')
    axes[0,0].axis('equal');axes[0,0].legend()
    axes[0,1].set(xlabel='Time since appearance (s)',ylabel='Forward velocity reference (m/s)',title='ON requests zero 100 ms earlier');axes[0,1].legend()
    axes[1,0].axhline(0,color='r',ls='--');axes[1,0].set(xlabel='Time since appearance (s)',ylabel='Geometric body gap (cm)',title='Avoidance margin: ON only 7.68 mm');axes[1,0].legend()
    tt=np.array([float(r['t']) for r in tail]);ax=axes[1,1]
    ax.plot(tt,distance,color='tab:purple',label='Distance from first scan');ax.axhline(.3,color='tab:purple',ls='--',label='0.30 m repeat radius')
    ax.set(xlabel='World simulation time (s)',ylabel='Return distance (m)',title='Unreachable heuristic matches the recorded path')
    other=ax.twinx();other.plot(tt,travel,color='tab:green',label='Travel since first scan');other.axhline(1.,color='tab:green',ls=':')
    other.set_ylabel('Travel since first scan (m)');ax.legend(fontsize=7,loc='upper left')
    for ax in axes.flat:ax.grid(alpha=.2)
    fig.suptitle('Isaac popup | OFF envelope overlap / ON no overlap, but navigation incomplete')
    fig.savefig(output/'popup_outcome.png',dpi=180);plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('directory',type=Path)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    r=review(args.directory,args.output);print(json.dumps(r['unreachable_reconstruction'],indent=2))
