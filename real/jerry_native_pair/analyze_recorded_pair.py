#!/usr/bin/env python3
"""Analyze curated OFF/v5 ON evidence without importing a radio library."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def summarize(path):
    meta = json.loads((path/'meta.json').read_text())
    note = json.loads(meta['note'])
    events = meta['events']
    nav = next(e['host_s'] for e in events if e['event']=='NAVIGATE')
    arrival = next((e['host_s'] for e in events if e['event']=='ARRIVE'), None)
    safety=read(path/'safety.csv')
    state=read(path/'wb_state.csv')
    start=next(float(r['timestamp_ms']) for r in state if r['wedgebug.state']=='4')
    arrival_stamp=next((float(r['timestamp_ms']) for r in state if r['wedgebug.state']=='5'),None)
    nav_safety=[r for r in safety if float(r['timestamp_ms'])>=start and
                (arrival_stamp is None or float(r['timestamp_ms'])<=arrival_stamp)]
    result=meta.get('result',{})
    return dict(run=path.name,status=meta['status'],mode=note['safety'],
        version_note=note.get('native_safety_version','initial build; not explicitly logged'),
        navigation_seconds_host_events=arrival-nav if arrival is not None else None,
        navigation_seconds_aircraft_logs=(arrival_stamp-start)/1000 if arrival_stamp else None,
        reason=result.get('reason'),reached=result.get('reached'),
        safety_brakes=max(int(r['wbsafety.brakes']) for r in safety),
        scan_requests=max(int(r['wbsafety.resumes']) for r in safety),
        max_recorded_frame_age_navigation_s=max(float(r['wbsafety.age']) for r in nav_safety),
        contact_status='not established by these logs; external observation required',
        source_sha256_note=note.get('source_sha256',{}),
        raw_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in path.iterdir() if p.is_file()})


def main():
    if __package__:
        from .analyze_campaign import campaign_source_hashes
    else:
        from analyze_campaign import campaign_source_hashes
    root=Path(__file__).resolve().parent
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--evidence',type=Path,default=root/'evidence/2026-11-29')
    p.add_argument('--output',type=Path,default=root/'analysis_output')
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    off=args.evidence/'raw/20261129T201759Z_wedgebug_native_off_r1'
    on=args.evidence/'raw/20261129T211806Z_wedgebug_native_on_r1'
    summaries=[summarize(x) for x in (off,on)]
    archived = campaign_source_hashes(args.evidence)
    for run in summaries:
        hashes = run['source_sha256_note']
        run['source_matches_campaign_build'] = hashes == archived if archived is not None and hashes else None
    delta=100*(summaries[1]['navigation_seconds_host_events']/
               summaries[0]['navigation_seconds_host_events']-1)
    summary=dict(runs=summaries,time_change_percent=delta,
        preliminary_time_within_10_percent=abs(delta)<=10,
        limitations=['One OFF from initial firmware and one ON from v5; not same-build repetitions.',
          'Completion does not establish contact-free flight or ground-truth clearance.',
          'No wind or frozen-input hardware success is established by this pair.'])
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    for d,label in [(off,'OFF: initial build'),(on,'ON: v5')]:
        state=read(d/'wb_state.csv');nav=[r for r in state if r['wedgebug.state']=='4']
        start=float(nav[0]['timestamp_ms']);end=float(nav[-1]['timestamp_ms'])
        x=[float(r['wedgebug.x']) for r in nav];y=[float(r['wedgebug.y']) for r in nav]
        line,=axes[0,0].plot(x,y,label=label,lw=1.4)
        axes[0,0].plot(x[-1],y[-1],'o',color=line.get_color(),ms=4)
        e=[r for r in read(d/'estimate.csv') if start<=float(r['timestamp_ms'])<=end]
        axes[1,0].plot([(float(r['timestamp_ms'])-start)/1000 for r in e],
            [np.hypot(float(r['stateEstimate.vx']),float(r['stateEstimate.vy'])) for r in e],
            label=label,lw=.9)
        if d==on:
            s=[r for r in read(d/'safety.csv') if start<=float(r['timestamp_ms'])<=end]
            t=[(float(r['timestamp_ms'])-start)/1000 for r in s]
            for field,legend in [('front','Finite front reading'),('stopDist','Rule stop distance')]:
                v=np.array([float(r['wbsafety.'+field]) for r in s]);v[~np.isfinite(v)]=np.nan
                axes[0,1].plot(t,v,label=legend,lw=1)
            event=next(r for r in s if int(r['wbsafety.brakes'])>0)
            et=(float(event['timestamp_ms'])-start)/1000
            axes[0,1].axvline(et,color='red',ls=':',label=f'First logged intervention {et:.2f}s')
    axes[0,0].plot(0,0,'ks',ms=4,label='Start');axes[0,0].plot(3,0,'k*',ms=10,label='Goal')
    axes[0,0].set(xlabel='Estimated mission X (m)',ylabel='Estimated mission Y (m)',title='Onboard estimated trajectories')
    axes[0,0].set_aspect('equal',adjustable='datalim')
    axes[0,1].set(xlabel='Time since NAVIGATE (s)',ylabel='Sensor distance (m)',ylim=(0,2),title='v5 ON: front reading and speed-dependent stop rule')
    axes[1,0].set(xlabel='Time since NAVIGATE (s)',ylabel='Estimated horizontal speed (m/s)',title='Onboard EKF speed; cruise command = 0.1m/s')
    times=[r['navigation_seconds_host_events'] for r in summaries]
    bars=axes[1,1].bar(['OFF: initial','ON: v5'],times,color=['tab:blue','tab:orange'])
    axes[1,1].bar_label(bars,fmt='%.2f s');axes[1,1].set(ylim=(0,max(times)*1.2),ylabel='Navigation time (s)',title=f'Both reported done; time change {delta:+.1f}%')
    for ax in (axes[0,0],axes[0,1],axes[1,0]):ax.legend(fontsize=8)
    for ax in axes.flat:ax.grid(alpha=.2)
    fig.suptitle('Real single-box flights | 29 Nov 2026 | Preliminary OFF / native v5 ON comparison')
    fig.supxlabel('Different firmware builds, one trial each; box placement unverified. Positions are estimates; contacts are not inferred.',fontsize=9)
    fig.savefig(args.output/'off_v5_on.png',dpi=180);plt.close(fig)
    print(json.dumps(dict(output=str(args.output),time_change_percent=delta,
                         off_seconds=times[0],on_seconds=times[1]),indent=2))


if __name__=='__main__':
    main()
