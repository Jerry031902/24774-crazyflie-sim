#!/usr/bin/env python3
"""Read recorded native-flight attempts, including failures. No radio imports."""
import argparse
import csv
import hashlib
import json
import statistics
from pathlib import Path

EXPLORATORY = '20261129T211806Z_wedgebug_native_on_r1'
PROFILE = {'wbnav.vCruise': .1, 'wbnav.vFollow': .1, 'wbnav.dSweep': .3,
           'wedgebug.height': .3, 'wedgebug.zMax': .45}


def read_csv(path):
    if not path.exists():
        return []
    with path.open() as f:
        return list(csv.DictReader(f))


def outcome(meta, console, safety):
    """Expected stale landing is distinct from completion and unrelated aborts."""
    note=json.loads(meta.get('note', '{}'))
    stale=any(int(r.get('wbsafety.reason', -1))==3 and
              float(r.get('wbsafety.age', 0))>.35 and
              int(r.get('wbsafety.freeze', 0))==1 for r in safety)
    if (note.get('freeze') and meta.get('result', {}).get('reason')==17
            and stale and 'Safety Ranger data stale; landing' in console):
        return 'expected_stale_landing'
    if meta.get('status')=='completed' and meta.get('result',{}).get('reason')==1:
        return 'mission_completed'
    if meta.get('result',{}).get('reason')==10:
        return 'boundary_landing'
    return 'incomplete_or_error'


def cohort(name, note):
    if note.get('native_safety_version')!=5:
        return 'historical'
    if name==EXPLORATORY:
        return 'exploratory_v5'
    if note.get('freeze'):
        return 'freeze_v5'
    if note.get('fan_note'):
        return 'fan_v5'
    return 'clean_v5'


def campaign_source_hashes(evidence):
    """The launcher's firmware/src files, as recorded by the archived build."""
    path = evidence / 'local_build_manifest.json'
    if not path.is_file():
        return None
    hashes = json.loads(path.read_text())['source_sha256']
    return {name: digest for name, digest in hashes.items()
            if Path(name).parent == Path('real/jerry_native_pair/firmware/src')} or None


def collect(root, evidence):
    archived = campaign_source_hashes(evidence)
    rows=[]
    for p in sorted((evidence/'history_meta').glob('*.json')):
        name=p.stem;raw=evidence/'raw'/name
        meta=json.loads(p.read_text());note=json.loads(meta.get('note','{}'))
        safety=read_csv(raw/'safety.csv')
        console=(raw/'console.txt').read_text() if (raw/'console.txt').exists() else ''
        events=meta.get('events',[])
        nav=next((e['host_s'] for e in events if e['event']=='NAVIGATE'),None)
        arrive=next((e['host_s'] for e in events if e['event']=='ARRIVE'),None)
        land=next((e['host_s'] for e in events if e['event']=='LAND'),None)
        group=cohort(name,note)
        mismatch=[]
        if group!='historical':
            for k,v in PROFILE.items():
                if abs(float(meta['parameters_set'].get(k, float('inf')))-v)>1e-6:
                    mismatch.append(k)
        row=dict(run=name,cohort=group,mode=note.get('safety'),status=meta.get('status'),
            outcome=outcome(meta,console,safety),reason=meta.get('result',{}).get('reason'),
            error=meta.get('error'),raw_available=raw.exists(),
            navigation_seconds=arrive-nav if nav is not None and arrive is not None else None,
            nav_to_landing_host_seconds=land-nav if nav is not None and land is not None else None,
            navigation_event_seen=nav is not None,
            console_takeoff_seen='PREFLIGHT -> TAKEOFF' in console,
            max_recorded_frame_age_s=max((float(r['wbsafety.age']) for r in safety),default=None),
            safety_brakes=max((int(r['wbsafety.brakes']) for r in safety),default=None),
            scan_requests=max((int(r['wbsafety.resumes']) for r in safety),default=None),
            fan_note=note.get('fan_note',''),profile_mismatches=mismatch,
            source_matches_campaign_build=(note['source_sha256'] == archived
                if archived is not None and note.get('source_sha256') else None),
            source_matches_current=(all((root/f).exists() and
                hashlib.sha256((root/f).read_bytes()).hexdigest()==h
                for f,h in note.get('source_sha256',{}).items())
                if note.get('source_sha256') else None),
            raw_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in raw.iterdir() if p.is_file()} if raw.exists() else {})
        rows.append(row)
    groups={}
    for group in ('clean_v5','fan_v5','freeze_v5','exploratory_v5'):
        g={}
        for mode in ('off','on'):
            selected=[r for r in rows if r['cohort']==group and r['mode']==mode]
            if not selected:continue
            complete=[r for r in selected if r['outcome']=='mission_completed']
            g[mode]=dict(attempts=len(selected),completed=len(complete),
                expected_stale_landings=sum(r['outcome']=='expected_stale_landing' for r in selected),
                other_incomplete=sum(r['outcome'] not in ('mission_completed','expected_stale_landing') for r in selected),
                completed_navigation_mean_s=statistics.mean(r['navigation_seconds'] for r in complete) if complete else None)
        if 'off' in g and 'on' in g and g['off']['completed'] and g['on']['completed']:
            g['completed_mean_time_change_percent']=100*(g['on']['completed_navigation_mean_s']/g['off']['completed_navigation_mean_s']-1)
        groups[group]=g
    return dict(time_basis='Host NAVIGATE to ARRIVE events, seconds; failed attempts retained separately.',
        selection='All recorded v5 attempts; first v5 ON is separately labeled exploratory, not selected by performance.',
        rows=rows,groups=groups)


def write_report(data, output):
    output.mkdir(parents=True,exist_ok=True)
    (output/'campaign.json').write_text(json.dumps(data,indent=2)+'\n')
    lines=['# Native v5 recorded test inventory','',
        'All available attempts are retained. Times use host NAVIGATE→ARRIVE events. '
        'Completion does not independently establish no contact. See ../reported_observations/ for prior operator reports.','',
        '| Cohort | Mode | Attempts | Completed | Expected stale landings | Other incomplete | Completed mean (s) |',
        '|---|---|---:|---:|---:|---:|---:|']
    for group,g in data['groups'].items():
        for mode in ('off','on'):
            if mode not in g:continue
            s=g[mode];mean=s['completed_navigation_mean_s']
            lines.append(f"| {group} | {mode} | {s['attempts']} | {s['completed']} | {s['expected_stale_landings']} | {s['other_incomplete']} | {mean:.3f} |" if mean is not None else
                         f"| {group} | {mode} | {s['attempts']} | {s['completed']} | {s['expected_stale_landings']} | {s['other_incomplete']} | — |")
    lines+=['','| Run (UTC) | Cohort | Outcome | Nav time (s) |','|---|---|---|---:|']
    for r in data['rows']:
        t=r['navigation_seconds'];lines.append(f"| {r['run']} | {r['cohort']} | {r['outcome']} | {t:.3f} |" if t is not None else f"| {r['run']} | {r['cohort']} | {r['outcome']} | — |")
    lines+=['','## Interpretation','',
        '- Clean: three completed runs per mode, plus one ON startup-acknowledgement error. The console of that error mentions TAKEOFF; do not call it a confirmed ground-only failure.',
        '- Fan: two completed runs per mode plus one ON boundary landing during SETTLE, before navigation. OFF collision / ON success contrast was not observed.',
        '- Freeze: three reason17 landings with stale reason3 and recorded age≈0.36s; expected protective behavior, not mission completion.',
        '- Fan setting is qualitative (rear_low_fixed), not measured airspeed or a certified disturbance bound.',
        '- Historical firmware versions and the exploratory first v5 ON are separate from the three-round clean comparison.','']
    (output/'CAMPAIGN_RESULTS.md').write_text('\n'.join(lines))


def plot(data,evidence,output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(13,8.5),layout='constrained')
    for ax,group,title in [(axes[0,0],'clean_v5','Clean: 3 completed / mode + 1 ON startup error'),
                          (axes[0,1],'fan_v5','Fan: 2 completed / mode + 1 ON pre-nav landing')]:
        for i,mode in enumerate(('off','on')):
            rows=[r for r in data['rows'] if r['cohort']==group and r['mode']==mode and r['outcome']=='mission_completed']
            x=[j+1+(i-.5)*.34 for j in range(len(rows))]
            bars=ax.bar(x,[r['navigation_seconds'] for r in rows],width=.33,label=mode.upper())
            ax.bar_label(bars,fmt='%.1f',fontsize=8)
        ax.set(title=title,xlabel='Repetition label',ylabel='Navigation time (s)',ylim=(0,115))
        ax.set_xticks(range(1,4) if group=='clean_v5' else range(1,3))
        ax.legend();ax.grid(axis='y',alpha=.2)
    freeze=[r for r in data['rows'] if r['cohort']=='freeze_v5']
    ax=axes[1,0];bars=ax.bar(range(1,len(freeze)+1),[r['max_recorded_frame_age_s'] for r in freeze])
    ax.bar_label(bars,fmt='%.2f s');ax.axhline(.35,color='red',ls='--',label='Age trigger .35 s')
    ax.set(title='Freeze: 3 expected stale-data landings (reason17)',xlabel='Repetition',ylabel='Recorded frame age at fault (s)',ylim=(0,.45));ax.set_xticks(range(1,len(freeze)+1));ax.legend()
    ax=axes[1,1]
    for r in data['rows']:
        if r['cohort']!='clean_v5' or r['outcome']!='mission_completed':continue
        state=[s for s in read_csv(evidence/'raw'/r['run']/'wb_state.csv') if s['wedgebug.state']=='4']
        ax.plot([float(s['wedgebug.x']) for s in state],[float(s['wedgebug.y']) for s in state],
                color='tab:blue' if r['mode']=='off' else 'tab:orange',alpha=.65,lw=1)
    ax.plot([],[],color='tab:blue',label='OFF');ax.plot([],[],color='tab:orange',label='ON')
    ax.plot(0,0,'ks',ms=4);ax.plot(3,0,'k*',ms=8)
    ax.set(title='Clean completed trajectories: onboard estimates',xlabel='Estimated X (m)',ylabel='Estimated Y (m)');ax.legend();ax.grid(alpha=.2)
    fig.suptitle('Native Safety v5 | 29 Nov 2026 | Completed results and incomplete attempts reported separately')
    fig.supxlabel('Fan speed unmeasured. Positions are EKF estimates; neither contacts nor true clearance are inferred from trajectories.',fontsize=9)
    fig.savefig(output/'campaign.png',dpi=170);plt.close(fig)


def main():
    root=Path(__file__).resolve().parents[2]
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--evidence',type=Path,default=Path(__file__).resolve().parent/'evidence/2026-11-29')
    p.add_argument('--output',type=Path)
    args=p.parse_args();output=args.output or args.evidence/'campaign'
    data=collect(root,args.evidence);write_report(data,output);plot(data,args.evidence,output)
    print(json.dumps(dict(records=len(data['rows']),groups=data['groups'],output=str(output)),indent=2))


if __name__=='__main__':main()
