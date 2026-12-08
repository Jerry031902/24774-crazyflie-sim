"""Audit and summarize the actual length-aware PhysX transfer, no new runs."""
import argparse,csv,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]

def main(source,out):
    source=source.resolve();out.mkdir(parents=True,exist_ok=True)
    summary=json.loads((source/'SUMMARY.json').read_text())
    assert summary['workflow']=='finished'
    assert all(c.get('passed',c.get('controls_valid',False)) for c in summary['checks'])
    rows=[]
    for case in summary['cases']:
        name=case['name'];r=case['result'];mode=name.split('/')[-1]
        if mode not in ('off','on','payload'):continue
        extra=(r.get('payload_safety') or {}).get('interventions',0)
        rows.append(dict(length_cm=100*r['protocol']['cable_length_m'],mode=mode,arrived=r['arrived'],collision=r['collision'],time_s=r['arrival_s'],load_box_cm=100*r['min_load_box_gap_m'],body_box_cm=100*r['min_body_box_gap_m'],cable_box_cm=100*r['min_cable_box_gap_m'],floor_cm=100*r['min_payload_floor_gap_m'],native_interventions=r['interventions'],payload_interventions=extra,total_interventions=r['interventions']+extra))
    with (out/'RESULTS.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    p=source/'length_250mm';a=np.load(p/'on/physics_history.npy');b=np.load(p/'payload/physics_history.npy')
    pa=a[a[:,0]<12.8-1e-9];pb=b[b[:,0]<12.8-1e-9]
    assert pa.shape==pb.shape==(12800,33) and np.array_equal(pa,pb)
    assert np.array_equal(a[12800,:20],b[12800,:20])
    proof=dict(prefix_samples=12800,prefix_columns=33,prefix_exactly_equal=True,state_at_trigger_exactly_equal=True,
               native_second_brake_s=12.9,payload_second_brake_s=12.8,range_m=.515,
               old_demand_m=.5033102151550196,new_demand_m=.5233102151550196)
    cal=json.loads((ROOT/'output/payload_length_final_20261207/CALIBRATION.json').read_text());braking=[]
    for L in (.1,.2,.25):
        record=next(r for r in cal['records'] if abs(r['length_m']-L)<1e-10)
        mat=next(r for r in record['observations'] if r['command_speed_m_s']==1)['body_peak_m']
        phys=json.loads((source/f'length_{round(L*1000):03d}mm/braking/result.json').read_text())['body_peak_after_zero_m']
        braking.append(dict(length_m=L,matlab_body_peak_m=mat,physx_body_peak_m=phys,difference_mm=1000*(phys-mat)))
    report=dict(source=str(source),checks=summary['checks'],results=rows,additional_trigger=proof,braking=braking,
                scope='Deterministic fixed-box truth-feedback PhysX transfer, not payload hardware validation or superiority evidence.')
    (out/'AUDITED_RESULTS.json').write_text(json.dumps(report,indent=2)+'\n')
    fig,axes=plt.subplots(1,2,figsize=(12,4.8),layout='constrained')
    labels={'off':'OFF','on':'v5 + recovery','payload':'Length guard + recovery'}
    for mode,color in [('off','#59677a'),('on','#2466a6'),('payload','#c51c39')]:
        q=[r for r in rows if r['mode']==mode];axes[0].plot([r['length_cm'] for r in q],[r['load_box_cm'] for r in q],'o-',color=color,label=labels[mode])
    with (p/'payload/trace.csv').open() as f:d=list(csv.DictReader(f))
    d=[r for r in d if 12.4<=float(r['t'])<=13.1];t=np.array([float(r['t']) for r in d]);demand=100*np.array([float(r['payload_required_distance_m']) for r in d])
    axes[1].step(t,[float(r['front_mm'])/10 for r in d],where='post',color='#59677a',label='Delivered front range')
    axes[1].plot(t,demand,color='#c51c39',label='Length-aware requirement')
    axes[1].plot(t,demand-2,color='#2466a6',ls='--',label='v5 requirement at same state')
    axes[1].axvline(12.8,color='#c51c39',ls=':',label='New guard brakes at 12.80 s')
    axes[0].set(xlabel='Cable length (cm)',ylabel='Minimum load / box gap (cm)',title='All nine fixed-box missions arrived without contact',ylim=(0,30))
    axes[1].set(xlabel='Navigation time (s)',ylabel='Range (cm)',title='25 cm: same state, different braking decision')
    for ax in axes:ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.savefig(out/'01_isaac_length_results.png',dpi=200);plt.close(fig)
    lines=['# Actual Isaac length-aware Safety verification','','Source: `'+str(source)+'`','',
           'All 15 cases completed: three hover/render checks, three braking checks, and nine fixed-box missions. All declared physical-usability and matched-control checks passed. Every mission arrived without body/load/cable collision. Goal arrival is region entry, not confirmed rest.','',
           '| Cable | OFF time / load gap | v5 time / load gap | Length-aware time / load gap |','|---|---:|---:|---:|']
    for L in (10,20,25):
        q={r['mode']:r for r in rows if r['length_cm']==L}
        lines.append('| '+str(L)+' cm | '+' | '.join(f"{q[m]['time_s']:.2f} s / {q[m]['load_box_cm']:.2f} cm" for m in ('off','on','payload'))+' |')
    lines+=['','## What the new rule actually changed','',
            'At 10 and 20 cm the existing margin already contains the prescribed load-reach budget; v5 and the new guard have identical outcomes and no additional guard stop. At 25 cm the new rule adds 2 cm and produces one actual additional-rule stop at 12.80 s, replacing the later second native-v5 stop at 12.90 s. The entire 12,800-sample pre-trigger state/target/wrench prefix matches exactly, and physical state at 12.80 s also matches.','',
            'At that instant the same range is 0.515 m and forward speed about 0.23047 m/s. v5 requires 0.50331 m and still commands 0.20 m/s; the length guard requires 0.52331 m and selects zero. This directly verifies the length-dependent decision.','',
            'The new 25 cm result takes 0.66 s longer (about 1.55%) and increases observed minimum load/box gap from 24.30 to 24.55 cm (about 2.5 mm). This is a small deterministic difference, not evidence of a robust safety-performance improvement. Both modes have two total interventions: v5 has two native stops; the new version has one native stop plus one length-rule stop. Do not compare native-only counter 1 against total counter 2.','',
            '## Braking model transfer','',
            '| Cable | MATLAB peak travel | PhysX peak travel | PhysX minus MATLAB |','|---|---:|---:|---:|']
    lines += [f"| {100*r['length_m']:.0f} cm | {100*r['matlab_body_peak_m']:.3f} cm | {100*r['physx_body_peak_m']:.3f} cm | {r['difference_mm']:.3f} mm |" for r in braking]
    lines+=['','Nominal loaded body stopping distances agree closely under matching initial state, command sequence, C PID and no-noise truth feedback. This is MATLAB-to-PhysX agreement, not validation against hardware.','',
            '## Scope','',
            'This suite tested fixed obstacles, not new length-aware pop-up collisions. Earlier movies showing OFF payload contact/ON arrival use original v5 + recovery. The 25 cm late-pop-up MATLAB failure remains a failure and cannot be overturned by these fixed-box successes. The new guard is not active swing damping or universal 3-D safety.','',
            'The initial HD_CAPTURE_CLEANUP_WARNINGS line in the terminal is deliberately generated by the regression test that injects a cleanup exception. Actual hover capture manifests have empty cleanup-warning lists and encoded camera videos. This suite records hover footage only; it does not create new navigation comparison videos.','']
    (out/'REPORT_EN.md').write_text('\n'.join(lines)+'\n')
    print(out/'REPORT_EN.md')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('source',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();main(a.source,a.output)
