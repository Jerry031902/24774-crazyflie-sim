"""English scientific figures and full-outcome report for the length guard."""
import argparse,csv,hashlib,json,zipfile
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from .payload_length_safety import LengthSafety,nominal_distance

ROOT=Path(__file__).resolve().parents[2]
COLORS={'off':'#59677a','v5_recovery':'#2466a6','payload_recovery':'#c51c39'}
LABELS={'off':'OFF','v5_recovery':'v5 + recovery','payload_recovery':'Length guard + recovery'}

def main(out):
    S=json.loads((out/'SUMMARY.json').read_text());table=S['calibration'];records=S['cases'];figs=out/'figures';figs.mkdir(exist_ok=True)
    plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
    lengths=sorted({r['length_m'] for r in records});v=np.linspace(0,1,201)
    fig,ax=plt.subplots(1,2,figsize=(12,4.7),layout='constrained')
    baseline=np.array([.335+.35*x+nominal_distance(x) for x in v]);ax[0].plot(v,baseline,'k--',lw=3,label='Original v5')
    designs=[]
    for L,color in zip(lengths,('#2466a6','#2d8b57','#c51c39')):
        s=LengthSafety(table,L);d=np.array([s.distance(x) for x in v]);ax[0].plot(v,d,color=color,label=f'L = {100*L:.0f} cm',alpha=.85)
        designs.append(dict(length_m=L,radius_m=s.radius,gain_s=s.gain,required_at_03=s.distance(.3),required_at_1=s.distance(1),scan_range_m=s.recovery_config().scan_front_range_m))
    x=np.linspace(.05,.3,101);R=.025+x
    ax[1].plot(100*x,100*R,label='Full-reach radius R(L)');ax[1].plot(100*x,100*(R+.05),label='R(L) + 5 cm desired clearance')
    ax[1].axhline(30.5,color='k',ls='--',label='Existing extent + reserve = 30.5 cm');ax[1].axvline(23,color='.5',ls=':')
    ax[0].set(xlabel='Measured forward speed (m/s)',ylabel='Required front range (m)',title='Length-dependent guard (identified lengths only)')
    ax[1].set(xlabel='Cable length (cm)',ylabel='Geometric budget (cm)',title='Do not add the old reserve twice')
    for a in ax:a.grid(alpha=.2);a.legend(fontsize=9)
    fig.savefig(figs/'01_length_design.png',dpi=200);fig.savefig(figs/'01_length_design.svg');plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(13,4.3),layout='constrained')
    for ax,L in zip(axes,lengths):
        r=next(r for r in table['records'] if abs(r['length_m']-L)<1e-10);s=LengthSafety(table,L)
        ax.plot(v,100*(s.gain*v+.01*np.minimum(v/.03,1)),color='#2466a6',label='Fitted envelope')
        for split,marker,color in [('fit','o','#59677a'),('held_out','*','#c51c39')]:
            obs=[r for r in r['observations'] if r['split']==split]
            ax.scatter([r['initial_speed_m_s'] for r in obs],[100*r['body_peak_m'] for r in obs],marker=marker,color=color,s=65,label=split.replace('_',' '))
        ax.set(title=f'L = {100*L:.0f} cm',xlabel='Speed at brake (m/s)',ylabel='Peak body travel after zero command (cm)');ax.grid(alpha=.2);ax.legend(fontsize=9)
    fig.suptitle('Coupled MATLAB model identification | separate 0.50 / 0.90 m/s checks');fig.savefig(figs/'02_braking_validation.png',dpi=200);plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(12,4.7),layout='constrained')
    for mode,color in COLORS.items():
        a=[next(r for r in records if r['scenario']=='fixed_box' and r['mode']==mode and r['length_m']==L) for L in lengths]
        axes[0].plot(100*np.array(lengths),[100*r['metrics']['min_load_obstacle_gap_m'] for r in a],'o-',color=color,label=LABELS[mode])
        axes[1].plot(100*np.array(lengths),[r['metrics']['arrival_s'] if r['metrics']['arrived'] else np.nan for r in a],'o-',color=color,label=LABELS[mode])
    axes[0].set(xlabel='Cable length (cm)',ylabel='Minimum load / box gap (cm)',title='Fixed box: load clearance')
    axes[1].set(xlabel='Cable length (cm)',ylabel='Time to goal (s)',title='Fixed box: completion time (arrivals only)')
    for a in axes:a.grid(alpha=.2);a.legend(fontsize=9)
    fig.savefig(figs/'03_fixed_box_results.png',dpi=200);plt.close(fig)
    rows=[]
    for r in records:
        m=r['metrics'];rows.append(dict(length_cm=100*r['length_m'],scenario=r['scenario'],mode=r['mode'],status=m['status'],arrived=m['arrived'],collision=m['collision'],component=m['collision_component'],arrival_s=m['arrival_s'],end_s=m['observation_end_s'],min_body_box_cm=100*m['min_body_obstacle_gap_m'] if m['min_body_obstacle_gap_m'] is not None else None,min_load_box_cm=100*m['min_load_obstacle_gap_m'] if m['min_load_obstacle_gap_m'] is not None else None,min_cable_box_cm=100*m['min_cable_obstacle_gap_m'] if m['min_cable_obstacle_gap_m'] is not None else None,min_floor_cm=100*m['min_payload_floor_m'],max_swing_deg=m['max_swing_deg'],first_intervention_s=r['first_intervention_s'],total_interventions=m['total_interventions']))
    with (out/'ALL_RESULTS.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    freeze=json.loads((ROOT/'output/hardware_v5_freeze_20261206/manifest.json').read_text());audits={}
    for r in freeze['archived_files']:
        if Path(r['path']).name in ('wedgebug.c','front_safety.c','pair_app.inc'):
            p=ROOT/'real/jerry_native_pair/firmware/src'/Path(r['path']).name;audits[str(p.relative_to(ROOT))]=hashlib.sha256(p.read_bytes()).hexdigest()==r['sha256']
    assert len(audits)==3 and all(audits.values())
    # Validate the reused raw calibration against unchanged plant/PID sources.
    old=ROOT/'output/payload_length_safety_20261207';old_report=json.loads((old/'SUMMARY.json').read_text())
    critical=('pendulum_rhs.m','pendulum_step.m','pendulum_kinematics.m','pendulum_params.m','native_pendulum_params.m','pid.c','filter.c','controller_pid.c','position_controller_pid.c','attitude_pid_controller.c','pendulum_pid_mex.c')
    reused={r['path']:hashlib.sha256(Path(r['path']).read_bytes()).hexdigest()==r['sha256'] for r in old_report['alignment']['source_sha256'] if Path(r['path']).name in critical}
    assert len(reused)>=10 and all(reused.values())
    tests=json.loads((out/'TEST_MATLAB.json').read_text())
    assert all(t['Passed'] and not t['Failed'] and not t['Incomplete'] for t in tests)
    checks=dict(hardware_frozen=audits,reused_calibration_plant_pid_hashes=reused,matlab_test_count=len(tests),
                python_parity_fixture=(out/'PYTHON_PARITY_FIXTURES.json').exists(),isaac_new_guard_executed=False)
    (out/'AUDIT.json').write_text(json.dumps(checks,indent=2)+'\n')
    lines=['# Cable-length-aware Safety — 7 December 2026','','## Deliverable','',
      'A simulation-only forward payload guard whose geometry is configured by cable length. Hardware v5, WedgeBug core, PID gains and motor limits remain frozen. No payload angle/rate or obstacle-map truth is supplied to the guard. Body feedback is truth in these numerical experiments.','',
      '## Final rule and reasons','',
      'R(L) = max(sqrt(r_body^2 + half_height^2), norm(anchor) + L + max(r_load,r_cable)). For this mount/load R(L)=L+0.025 m. This encloses body, load and the straight cable, rather than protecting only the body. It does not establish full 3-D sensing coverage.','',
      'd_required(v,L) = 0.03 + max(0.25+0.055, R(L)+0.05) + 0.35*v + max(d_nominal(v), d_loaded(v,L)).','',
      'The old 0.25 m reserve and 0.055 m extent are one existing geometric/separation budget. The new allocation requires an explicit 0.05 m desired physical clearance around the full-reach envelope and never reduces the old requirement. The 5 cm choice is an engineering objective, not a measured confidence bound. The 0.03 m range allowance, 0.35 s delay term and original stopping model remain visible; loaded identification can only increase the stopping term.','',
      'For these identified models, the old stopping model encloses the loaded fits. Consequently the geometric crossover is L = 0.305 - 0.025 - 0.05 = 0.23 m. A 10 or 20 cm cable consumes existing margin without requiring a larger numerical threshold; a 25 cm cable adds 2 cm. This is a parameter-dependent allocation, not evidence that a longer cable always slows body braking.','',
      'A direct decision check uses the same 0.30 m/s speed, 0.56 m range and positive navigation command: the 20 cm design does not trigger (requirement 0.551 m), while the 25 cm design does (0.571 m). MATLAB/Python tests verify this distinction. It is a rule-function check, not an additional successful flight.','',
      'Recovery extends the original 0.45 m scan clearance by the additional demand at the existing 0.20 m/s recovery cap; retreat distance/time allowances extend by the same distance and distance/0.10 m/s respectively. Rear clearance is at least the old 0.60 m and the new reverse stopping requirement. Nav sweep remains the original 0.30 m in every final mode.','',
      '## Identification and held-out checks','',
      '30 g body, 5 g load. Fit at 0.30/0.75/1.00 m/s; validate at separate 0.50/0.90 m/s. k_L = 1.20 * max(peak_body_travel / speed_at_brake), plus a blended 1 cm distance allowance. All lengths retain the same 3.02 s cruise / 4 s zero-reference command sequence. Identification is nominal vertical-load steady cruise, not certification for arbitrary initial swing, wind, battery or estimator error. Reused raw trials remain in ../payload_length_safety_20261207; the new 25 cm trials are here.','',
      '| Cable | Full-reach radius | Demand at 0.3 m/s | Demand at 1 m/s | Recovery scan range |',
      '|---|---:|---:|---:|---:|']
    lines += [f"| {100*d['length_m']:.0f} cm | {100*d['radius_m']:.1f} cm | {d['required_at_03']:.3f} m | {d['required_at_1']:.3f} m | {d['scan_range_m']:.3f} m |" for d in designs]
    lines+=['','## All final mission outcomes','','Clear-path is a one-second command-preservation probe; its `timeout` label denotes the configured observation end, not an attempted complete 6 m mission. Fixed-box and late-pop-up missions count unreachable/timeout/collision as failures.','',
      '| Cable | Scenario | Mode | Outcome | Load/box min gap | Arrival time |','|---|---|---|---|---:|---:|']
    for r in rows:
        gap='--' if r['min_load_box_cm'] is None else f"{r['min_load_box_cm']:.2f} cm";tm='--' if not r['arrived'] else f"{r['arrival_s']:.2f} s"
        lines.append(f"| {r['length_cm']:.0f} cm | {r['scenario']} | {LABELS[r['mode']]} | {r['status']} | {gap} | {tm} |")
    lines+=['','## Development history: failures are retained','',
      '1. ../payload_length_safety_20261207: first design added the whole reach on top of the old reserve. All six obstacle cases with the new guard stopped safely but failed to finish after repeated recovery cycles. This design is rejected for liveness.','',
      '2. ../payload_length_contract_20261207_v2: using a larger shared navigation sweep improved some pop-up recoveries but fixed-box failures remained. Changing nav sweep also confounds a claim about the guard alone. This configuration is not the final design.','',
      '3. Current version: allocate the existing geometric budget once, retain the original 0.30 m nav sweep, and increase only the unmet loaded requirement. This is a deliberate design correction, not deleting unsuccessful runs. Startup/export failures are preserved in the corresponding build logs and *_startup_failed directory.','',
      '## Limits and next verification','',
      'The late pop-up is fixed at 3.02 s and a 0.50 m body gap for all modes. Before the first new sensor packet, a longer threshold cannot detect the absent obstacle. A failure there remains a failure; an enlarged margin cannot create missing reaction distance.','',
      'The full-reach radius is a geometric bound, but the stopping fit is nominal, and horizontal Ranger cones do not prove that the whole swept volume is observed. This is a forward-approach design baseline, not universal payload safety or active anti-swing control. Below-floor/negative-tension cases are never accepted. At 25 cm length the static floor gap is only 2.5 cm, so dynamic minimum gap is reported.','',
      'This final campaign does not demonstrate superior mission effectiveness over v5: 10/20 cm outputs match v5, and at 25 cm the fixed-box minimum load gap is essentially unchanged while time rises from 42.92 to 43.18 s. Both versions collide in the late 25 cm pop-up. The completed deliverable is explicit length-dependent design and nominal verification, not a claim that this modification solves every suspended-load collision.','',
      'The prior Isaac OFF-load-contact/ON-arrival movies use frozen v5 + original simulation recovery, not this new rule. New length-aware PhysX runs are pending. Run `sudo docker exec cf_sim_dev bash /workspace/sim/hardware_alignment/run_payload_length_isaac.sh` after starting the container. It checks hover/braking at each length, then performs matched fixed-box OFF/v5/new-guard cases.','']
    (out/'REPORT_EN.md').write_text('\n'.join(lines)+'\n')
    (out/'SLIDE_MATH_EN.tex').write_text(r'''\begin{align}
\mathbf p_L&=\mathbf p_Q+R\mathbf r_A+L\mathbf q,\qquad \|\mathbf q\|=1,\\
R_L&=\max\{\sqrt{r_Q^2+h_Q^2},\ \|\mathbf r_A\|+L+\max(r_L,r_c)\},\\
d_{\rm req}(v,L)&=e_r+\max\{d_{\rm reserve}+r_{\rm old},\ R_L+c_{\min}\}
 +T_d v+\max\{d_{\rm nom}(v),d_{\rm loaded}(v,L)\},\\
d_{\rm loaded}(v,L)&=k_Lv+0.01\min(v/0.03,1),\\
k_L&=1.2\max_{i\in\mathrm{fit}}\frac{D_{B,i}}{v_i},\\
L_*&=0.25+0.055-0.015-0.01-0.05=0.23\ \mathrm m.
\end{align}
% Geometric bound plus nominal identified braking model, not a robust certificate.
% No angle/map truth input. Original hardware v5 remains frozen.
''')
    (out/'DESIGN_TABLE.json').write_text(json.dumps(designs,indent=2)+'\n')
    print(json.dumps(dict(designs=designs,final_obstacle_results=[r for r in rows if r['scenario']!='clear']),indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('output',type=Path);main(p.parse_args().output)
