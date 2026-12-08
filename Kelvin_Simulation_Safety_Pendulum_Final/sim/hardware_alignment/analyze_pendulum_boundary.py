#!/usr/bin/env python3
"""Audit and package all loaded pop-up boundary-search attempts."""
import argparse,csv,hashlib,json,shutil,zipfile
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Circle
ROOT=Path(__file__).resolve().parents[2]
COLORS={'off':'#2466a6','v5_recovery':'#c51c39'}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):
 rows=list(csv.DictReader(p.open()));return {k:np.array([float(r[k]) for r in rows]) for k in rows[0] if k not in ('phase','recovery_state')}
def main(out):
 out=out.resolve();records=[];stages=[];audit={}
 for summary in sorted(out.glob('*/summary.json')):
  stage=summary.parent;S=json.loads(summary.read_text());stages.append(dict(stage=stage.name,protocol=S['protocol'],calibration=S['calibration']))
  sources={}
  for r in S['alignment']['source_sha256']:
   snap=stage/'source_snapshot'/Path(r['path']).relative_to(ROOT);sources[str(snap.relative_to(out))]=snap.is_file() and sha(snap)==r['sha256']
  assert all(sources.values());audit.update(sources)
  for q in S['pairs']:
   folder=stage/f"gap_{round(q['requested_gap_m']*1000):04d}mm"
   a=np.loadtxt(folder/'off_pre_event_1khz.csv',delimiter=',');b=np.loadtxt(folder/'v5_recovery_pre_event_1khz.csv',delimiter=',')
   actual=np.array_equal(a,b) and a.shape==(3020,35);assert actual==q['prefix_matches']
   r=dict(q);r.update(stage=stage.name,folder=str(folder.relative_to(out)),speed_m_s=S['protocol']['speed_m_s'],initial_forward_speed_m_s=S['protocol'].get('initial_forward_speed_m_s',0))
   records.append(r)
 assert records
 valid=[r for r in records if r['controls_valid']];contrasts=[r for r in valid if r['contrast']]
 selected=max(contrasts,key=lambda r:min(r['on'][k] for k in ('min_body_obstacle_gap_m','min_load_obstacle_gap_m','min_cable_obstacle_gap_m'))) if contrasts else None
 freeze=json.loads((ROOT/'output/hardware_v5_freeze_20261206/manifest.json').read_text());frozen={}
 for r in freeze['archived_files']:
  if Path(r['path']).name in ('wedgebug.c','front_safety.c','pair_app.inc'):
   src=ROOT/'real/jerry_native_pair/firmware/src'/Path(r['path']).name;frozen[str(src.relative_to(ROOT))]=sha(src)==r['sha256']
 assert len(frozen)==3 and all(frozen.values())
 report=dict(pair_count=len(records),valid_pair_count=len(valid),invalid_pair_count=len(records)-len(valid),contrast_count=len(contrasts),
   selected=selected,all_pairs=records,stages=stages,recorded_source_snapshots_verified=audit,frozen_hardware_core_matches=frozen,
   scope='Exploratory adaptive MATLAB truth-feedback search; all attempts retained. Not PhysX or hardware validation.')
 (out/'SEARCH_INDEX.json').write_text(json.dumps(report,indent=2)+'\n')
 flat=[]
 for r in records:
  for mode in ('off','on'):
   c=r[mode];flat.append(dict(stage=r['stage'],speed_m_s=r['speed_m_s'],initial_speed_m_s=r['initial_forward_speed_m_s'],gap_m=r['requested_gap_m'],mode=mode,valid_pair=r['controls_valid'],contrast=r['contrast'],status=c['status'],collision=c['collision'],component=c['collision_component'],arrival_s=c['arrival_s'],body_gap_m=c['min_body_obstacle_gap_m'],load_gap_m=c['min_load_obstacle_gap_m'],cable_gap_m=c['min_cable_obstacle_gap_m'],max_swing_deg=c['max_swing_deg'],floor_gap_m=c['min_payload_floor_m']))
 with (out/'ALL_RESULTS.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
 figs=out/'figures';figs.mkdir(exist_ok=True);plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
 fig,ax=plt.subplots(figsize=(13,max(5,.37*len(records)+1.5)));ax.axis('off')
 cells=[];rowcolors=[]
 for r in records:
  outcome=lambda c:('HIT '+c['collision_component'].upper()) if c['collision'] else ('GOAL' if c['arrived'] else c['status'].upper())
  cells.append([r['stage'],f"{r['speed_m_s']:.2f}",f"{100*r['requested_gap_m']:.1f}",outcome(r['off']),outcome(r['on']),'YES' if r['controls_valid'] else 'NO: early intervention','YES' if r['contrast'] else ''])
  rowcolors.append('#dcf0e4' if r['contrast'] else ('#fff0d5' if not r['controls_valid'] else 'white'))
 table=ax.table(cellText=cells,colLabels=['Stage','Speed (m/s)','Gap (cm)','OFF','ON','Valid pair','Contrast'],cellLoc='center',loc='center',colWidths=[.18,.10,.10,.12,.12,.22,.08]);table.auto_set_font_size(False);table.set_fontsize(9);table.scale(1,1.6)
 for i,col in enumerate(rowcolors,1):
  for j in range(7):table[(i,j)].set_facecolor(col)
 ax.set_title('All search attempts retained | green: valid OFF collision / ON arrival',weight='bold',pad=15);fig.tight_layout();fig.savefig(figs/'01_all_search_results.png',dpi=180);fig.savefig(figs/'01_all_search_results.svg');plt.close(fig)
 lines=['# Loaded pop-up collision search — 6 December 2026','','## Search accounting','',f"{len(records)} OFF/ON pairs attempted; {len(valid)} valid matched-state pairs; {len(records)-len(valid)} pairs invalidated by pre-event intervention; {len(contrasts)} valid collision/arrival contrasts. All raw outcomes are retained in ALL_RESULTS.csv and the stage folders.",
  '', 'The 0.50 m/s stage found a common collision boundary, not a Safety contrast. The hover-start 0.75 m/s stage was confounded by ground returns during acceleration and is explicitly excluded from effectiveness claims. The next stages use a declared common steady-cruise initial state. This isolates the encounter, not the complete takeoff/acceleration mission.', '',
  'The 0.75 m/s valid contrast had only millimeter clearance. A separately recorded 1.00 m/s extension seeks a less fragile transfer case. This is adaptive exploration, not independent validation or a preregistered hardware study. Braking calibrations reused in refinement are not counted as new measurements.','']
 if selected:
  folder=out/selected['folder'];plan=json.loads((folder/'protocol.json').read_text());D={m:read(folder/(m+'.csv')) for m in COLORS};a,b=selected['off'],selected['on'];event=plan['appearance_s']
  details={}
  for mode,d in D.items():
   post=d['time_s']>=event-1e-9;ix=np.flatnonzero(post)[0];hit=np.flatnonzero(post & (d['delivered_front_mm']<1000));packet=int(hit[0]);mod=np.flatnonzero(d['native_interventions']>0)
   details[mode]=dict(actual_initial_body_gap_m=float(plan['box_near_face_x_m']-d['body_x_m'][ix]-.07),event_forward_speed_m_s=float(d['body_vx_m_s'][ix]),
    first_box_packet_s=float(d['time_s'][packet]),delivered_front_m=float(d['delivered_front_mm'][packet]/1000),
    nominal_reference_m_s=float(d['native_vx_nominal'][packet]),selected_reference_m_s=float(d['command_forward_m_s'][packet]),required_distance_m=float(d['native_required_distance_m'][packet]),
    first_intervention_s=float(d['time_s'][mod[0]]) if len(mod) else None,
    minimum_logged_body_height_m=float(min(d['body_z_m'])),max_horizontal_load_offset_m=float(max(np.hypot(d['load_x_m']-d['body_x_m'],d['load_y_m']-d['body_y_m']))))
  first=details['v5_recovery']['first_intervention_s'];before={m:D[m]['time_s']<=first+1e-9 for m in COLORS}
  state_fields=('time_s','body_x_m','body_y_m','body_z_m','body_vx_m_s','body_vy_m_s','load_x_m','load_y_m','load_z_m','swing_deg')
  state_checks={k:bool(np.array_equal(D['off'][k][before['off']],D['v5_recovery'][k][before['v5_recovery']])) for k in state_fields};assert all(state_checks.values())
  transfer=dict(selected_folder=selected['folder'],protocol=plan,outcomes=dict(off=a,on=b),events=details,state_matches_through_first_intervention=state_checks,
   body_mass_kg=.03,load_mass_kg=.005,load_radius_m=.01,cable_length_m=.2,anchor_body_m=[0,0,-.015],body_inertia_kgm2=[1.6572e-5,1.6656e-5,2.9262e-5],
   dt_s=.001,control_dt_s=.02,ranger_period_s=.1,ranger_delay_s=.1,body_envelope_radius_m=.07,
   scope='Selected MATLAB exploration for future PhysX reproduction; not yet an Isaac pendulum result.')
  (out/'SELECTED_FOR_ISAAC.json').write_text(json.dumps(transfer,indent=2)+'\n')
  fig,axes=plt.subplots(2,2,figsize=(12,7.5),layout='constrained')
  for mode,color in COLORS.items():
   d=D[mode];t=d['time_s']-event;u=(t>=-.1)&(t<=1.8);label='OFF' if mode=='off' else 'ON'
   axes[0,0].plot(t[u],d['body_vx_m_s'][u],color=color,label=label+' true forward speed');axes[0,0].plot(t[u],d['command_forward_m_s'][u],color=color,ls='--',label=label+' reference')
   axes[0,1].plot(t[u],100*d['body_gap_box_m'][u],color=color,label=label+' body');axes[0,1].plot(t[u],100*d['load_gap_box_m'][u],color=color,ls='--',label=label+' load')
   axes[1,0].plot(t[u],d['swing_deg'][u],color=color,label=label);axes[1,1].plot(t[u],100*np.hypot(d['load_x_m'][u]-d['body_x_m'][u],d['load_y_m'][u]-d['body_y_m'][u]),color=color,label=label)
  for ax in axes.flat:ax.axvline(.18,color='.5',ls=':',label='First box data');ax.grid(alpha=.2);ax.legend(fontsize=8);ax.set_xlabel('Time since appearance (s)')
  for ax,y in zip(axes.flat,['Velocity (m/s)','Box gap (cm)','Swing angle (deg)','Body/load horizontal offset (cm)']):ax.set_ylabel(y)
  axes[0,1].axhline(0,color='.3',lw=1);fig.suptitle(f"Selected loaded boundary: {selected['speed_m_s']:.2f} m/s, {100*selected['requested_gap_m']:.1f} cm gap | MATLAB truth",weight='bold');fig.savefig(figs/'02_selected_braking.png',dpi=180);fig.savefig(figs/'02_selected_braking.svg');plt.close(fig)
  fig,axes=plt.subplots(1,2,figsize=(12,5.5),layout='constrained')
  for ax,(mode,color) in zip(axes,COLORS.items()):
   d=D[mode];ax.add_patch(Rectangle((plan['box_near_face_x_m'],3.7),.6,.6,facecolor='.85',edgecolor='.3',hatch='//'));ax.plot(d['body_x_m'],d['body_y_m'],color=color,label='Body');ax.plot(d['load_x_m'],d['load_y_m'],color=color,ls='--',label='Payload');ax.plot(*plan['goal'],'*',color='#27844b',ms=12,label='Goal');ax.plot(d['load_x_m'][-1],d['load_y_m'][-1],'o',color=color)
   ax.set(title='OFF: '+a['status'] if mode=='off' else 'ON: '+b['status'],xlabel='True X (m)',ylabel='True Y (m)',aspect='equal',xlim=(2.8,9.3),ylim=(2.7,5.3));ax.grid(alpha=.2);ax.legend(fontsize=8)
  fig.suptitle('Same fixed world event | OFF payload collision, ON obstacle avoidance and arrival',weight='bold');fig.savefig(figs/'03_selected_trajectories.png',dpi=180);fig.savefig(figs/'03_selected_trajectories.svg');plt.close(fig)
  fig,axes=plt.subplots(1,2,figsize=(10,4.5),layout='constrained');contact_time=D['off']['time_s'][-1];face=plan['box_near_face_x_m']
  for ax,(mode,color) in zip(axes,COLORS.items()):
   d=D[mode];ix=np.argmin(abs(d['time_s']-contact_time));bx,by=d['body_x_m'][ix],d['body_y_m'][ix];lx,ly=d['load_x_m'][ix],d['load_y_m'][ix]
   ax.add_patch(Rectangle((face,3.7),.6,.6,facecolor='.85',edgecolor='.3',hatch='//'));ax.add_patch(Circle((bx,by),.07,fill=False,lw=2,edgecolor=color,label='7 cm body envelope'));ax.add_patch(Circle((lx,ly),.01,facecolor=color,label='1 cm payload sphere'))
   ax.set(title=f"{mode}: recorded t={d['time_s'][ix]:.3f} s",xlabel='True X (m)',ylabel='True Y (m)',aspect='equal',xlim=(face-.20,face+.03),ylim=(3.89,4.11));ax.grid(alpha=.2);ax.legend(fontsize=8,loc='upper left')
  fig.suptitle('Plan-view contact detail | geometry scoring, not a PhysX frame',weight='bold');fig.savefig(figs/'04_load_contact_detail.png',dpi=200);fig.savefig(figs/'04_load_contact_detail.svg');plt.close(fig)
  lines+=['## Selected transfer candidate','',f"Stage {selected['stage']}, initial body gap {100*selected['requested_gap_m']:.2f} cm, speed {selected['speed_m_s']:.2f} m/s, steady-cruise initialization. Cube appears at 3.02 s; first new sample is delivered at 3.20 s. Exact world pose and all physical/control settings are in SELECTED_FOR_ISAAC.json.",'',
   'Metric | OFF | ON','--- | --- | ---',f"Outcome | {a['status']} | {b['status']}",f"End/arrival time (s) | {a['observation_end_s']:.3f} | {b['observation_end_s']:.3f}",f"Minimum body/box gap (cm) | {100*a['min_body_obstacle_gap_m']:.3f} | {100*b['min_body_obstacle_gap_m']:.3f}",f"Minimum load/box gap (cm) | {100*a['min_load_obstacle_gap_m']:.3f} | {100*b['min_load_obstacle_gap_m']:.3f}",f"Minimum cable/box gap (cm) | {100*a['min_cable_obstacle_gap_m']:.3f} | {100*b['min_cable_obstacle_gap_m']:.3f}",f"Maximum swing (deg) | {a['max_swing_deg']:.2f} | {b['max_swing_deg']:.2f}",f"Minimum load/floor gap (cm) | {100*a['min_payload_floor_m']:.2f} | {100*b['min_payload_floor_m']:.2f}",'',
   f"OFF collides with {a['collision_component']}; payload-only box collision flag is {selected['off_payload_only_box_collision']}. The aircraft body is still clear when the load hits. ON avoids body/load/cable contact and enters the goal region. All 3,020 pre-event 1 kHz state/target/wrench records match, no early intervention occurred, and paired states match through the first actual intervention.",
   f"First-packet range: {details['off']['delivered_front_m']:.3f} m; WedgeBug nominal forward reference: {details['off']['nominal_reference_m_s']:.3f} m/s. ON selects {details['v5_recovery']['selected_reference_m_s']:.3f} m/s because v5 stopping requirement is {details['v5_recovery']['required_distance_m']:.3f} m. Same PID/motor limits; there is no state teleport or stronger ON actuator.",'',
   '## Mechanics and interpretation','',
   'Load position p_L = p + R*r + length*q. Body and load have different momentum and velocity during braking. For the floor-standing cube, a body circle can remain clear while the payload sphere crosses the face. Load collision is signed distance phi_box(p_L) minus load radius <= 0, while body signed gap remains positive. Current v5 does not observe payload angle/tension; the extra protection here is an indirect benefit of earlier reference reduction and its existing recovery.',
   'OFF ends at first contact, whereas ON continues to goal arrival; whole-run peak angles have different observation horizons and cannot establish a damping advantage. A large angle is not itself a collision. The valid contrast must include collision-free ON arrival, not permanent HOLD. The selected initial velocity and high speed exceed the loaded hardware evidence; this remains a numerical demonstration. Geometric overlap is not a PhysX contact event. Report the complete search and narrow/failed neighbors, not only the selected case.',
   'The observation motivates payload-aware stopping/clearance design but does not certify current v5 for suspended loads. Source/initial-state alignment is not quantitative real-to-sim validation.']
  transfer_text='''# Transfer to Isaac: next task, not completed in this search

Use SELECTED_FOR_ISAAC.json as the fixed world/parameter record. Reproduce the
selected loaded encounter with original native C v5, its existing retreat
recovery, PID/mixer and 47-17 profile. Keep the same common steady-cruise initial
state and no wind/random noise for this first comparison.

Build an offset body attachment, a 5 g payload and a 20 cm tension-only cable
constraint. Avoid counting the payload or cable mass twice. Verify equilibrium
(total thrust about 0.34335 N, payload tension about 0.04905 N, payload-floor gap
7.5 cm), then compare a loaded zero-reference braking response before the pop-up.
Do not substitute a visual line/kinematic payload for coupled dynamics.

Preserve 1 ms physics, 20 ms navigation, 10 Hz ranging plus 100 ms delivery and
all floor/cone returns. Make the cube active at the same navigation-relative
world time and pose in both modes. Record pre-event physical/motor equality,
body/load/cable minimum geometry and actual contact events separately. Retain
unreachable/HOLD failures. Only after these checks record a real Isaac viewport
video. Model/constraint-solver differences may move the collision boundary;
this MATLAB contrast is a candidate, not a promise of identical PhysX outcomes.

Hardware v5 remains frozen. This transfer does not require another drone flight.
'''
  (out/'TRANSFER_TO_ISAAC_EN.md').write_text(transfer_text)
  equations=r'''% Slide-ready equations; requires amsmath. Distances in m, speeds in m/s.
% Literal current rule for nonnegative v <= 1.006252289 m/s.
\begin{align}
v_{\mathrm{nav}}&=\min\{v_c,\;2\max(r-0.30,0)\},\\
d_{\mathrm{v5}}(v)&=0.335+0.35v+0.3368956679v
 +0.01\min(v/0.03,1),\\
v_{\mathrm{ref}}&=0\quad\text{if }v_{\mathrm{nav}}>0
 \text{ and }r\le d_{\mathrm{v5}}(v).
\end{align}
% These are the implemented heuristic rules, not a validated loaded stopping bound.
At the first box packet, $r=0.484$ m and $v=1.00$ m/s:
$v_{\mathrm{nav}}\approx0.368$ m/s, $d_{\mathrm{v5}}\approx1.032$ m,
so ON selects zero while OFF initially retains the reduced positive reference.
Both references enter the same PID/mixer and coupled plant.
\begin{align}
\mathbf p_L&=\mathbf p+R\mathbf r_A+\ell\mathbf q,\\
h_L&=\phi_{\mathrm{box}}(\mathbf p_L)-r_L,\\
h_B&=\phi_{\mathrm{box},xy}(\mathbf p_{xy})-r_B.
\end{align}
Load-only collision means $h_L\le0$ while $h_B>0$.
The signed distances are scoring truth only, not inputs to current v5.
'''
  (out/'SLIDE_MATH_EN.tex').write_text(equations)
 lines+=['','## Files','', 'Every stage folder retains raw MAT/CSV, all OFF/ON comparisons and exact source snapshots. SEARCH_INDEX.json and ALL_RESULTS.csv include invalid/failed attempts. figures/ are English. SELECTED_FOR_ISAAC.json is a transfer candidate, not proof of an Isaac payload implementation. test_results.json records the passed regression checks.']
 (out/'REVIEW_EN.md').write_text('\n'.join(lines)+'\n')
 for relative in ('matlab-trajectory-sim/NATIVE_PENDULUM_BOUNDARY_PROTOCOL.md','matlab-trajectory-sim/demo_native_pendulum_boundary.m','sim/hardware_alignment/analyze_pendulum_boundary.py','matlab-trajectory-sim/tests/test_native_pendulum.m'):
  dest=out/'study_sources'/relative;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/relative,dest)
 manifest={str(f.relative_to(out)):dict(sha256=sha(f),bytes=f.stat().st_size) for f in sorted(out.rglob('*')) if f.is_file() and f.name!='PACKAGE_MANIFEST.json'};(out/'PACKAGE_MANIFEST.json').write_text(json.dumps(manifest,indent=2)+'\n')
 with zipfile.ZipFile(out.with_suffix('.zip'),'w',zipfile.ZIP_DEFLATED) as z:
  for f in sorted(out.rglob('*')):
   if f.is_file():z.write(f,f.relative_to(out.parent))
 if selected:
  selected_zip=out.parent/'native_pendulum_boundary_selected_20261206.zip'
  selected_files=[out/n for n in ('REVIEW_EN.md','SEARCH_INDEX.json','ALL_RESULTS.csv','SELECTED_FOR_ISAAC.json','TRANSFER_TO_ISAAC_EN.md','SLIDE_MATH_EN.tex','test_results.json')]
  selected_files += [f for f in (out/selected['folder']).rglob('*') if f.is_file()]
  selected_files += [f for f in figs.rglob('*') if f.is_file()]
  with zipfile.ZipFile(selected_zip,'w',zipfile.ZIP_DEFLATED) as z:
   for f in sorted(set(selected_files)):z.write(f,f.relative_to(out))
 print(json.dumps({k:report[k] for k in ('pair_count','valid_pair_count','invalid_pair_count','contrast_count','selected')},indent=2))

if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path);main(parser.parse_args().directory)
