#!/usr/bin/env python3
"""Plot saved true/estimated velocity and selected reference; no new simulation."""
import argparse,csv,hashlib,json,math,os
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/crazyflie-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.axes_grid1.inset_locator import inset_axes
ROOT=Path(__file__).resolve().parents[2]

def load(p):
 with (p/'trace.csv').open() as f:rr=list(csv.DictReader(f))
 result=json.loads((p/'result.json').read_text());appearance=result['popup']['appearance_requested_world_s']
 keys=['t','vx','vy','evx','evy','yaw_deg','eyaw_deg','command_forward_m_s','body_gap_m']
 d={k:np.array([float(r[k]) if r[k] else np.nan for r in rr]) for k in keys}
 d['t']-=appearance
 d['vf']=d['vx']*np.cos(np.deg2rad(d['yaw_deg']))+d['vy']*np.sin(np.deg2rad(d['yaw_deg']))
 d['evf']=d['evx']*np.cos(np.deg2rad(d['eyaw_deg']))+d['evy']*np.sin(np.deg2rad(d['eyaw_deg']))
 return result,rr,d

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,default=ROOT/'build/hardware_alignment_popup_video/run-J5kKBm');p.add_argument('--output',type=Path,default=ROOT/'output/unloaded_isaac_actual_video_20261206/braking_analysis');args=p.parse_args()
 out=args.output;out.mkdir(parents=True,exist_ok=True)
 cases={m:load(args.source/m) for m in ['off','on']}
 colors={'off':'#2374ab','on':'#c41230'};styles={'off':'--','on':'-'}
 plt.rcParams.update({'font.size':12,'axes.spines.top':False,'axes.spines.right':False})
 event={};hashes={}
 for m,(r,rr,d) in cases.items():
  sample=np.flatnonzero((d['t']>=0)&(np.abs(d['command_forward_m_s'])<1e-7))[0]
  reduced=np.flatnonzero((d['t']>=0)&(d['command_forward_m_s']<.79))[0]
  event[m]=dict(first_reduced_reference_s=float(d['t'][reduced]),first_zero_reference_s=float(d['t'][sample]),
   actual_forward_speed_at_first_zero_m_s=float(d['vf'][sample]),
   selected_reference_at_first_reduction_m_s=float(d['command_forward_m_s'][reduced]),
   min_geometric_body_gap_m=r['min_geometric_body_gap_m'],arrived=r['arrived'],collision=r['collision'],
   termination_or_arrival_navigation_s=r['nav_seconds'])
  for n in ['trace.csv','result.json']:
   q=args.source/m/n;hashes[str(q.resolve())]=hashlib.sha256(q.read_bytes()).hexdigest()
 fig,axes=plt.subplots(3,1,figsize=(11.5,8.5),sharex=True,layout='constrained')
 for m,(r,rr,d) in cases.items():
  use=(d['t']>=-.05)&(d['t']<=1.)
  kw=dict(color=colors[m],ls=styles[m],lw=2.2,label='OFF: original Jerry' if m=='off' else 'ON: native v5 + recovery')
  axes[0].step(d['t'][use],d['command_forward_m_s'][use],where='post',**kw)
  axes[1].plot(d['t'][use],d['vf'][use],**kw)
  axes[2].plot(d['t'][use],1000*d['body_gap_m'][use],**kw)
  z=event[m]['first_zero_reference_s'];axes[0].axvline(z,color=colors[m],lw=1,alpha=.5)
 axes[0].annotate('ON: zero reference at +0.102 s',xy=(event['on']['first_zero_reference_s'],0),xytext=(.31,.65),arrowprops=dict(arrowstyle='->',color=colors['on']),color=colors['on'])
 axes[0].annotate('OFF: 0.084 m/s first; zero at +0.202 s',xy=(event['off']['first_zero_reference_s'],0),xytext=(.34,.38),arrowprops=dict(arrowstyle='->',color=colors['off']),color=colors['off'])
 axes[0].set(ylabel='Forward reference (m/s)',ylim=(-.05,.89),title='Same PID and limits; ON requests zero 100 ms earlier')
 axes[0].legend(loc='upper right',fontsize=10)
 axes[1].axhline(0,color='.4',lw=.8);axes[1].set(ylabel='True forward velocity (m/s)',title='Physical deceleration is gradual; negative velocity indicates backward motion')
 axes[1].axvline(cases['off'][2]['t'][-1],color=colors['off'],lw=1,alpha=.5)
 axes[1].annotate('OFF record ends at envelope overlap',xy=(cases['off'][2]['t'][-1],cases['off'][2]['vf'][-1]),xytext=(.61,.29),color=colors['off'],fontsize=10,arrowprops=dict(arrowstyle='->',color=colors['off']))
 axes[2].axhline(0,color='.3',ls=':',lw=1.5)
 axes[2].set(ylabel='Geometric body gap (mm)',xlabel='Time since obstacle appearance (s)',title='OFF reaches the scoring envelope; ON minimum remains only 7.68 mm',ylim=(-12,325),xlim=(-.04,1.))
 small=inset_axes(axes[2],width='37%',height='65%',loc='upper right',borderpad=1.2)
 for m,(r,rr,d) in cases.items():
  use=(d['t']>=.4)&(d['t']<=.85);small.plot(d['t'][use],1000*d['body_gap_m'][use],color=colors[m],ls=styles[m],lw=2)
 small.axhline(0,color='.3',ls=':');small.set(xlim=(.4,.85),ylim=(-1,28));small.tick_params(labelsize=9);small.set_title('Close-up of clearance (mm)',fontsize=9);small.grid(alpha=.15)
 for ax in axes:ax.grid(alpha=.2)
 fig.suptitle('Isaac popup braking | selected command, true velocity and clearance',fontsize=17,fontweight='bold')
 fig.supxlabel('Saved curves: 50 Hz (+ OFF terminal event). Reported minima scored at 1 kHz. Collision = 7 cm envelope overlap.',fontsize=9)
 for ext in ['png','svg']:fig.savefig(out/f'01_braking_velocity_comparison.{ext}',dpi=180)
 plt.close(fig)
 fig,ax=plt.subplots(figsize=(12,4.4),layout='constrained')
 for m,(r,rr,d) in cases.items():
  use=(d['t']>=0)&(d['t']<=12.)
  ax.step(d['t'][use],d['command_forward_m_s'][use],where='post',color=colors[m],ls=styles[m],lw=2,label=m.upper()+' selected reference')
 on=cases['on'][0];appearance=on['popup']['appearance_requested_world_s'];events=on['recovery']['events'];end=12.
 for i,e in enumerate(events):
  start=e['t']-appearance;stop=(events[i+1]['t']-appearance) if i+1<len(events) else end
  color={'BRAKE':'#f6d8df','BACKOFF':'#dcecf5','BACKOFF_STOP':'#e3e3e3','RECOVER':'#e3efdf'}[e['state']]
  ax.axvspan(start,stop,color=color,alpha=.7,zorder=0);ax.text((start+stop)/2,.68,e['state'].replace('_','\n'),ha='center',va='center',fontsize=10)
 ax.axhline(0,color='.4',lw=.8);ax.set(xlim=(0,12),ylim=(-.15,.86),xlabel='Time since obstacle appearance (s)',ylabel='Selected forward reference (m/s)',title='Safety supervisor: brake -> bounded retreat -> stop -> scan and slow recovery');ax.grid(alpha=.2);ax.legend(loc='upper right',fontsize=10)
 fig.savefig(out/'02_recovery_reference_timeline.png',dpi=180);plt.close(fig)
 summary=dict(source_run=str(args.source.resolve()),events=event,zero_reference_lead_s=event['off']['first_zero_reference_s']-event['on']['first_zero_reference_s'],
  source_sha256=hashes,scope='Saved deterministic Isaac case. Curves use recorded true velocities; controller uses EKF estimates. OFF terminates at envelope overlap and has no observed later stop or recovery. Not hardware validation.')
 (out/'metrics.json').write_text(json.dumps(summary,indent=2)+'\n')
 with (out/'braking_plot_data.csv').open('w') as f:
  w=csv.writer(f);w.writerow(['method','time_since_appearance_s','selected_forward_reference_m_s','true_forward_velocity_m_s','estimated_forward_velocity_m_s','geometric_body_gap_m'])
  for m,(r,rr,d) in cases.items():
   for i in np.flatnonzero((d['t']>=-.05)&(d['t']<=12)):
    w.writerow([m,*[float(d[k][i]) for k in ['t','command_forward_m_s','vf','evf','body_gap_m']]])
 (out/'CONTROL_EXPLANATION_EN.txt').write_text(EXPLANATION)
 print(json.dumps(summary,indent=2))

EXPLANATION='''Control interpretation of the unloaded popup braking comparison

1. Shared low-level controller
OFF and ON use the same stock cascaded firmware PID, estimator, actuator model
and limits. Safety modifies the reference, not the PID gains or the physical
velocity. A schematic single-axis PID is:
e_v = v_ref - v_hat;
u_PID = K_P e_v + K_I integral(e_v dt) + K_D de_v/dt.
This is an explanatory velocity-loop sketch, not the full cascaded firmware
implementation. Attitude/rate loops, motor allocation and dynamics remain active.

2. Original navigator and front-v5 rule
Ignoring the navigator's other heading/side/goal limits, its approach rule is:
v_nav = min(v_cruise, 2 max(r_front - 0.30, 0)).
At the first delivered box return r_front=0.342 m, this permits 0.084 m/s.
OFF sends that positive reference at appearance-relative 0.102 s, then zero at
0.202 s. ON selects zero at 0.102 s. Thus ON sends zero 0.100 s earlier; this
is NOT a claim that it physically stops 0.100 s earlier. OFF already brakes.

The controller's estimated body-forward velocity is:
v_hat_f = cos(psi_hat)*v_hat_x + sin(psi_hat)*v_hat_y; v=max(v_hat_f,0).
For v up to 1.006252289 m/s, the implemented native-v5 distance rule is:
D_model(v) = 0.3368956679*v + 0.01*min(v/0.03,1) [m]
D_req(v) = 0.335 + 0.35*v + D_model(v) [m].
The coefficients multiplying speed have units of seconds. Above the measured
speed domain, code retains D_model=max(D_model,v*v), with its implicit dimensional
coefficient; that extrapolation is outside this demonstration and is not a
validated braking bound. The model comes from earlier nominal Isaac braking
measurements plus declared engineering margins, not independent real validation.

For a fresh, finite front measurement and positive nominal forward reference:
v_selected_f = 0 if r_front <= D_req(max(v_hat_f,0)); otherwise v_nav.
The full implementation also treats unknown readings and stale packet age;
fresh no-return (+infinity) passes the front distance check. Core v5 zeros only
forward reference and requests an original navigator scan. It does not replace
lateral/yaw control. At v_hat_f=0.8 m/s, D_req is approximately 0.895 m.
The obstacle appears suddenly inside this envelope; the experiment therefore
cannot establish invariant safety for all initial conditions.

3. Additional hybrid recovery supervisor used in the successful ON video
The successful ON is explicitly native-v5 PLUS a simulation-only recovery:
RUN -> BRAKE -> BACKOFF -> BACKOFF_STOP -> RECOVER.
- During BRAKE and BACKOFF_STOP, select zero XY reference and zero yaw rate.
- A stop needs ||v_hat_xy||<0.03 m/s continuously for 0.3 s.
- With fresh rear range>=0.60 m, select body XY [-0.10,0] m/s until front
  range>=0.45 m; bounded retreat<=0.50 m and phase time<=8 s.
- After another stop confirmation, ask unchanged WedgeBug to scan.
- In RECOVER, u_selected=min(1,0.20/||u_v5||)*u_v5 (norm cap, m/s).
Actual state is never set to zero. PID continues tracking the selected reference.
One retreat (~0.3893 m) and one rescan restore progress in this case. The original
v5 ON avoided envelope overlap but ended unreachable; additional recovery is
needed to explain task completion, not the initial braking difference.

4. What is the control contribution?
This is a model-informed reference supervisor with discrete mode transitions:
a hybrid control/system-integration design above an unchanged tracking controller.
It has mathematical inputs, switching conditions and bounded reference laws.
It is more than a software timeout, but it is not a newly tuned PID or a proven
CBF safety filter. Empirical margins and this single deterministic run do not
constitute a formal forward-invariance or robustness proof.

A possible risk indicator is h(r,v_hat_f)=r-D_req(max(v_hat_f,0)). Current rules
switch on h<=0; they do not solve a QP or enforce dot(h)+alpha*h>=0. That is the
clear distinction from a future correctly modelled CBF controller. Sensor delay,
finite coverage, relative degree, actuator authority and feasibility must be
accounted for before claiming such a guarantee.

5. Evidence limits
The low-level deceleration limits are shared. Initial ON minimum gap is only
7.682 mm; OFF crosses the scoring envelope by about 0.011 mm and the recording
ends. A final OFF zero command does not imply it had already stopped. Do not
extrapolate a complete OFF stopping curve after termination. Collision denotes
a 7 cm horizontal geometric envelope, not measured PhysX body/rotor contact.
'''
if __name__=='__main__':main()
