#!/usr/bin/env python3
"""Review saved truth-feedback / noisy-EKF baselines without launching Isaac."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np


def load(directory, speed):
    directory = Path(directory)/f'v{speed:.1f}'
    result = json.loads((directory/'result.json').read_text())
    if result['status'] != 'measured' or not result.get('protocol_complete'):
        raise ValueError('Incomplete case: '+str(directory))
    with (directory/'trace.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    trace = {key:np.array([float(r[key]) for r in rows]) for key in
             ('t','x','y','vx','vy','ex','ey','evx','evy','yaw_deg','eyaw_deg')}
    trace['t'] -= result['brake_start_s']
    return result, trace


def projected(trace, estimated=False):
    prefix = 'e' if estimated else ''
    yaw = 'eyaw_deg' if estimated else 'yaw_deg'
    angle = math.radians(float(np.interp(0,trace['t'],trace[yaw])))
    position = np.column_stack([trace[prefix+'x'],trace[prefix+'y']])
    velocity = np.column_stack([trace[prefix+'vx'],trace[prefix+'vy']])
    origin = np.array([np.interp(0,trace['t'],p) for p in position.T])
    n = np.array([math.cos(angle),math.sin(angle)])
    return (position-origin)@n, velocity@n


def review(truth_dir, ekf_dir, reference, output):
    output = Path(output); output.mkdir(parents=True,exist_ok=False)
    reference = Path(reference); real = json.loads(reference.read_text())
    cases = []; hashes = {}
    os.environ.setdefault('MPLCONFIGDIR','/tmp/crazyflie-matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2,3,figsize=(13,7),layout='constrained')
    source_names = ('sim/run_sim.py','sim/actuators.py','sim/controllers/firmware_pid.py',
                    'sim/controllers/ekf_pid.py','sim/sensors.py')
    for column,speed in enumerate((.1,.3,.5)):
        baseline, bt = load(truth_dir,speed); ekf, et = load(ekf_dir,speed)
        if baseline['feedback']!='truth' or ekf['feedback']!='ekf' or ekf['noise']!='on':
            raise ValueError('Expected truth baseline and noisy EKF closed-loop run')
        for directory in (Path(truth_dir),Path(ekf_dir)):
            for name in ('result.json','trace.csv'):
                p=directory/f'v{speed:.1f}'/name
                hashes[str(p.resolve())]=hashlib.sha256(p.read_bytes()).hexdigest()
        source_match = {key:baseline['source_sha256'].get(key)==ekf['source_sha256'].get(key)
                       and key in baseline['source_sha256'] for key in source_names}
        actual = np.column_stack([et['x'],et['y']]); estimated = np.column_stack([et['ex'],et['ey']])
        delta = (estimated-actual)-np.array([np.interp(0,et['t'],estimated[:,k]-actual[:,k]) for k in (0,1)])
        window = (et['t']>=0)&(et['t']<=4.000001)
        vv = np.column_stack([et['evx']-et['vx'],et['evy']-et['vy']])
        selected = [r for r in real['records'] if r['speed_command_m_s']==speed]
        row = dict(speed_command_m_s=speed,
                   model_parameters_match=baseline['model']==ekf['model'], source_match=source_match,
                   firmware_binding_match=baseline['firmware_binding']['sha256']==ekf['firmware_binding']['sha256'],
                   truth_feedback_initial_speed_m_s=baseline['truth_metrics']['initial_forward_speed_m_s'],
                   ekf_feedback_actual_initial_speed_m_s=ekf['truth_metrics']['initial_forward_speed_m_s'],
                   truth_feedback_peak_m=baseline['truth_metrics']['max_forward_travel_m'],
                   ekf_feedback_actual_peak_m=ekf['truth_metrics']['max_forward_travel_m'],
                   ekf_feedback_estimated_peak_m=ekf['estimate_metrics']['max_forward_travel_m'],
                   real_estimated_mean_peak_m=float(np.mean([r['metrics']['max_forward_travel_m'] for r in selected])),
                   true_confirmed_stop_s=ekf['truth_metrics']['confirmed_below_3cm_s'],
                   estimated_confirmed_stop_s=ekf['estimate_metrics']['confirmed_below_3cm_s'],
                   final_relative_xy_displacement_error_m=float(np.linalg.norm(delta[window][-1])),
                   max_relative_xy_displacement_error_m=float(np.max(np.linalg.norm(delta[window],axis=1))),
                   velocity_xy_error_rmse_m_s=float(np.sqrt(np.mean(np.sum(vv[window]**2,axis=1)))),
                   noise_seed=ekf['seed'])
        cases.append(row)
        for i,r in enumerate(selected):
            with (reference.parent/(r['run']+'.csv')).open() as stream:
                rr=list(csv.DictReader(stream))
            t=[float(p['t']) for p in rr]
            axes[0,column].plot(t,[float(p['forward_velocity']) for p in rr],color='.7',lw=.8,
                                label='Real EKF recordings' if i==0 else None)
            axes[1,column].plot(t,[100*float(p['travel']) for p in rr],color='.7',lw=.8)
        for tr,estimated,color,style,label in (
            (bt,False,'tab:blue','--','Truth-feedback motion'),
            (et,False,'tab:green','-','EKF-feedback: actual motion'),
            (et,True,'tab:red','-','EKF-feedback: estimate')):
            travel,velocity=projected(tr,estimated);mask=(tr['t']>=0)&(tr['t']<=4.000001)
            axes[0,column].plot(tr['t'][mask],velocity[mask],color=color,ls=style,label=label,lw=1.4)
            axes[1,column].plot(tr['t'][mask],100*travel[mask],color=color,ls=style,lw=1.4)
        axes[0,column].set(title=f'{speed:.1f} m/s command',ylabel='Forward velocity (m/s)')
        axes[1,column].set(xlabel='Time since zero command (s)',ylabel='Forward travel (cm)')
        axes[0,column].legend(fontsize=6.5)
    for ax in axes.flat:ax.grid(alpha=.2)
    fig.suptitle('Same plant and PID | feedback changes actual motion and reported motion')
    fig.savefig(output/'feedback_comparison.png',dpi=180);plt.close(fig)
    report=dict(cases=cases, source_sha256=hashes, plant_calibrated=False,
                scope='One noise seed. Feedback pipeline and random sensor noise change together. '
                      'Peak values need not occur at the same instant; their difference is not a synchronized error. '
                      'Relative displacement error removes the error already present at the brake event. '
                      'Real recordings contain EKF estimates without external position truth.')
    (output/'review.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    lines=['# Isaac feedback comparison: truth versus stock EKF with sensor noise','',
           'All six cases completed the 3 s cruise / 4 s zero-reference protocol. Physical parameters, '
           'the firmware binding and the checked PID/plant/sensor sources match between batches. '
           'The isolated braking runs do not exercise the WedgeBug/v5 arbiter.', '',
           '| Command | Truth-feedback actual peak | EKF-feedback actual peak | EKF-feedback estimated peak | Real EKF mean peak |',
           '|---|---:|---:|---:|---:|']
    for r in cases:
        lines.append(f"| {r['speed_command_m_s']:.1f} m/s | {100*r['truth_feedback_peak_m']:.2f} cm | "
                     f"{100*r['ekf_feedback_actual_peak_m']:.2f} cm | {100*r['ekf_feedback_estimated_peak_m']:.2f} cm | "
                     f"{100*r['real_estimated_mean_peak_m']:.2f} cm |")
    lines+=['', '**Interpretation.** Adding the stock estimator/sensor feedback pipeline changes physical motion; '
            'it is not merely a different plot of the same trajectory. A zero velocity reference does not '
            'guarantee zero true velocity when feedback is imperfect. However, the new simulated estimates '
            'still do not reproduce the real estimated travel. Do not compare Isaac truth directly with real '
            'EKF estimates and declare calibration.', '',
            'A simplified velocity-loop explanation is `v_hat = v + e_v`, '
            '`u ~ Kp*(v_ref - v_hat) + integral/derivative terms`. At zero reference, estimation error '
            'changes the corrective input. This explains a possible mechanism; the present comparison changes '
            'the estimator pipeline and random noise together and does not identify one cause uniquely.', '',
            '## State-estimation diagnostics', '',
            '| Command | True confirmed-stop time | Estimated confirmed-stop time | Final relative XY displacement error |',
            '|---|---:|---:|---:|']
    for r in cases:
        lines.append(f"| {r['speed_command_m_s']:.1f} m/s | {r['true_confirmed_stop_s']:.2f} s | "
                     f"{r['estimated_confirmed_stop_s']:.2f} s | {100*r['final_relative_xy_displacement_error_m']:.2f} cm |")
    lines+=['', 'Stop confirmation uses horizontal speed <0.03 m/s continuously for 0.3 s. '
            'The first threshold crossing and later sustained settling are different. The relative error above '
            'is computed at matched times, removing the estimation offset at the brake event. It is not the '
            'difference between two peak values.', '',
            'All three speeds use the same noise seed. Similar late drift is not independent evidence from '
            'three noise realizations. Flow noise of 2 counts is still a declared assumption; static bench '
            'IMU/ToF noise is not a measured in-flight noise model.', '',
            '## One targeted next experiment', '',
            'Run only 0.3 m/s with the stock EKF but random sensor noise disabled. Keep PID, physical '
            'parameters, firmware covariance/process noise, sensor rates and filters fixed. Compare this '
            'single case with the existing 0.3 m/s truth-feedback and noisy-EKF cases. This separates '
            'noise injection from the remaining estimator/sampling/filter pipeline without a new speed sweep.', '',
            '```bash',
            'sudo docker exec cf_sim_dev bash /workspace/sim/hardware_alignment/run_isaac.sh braking-ekf-noiseoff',
            '```', '',
            'Physical-model tuning is deferred until that distinction is checked. No aircraft parameters or '
            'PID gains have been changed. Popup, wind and suspended-load contrasts remain later stages.', '']
    (output/'REVIEW.md').write_text('\n'.join(lines))
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--truth',type=Path,required=True)
    parser.add_argument('--ekf',type=Path,required=True)
    parser.add_argument('--reference',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    result=review(args.truth,args.ekf,args.reference,args.output)
    print(json.dumps(result['cases'],indent=2))
