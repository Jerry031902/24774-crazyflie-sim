#!/usr/bin/env python3
"""Recompute nine pinned real stops; identify an EKF-based response, not plant truth.

No radio imports, firmware writes, or Isaac startup. Raw recordings are read only.
Recording completeness and control performance are deliberately separate.
"""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
NO_EVENT = 2**32 - 1


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def relative_ms(timestamps, event):
    period = 2**24  # CRTP log timestamp wraps independently of native boot-ms.
    return ((np.asarray(timestamps, dtype=float) - event % period + period/2) % period - period/2)/1000


def metrics(t, x, y, z, vx, vy, yaw):
    """Same event origin, heading, <.03 m/s / .3 s dwell as the real campaign."""
    t = np.asarray(t, dtype=float)
    arrays = [np.asarray(a, dtype=float) for a in (x, y, z, vx, vy, yaw)]
    if len(t) < 5 or np.any(np.diff(t) <= 0) or t[0] > 0 or t[-1] < 3.95:
        raise ValueError('Recording does not continuously span the brake event and 4 s window')
    if not np.isfinite(np.r_[t, *arrays]).all():
        raise ValueError('Nonfinite recorded estimate')
    origin = [float(np.interp(0., t, a)) for a in arrays]
    use = (t > 0) & (t <= 4.000001)
    tt = np.r_[0., t[use]]
    xx, yy, zz, vxx, vyy, _ = [np.r_[v, a[use]] for v, a in zip(origin, arrays)]
    axis = np.array([math.cos(math.radians(origin[-1])), math.sin(math.radians(origin[-1]))])
    travel = (xx-origin[0])*axis[0] + (yy-origin[1])*axis[1]
    forward = vxx*axis[0] + vyy*axis[1]
    integrated = np.r_[0., np.cumsum(.5*(forward[1:]+forward[:-1])*np.diff(tt))]
    residual = travel-integrated
    speed = np.hypot(vxx, vyy)
    first = confirmed = since = None
    for time, v in zip(tt, speed):
        if v < .03:
            if first is None:
                first = float(time)
            if since is None:
                since = float(time)
            if confirmed is None and time-since >= .3-1e-6:
                confirmed = float(time)
        else:
            since = None
    before = tt <= confirmed if confirmed is not None else np.zeros(len(tt), dtype=bool)
    result = dict(initial_forward_speed_m_s=float(forward[0]),
                  first_below_3cm_s=first, confirmed_below_3cm_s=confirmed,
                  max_forward_before_stop_confirmation_m=float(max(0., max(travel[before]))) if before.any() else None,
                  max_forward_travel_m=float(max(0., max(travel))),
                  final_forward_travel_m=float(travel[-1]),
                  max_reverse_speed_m_s=float(max(0., -min(forward))),
                  final_horizontal_speed_m_s=float(speed[-1]),
                  final_continuous_stop_s=float(tt[-1]-since) if since is not None else 0.,
                  max_altitude_error_m=float(max(abs(zz-.3))),
                  maximum_sample_gap_s=float(max(np.diff(tt))),
                  final_integrated_forward_velocity_m=float(integrated[-1]),
                  final_position_minus_velocity_integral_m=float(residual[-1]),
                  max_abs_position_minus_velocity_integral_m=float(max(abs(residual))),
                  observation_seconds=float(tt[-1]))
    trace = dict(t=tt, forward_velocity=forward, travel=travel, horizontal_speed=speed, z=zz,
                 integrated_forward_velocity=integrated, position_minus_velocity_integral=residual)
    return result, trace


def nonnegative_line(v, d):
    v, d = np.asarray(v), np.asarray(d)
    k, b = np.linalg.lstsq(np.column_stack([v, np.ones(len(v))]), d, rcond=None)[0]
    candidates = [(max(0., float(v@d/(v@v))), 0.), (0., float(np.mean(d)))]
    if k >= 0 and b >= 0:
        candidates.append((float(k), float(b)))
    k, b = min(candidates, key=lambda c: float(np.sum((c[0]*v+c[1]-d)**2)))
    return dict(gain_s=k, offset_m=b)


def fit_decay(training, traces):
    # Delayed first-order velocity decay is a descriptive closed-loop model.
    # Fit early transients only; do not pretend it explains 4 s position drift.
    samples = []
    for record in training:
        tr = traces[record['run']]
        end = min(.8, record['metrics']['first_below_3cm_s'] or .8)
        tt = np.linspace(0, end, 41)
        yy = np.interp(tt, tr['t'], tr['forward_velocity'])/record['metrics']['initial_forward_speed_m_s']
        samples.append((tt, yy))
    best = (math.inf, None, None)
    for delay in np.linspace(0, .2, 41):
        for tau in np.linspace(.05, 1.5, 291):
            loss = np.mean([np.mean((np.exp(-np.maximum(t-delay, 0)/tau)-y)**2) for t, y in samples])
            if loss < best[0]:
                best = (float(loss), float(delay), float(tau))
    return dict(delay_s=best[1], tau_s=best[2], normalized_training_mse=best[0],
                search=dict(delay_s=[0.,.2],delay_step_s=.005,tau_s=[.05,1.5],tau_step_s=.005),
                scope='Early EKF-estimated closed-loop decay; delay includes controller/estimator/log effects, '
                      'not identified motor lag or a full plant model')


def prepare(package, output):
    package, output = Path(package), Path(output)
    output.mkdir(parents=True, exist_ok=False)
    index = json.loads((package/'RUN_INDEX.json').read_text())
    expected = {r['run']: r for r in json.loads((package/'measurements.json').read_text())['records']}
    records, traces, hashes = [], {}, {}
    for entry in index:
        directory = package/entry['raw_in_package']
        meta = json.loads((directory/'meta.json').read_text())
        note = json.loads(meta['note'])
        if (note['split'] != entry['split'] or note['speed_command_m_s'] != entry['speed_m_s']
                or note['experiment'] != 'calibration'):
            raise ValueError('Protocol/index mismatch: '+entry['run'])
        for name, wanted in expected[entry['run']]['raw_sha256'].items():
            actual = hashlib.sha256((directory/name).read_bytes()).hexdigest()
            if actual != wanted:
                raise ValueError('Raw file checksum changed: '+str(directory/name))
            hashes[entry['run']+'/'+name] = actual
        exp, est, cmd = [read_csv(directory/name) for name in ('experiment.csv', 'estimate.csv', 'wb_cmd.csv')]
        nav_host = next(e['host_s'] for e in meta['events'] if e['event'] == 'NAVIGATE')
        current = [r for r in exp if float(r['host_s']) >= nav_host-.2 and int(r['wbexp.navMs']) != NO_EVENT]
        events = {k: next(int(r['wbexp.'+k]) for r in current if int(r['wbexp.'+k]) != NO_EVENT)
                  for k in ('navMs', 'brakeMs')}
        t = relative_ms([r['timestamp_ms'] for r in est], events['brakeMs'])
        nav_t = relative_ms([r['timestamp_ms'] for r in est], events['navMs'])
        use = (nav_t >= -.05) & (t <= 4.05)
        arrays = [np.array([float(r['stateEstimate.'+k]) for r in est])[use]
                  for k in ('x', 'y', 'z', 'vx', 'vy', 'yaw')]
        mm, tr = metrics(t[use], *arrays)
        ct = relative_ms([r['timestamp_ms'] for r in cmd], events['brakeMs'])
        zero_rows = [r for r, dt in zip(cmd, ct) if .04 <= dt <= 3.98]
        zero_ok = len(zero_rows) > 5 and all(abs(float(r['wedgebug.cmdVx'])) < 1e-6
                     and abs(float(r['wedgebug.cmdVy'])) < 1e-6 for r in zero_rows)
        quality = dict(observation_complete=mm['observation_seconds'] >= 3.95,
                       zero_reference_verified=zero_ok, native_observation_end=meta['result']['reason'] == 18,
                       maximum_gap_below_dwell=mm['maximum_sample_gap_s'] < .3)
        valid = all(quality.values())
        record = dict(run=entry['run'], split=entry['split'], speed_command_m_s=entry['speed_m_s'],
                      recording_quality=quality, eligible_for_identification=valid,
                      final_settling_pass=mm['final_continuous_stop_s'] >= .3,
                      previous_analyzer_usable_for_model=expected[entry['run']]['analyzer_usable_for_model'],
                      metrics=mm, native_event_ms=events,
                      actual_cruise_seconds=(events['brakeMs']-events['navMs'])/1000)
        records.append(record)
        traces[entry['run']] = tr
        with (output/(entry['run']+'.csv')).open('w') as stream:
            fields = list(tr)
            writer = csv.writer(stream); writer.writerow(fields)
            writer.writerows(zip(*(tr[k] for k in fields)))
    training = [r for r in records if r['split'] == 'calibration' and r['eligible_for_identification']]
    validation = [r for r in records if r['split'] == 'validation' and r['eligible_for_identification']]
    if len(training) != 6 or len(validation) != 3:
        raise ValueError('Expected six complete calibration and three held-out recordings; inspect quality flags')
    models = {}
    for metric in ('max_forward_travel_m', 'max_forward_before_stop_confirmation_m'):
        selected = [r for r in training if r['metrics'][metric] is not None]
        models[metric] = nonnegative_line([r['metrics']['initial_forward_speed_m_s'] for r in selected],
                                         [r['metrics'][metric] for r in selected])
    decay = fit_decay(training, traces)
    calibration_speeds = [r['metrics']['initial_forward_speed_m_s'] for r in training]
    evaluations = []
    for r in validation:
        tr = traces[r['run']]; v = r['metrics']['initial_forward_speed_m_s']
        prediction = v*np.exp(-np.maximum(tr['t']-decay['delay_s'], 0)/decay['tau_s'])
        early = tr['t'] <= min(.8, r['metrics']['first_below_3cm_s'] or .8)
        row = dict(run=r['run'], speed_command_m_s=r['speed_command_m_s'],
                   measured_initial_speed_m_s=v,
                   outside_calibration_speed_range=not min(calibration_speeds) <= v <= max(calibration_speeds),
                   initial_decay_rmse_m_s=float(np.sqrt(np.mean((prediction[early]-tr['forward_velocity'][early])**2))),
                   full_4s_velocity_rmse_m_s=float(np.sqrt(np.mean((prediction-tr['forward_velocity'])**2))))
        for name, model in models.items():
            predicted = model['gain_s']*v+model['offset_m']
            measured = r['metrics'][name]
            row[name] = dict(predicted_m=predicted, measured_m=measured,
                             error_pred_minus_measured_m=predicted-measured if measured is not None else None)
        evaluations.append(row)
    report = dict(records=records, distance_models=models, early_decay_model=decay,
                  heldout_validation=evaluations, calibration_runs=[r['run'] for r in training],
                  validation_runs=[r['run'] for r in validation], raw_sha256=hashes,
                  speed_domain_m_s=[min(r['metrics']['initial_forward_speed_m_s'] for r in training),
                                      max(r['metrics']['initial_forward_speed_m_s'] for r in training)],
                  protocol=dict(cruise_s=3., observation_s=4., height_m=.3, stop_speed_m_s=.03, dwell_s=.3),
                  isaac_run=False, plant_parameters_fitted=False, hardware_parameters_changed=False,
                  analysis_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  scope='Nominal identification from EKF estimates. Tape totals are not brake-only truth. '
                        'Failed settling trials are retained. No verified stopping bound or wind calibration.')
    (output/'reference.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    plot(report, traces, output)
    return report


def plot(report, traces, output):
    os.environ.setdefault('MPLCONFIGDIR', '/tmp/crazyflie-matplotlib')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 3, figsize=(12, 6.5), layout='constrained')
    for column, speed in enumerate((.1, .3, .5)):
        for r in report['records']:
            if r['speed_command_m_s'] != speed:
                continue
            tr = traces[r['run']]
            label = r['run'].rsplit('_', 2)[-2]+' '+r['run'].rsplit('_', 1)[-1]
            style = '--' if r['split'] == 'validation' else '-'
            axes[0, column].plot(tr['t'], tr['forward_velocity'], style, label=label)
            axes[1, column].plot(tr['t'], tr['travel']*100, style)
        axes[0, column].set(title=f'Command {speed:.1f} m/s', ylabel='Estimated forward velocity (m/s)')
        axes[0, column].axhline(0, color='k', lw=.6)
        axes[0, column].legend(fontsize=7)
        axes[1, column].set(xlabel='Time since zero command (s)', ylabel='Estimated forward travel (cm)')
    for ax in axes.flat:
        ax.grid(alpha=.2)
    fig.suptitle('Real unloaded stopping reference | all nine recordings retained')
    fig.savefig(output/'real_stopping_reference.png', dpi=180); plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 5), layout='constrained')
    for split, marker in (('calibration', 'o'), ('validation', 'X')):
        rr = [r for r in report['records'] if r['split'] == split]
        ax.scatter([r['metrics']['initial_forward_speed_m_s'] for r in rr],
                   [100*r['metrics']['max_forward_travel_m'] for r in rr], marker=marker, label=split)
    vv = np.linspace(0, .55, 120); m = report['distance_models']['max_forward_travel_m']
    ax.plot(vv, 100*(m['gain_s']*vv+m['offset_m']), label='Fit to six calibration trials')
    ax.plot(vv, 100*(.3368956679*vv+.01*np.minimum(vv/.03, 1)), '--', label='Previous simulation-derived D(v)')
    ax.set(xlabel='Estimated forward speed at zero command (m/s)', ylabel='Peak estimated travel in 4 s (cm)',
           title='Stopping response: hardware estimates versus previous simulation fit')
    ax.grid(alpha=.2); ax.legend(fontsize=8)
    fig.savefig(output/'distance_fit.png', dpi=180); plt.close(fig)
    fig, axes = plt.subplots(1,3,figsize=(12,3.8),layout='constrained')
    for ax,speed in zip(axes,(.1,.3,.5)):
        for r in report['records']:
            if r['speed_command_m_s'] != speed:
                continue
            tr=traces[r['run']]
            style='--' if r['split']=='validation' else '-'
            ax.plot(tr['t'],100*tr['position_minus_velocity_integral'],style,
                    label=r['run'].rsplit('_',2)[-2]+' '+r['run'].rsplit('_',1)[-1])
        ax.set(title=f'{speed:.1f} m/s command',xlabel='Time since zero command (s)',
               ylabel='Position minus velocity integral (cm)')
        ax.axhline(0,color='k',lw=.7);ax.grid(alpha=.2);ax.legend(fontsize=7)
    fig.suptitle('EKF kinematic consistency diagnostic | corrections are not physical drag')
    fig.savefig(output/'estimate_consistency.png',dpi=180);plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, default=ROOT/'output/team_share_20261203/01_braking')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = prepare(args.package, args.output)
    print(json.dumps(dict(output=str(args.output.resolve()), calibration=len(report['calibration_runs']),
                          validation=len(report['validation_runs']), model=report['early_decay_model'],
                          heldout=report['heldout_validation']), indent=2))


if __name__ == '__main__':
    main()
