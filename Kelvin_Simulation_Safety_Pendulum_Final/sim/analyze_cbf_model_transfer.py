#!/usr/bin/env python3
"""E0: replay measured Isaac commands through a first-order velocity model.

Fit tau ONLY on zero-target +X runs; evaluate all other input/direction cases
without refitting. This is held-input model validation, not a flight replay.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def load_trace(path, heading):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    begin = next(float(r['time_s']) for r in rows if r['phase'] == 'BRAKE')
    rows = [r for r in rows if begin-1e-9 <= float(r['time_s']) <= begin+1.2+1e-9]
    direction = np.array([np.cos(np.deg2rad(heading)), np.sin(np.deg2rad(heading))])
    v, u, t = [], [], []
    for r in rows:
        qw, qx, qy, qz = [float(r[k]) for k in ('qw', 'qx', 'qy', 'qz')]
        yaw = np.arctan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
        rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        v.append(np.array([float(r['vx_m_s']), float(r['vy_m_s'])])@direction)
        u.append((rotation@np.array([float(r['cmd_forward_m_s']), float(r['cmd_left_m_s'])]))@direction)
        t.append(float(r['time_s'])-begin)
    return np.asarray(t), np.asarray(v), np.asarray(u)


def predict(t, v, u, taus):
    taus = np.atleast_1d(taus)
    predictions = np.zeros((len(taus), len(t)))
    predictions[:, 0] = v[0]
    for k, dt in enumerate(np.diff(t)):
        acc = np.clip((u[k]-predictions[:, k])/np.maximum(taus, dt), -2., 2.)
        predictions[:, k+1] = np.clip(predictions[:, k]+dt*acc, -1., 1.)
    return predictions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    metadata = json.loads((args.source/'comparison.json').read_text())
    traces = [(case, load_trace(args.source/(case['name']+'.csv'), case['heading_deg']))
              for case in metadata['cases']]
    taus = np.linspace(.05, .6, 111)
    losses = np.zeros(len(taus))
    for case, (t, v, u) in traces:
        if case['mode'] == 'zero_target' and case['heading_deg'] == 0:
            losses += np.mean((predict(t, v, u, taus)-v)**2, axis=1)
    fitted = float(taus[np.argmin(losses)])
    rows = []
    for case, (t, v, u) in traces:
        pred = predict(t, v, u, [.25, fitted])
        rows.append(dict(case=case['name'],
                         role='fit' if case['mode'] == 'zero_target' and case['heading_deg'] == 0 else 'validation',
                         rmse_tau025_m_s=float(np.sqrt(np.mean((pred[0]-v)**2))),
                         rmse_fitted_m_s=float(np.sqrt(np.mean((pred[1]-v)**2))),
                         measured_reverse_peak_m_s=float(max(0., -min(v))),
                         predicted_reverse_peak_m_s=float(max(0., -min(pred[1])))))
        with (args.output/(case['name']+'.csv')).open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t_s', 'measured_v_m_s', 'held_command_m_s', 'pred_tau025_m_s', 'pred_fitted_m_s'])
            writer.writerows(zip(t, v, u, pred[0], pred[1]))
    report = dict(source=str(args.source.resolve()), fitted_tau_s=fitted,
                  fit_protocol='2 zero-target +X cases only; 6 input/direction validation cases',
                  dt_s=.001, speed_limit_m_s=1., accel_limit_m_s2=2., cases=rows,
                  scope='Held recorded inputs; scalar projected velocity; no refit on validation. '
                        'No fitted uncertainty bound or acceptance threshold is asserted. '
                        'MATLAB certificates cannot be transferred to PID on this fit alone.')
    (args.output/'model_transfer.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
