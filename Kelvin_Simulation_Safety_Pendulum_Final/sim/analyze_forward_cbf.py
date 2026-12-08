#!/usr/bin/env python3
"""Summarize the fixed nine-case forward experiment, retaining failed cases."""
import argparse
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    p=argparse.ArgumentParser();p.add_argument('input',type=Path);p.add_argument('output',type=Path)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    records=[]
    for scenario in ('empty','wall','remove'):
        for method in ('off','rule','cbf'):
            source=args.input/f'{scenario}_{method}/result.json'
            if source.exists():
                r=json.loads(source.read_text());records.append({k:v for k,v in r.items()
                    if k not in ('config','sensing','sources')})
    (args.output/'summary.json').write_text(json.dumps(records,indent=2)+'\n')
    keys=list(dict.fromkeys(k for r in records for k in r))
    with (args.output/'summary.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(records)
    fig,axs=plt.subplots(2,2,figsize=(11,6),sharex='col',layout='constrained')
    for col,scenario in enumerate(('wall','remove')):
        for method,color in (('off','#888888'),('rule','#1670b8'),('cbf','#d46b16')):
            path=args.input/f'{scenario}_{method}/trace.csv'
            if not path.exists():continue
            with path.open() as f:a=list(csv.DictReader(f))
            x=[float(r['nav_t']) for r in a]
            axs[0,col].plot(x,[float(r['vx']) for r in a],label=method,color=color)
            axs[1,col].plot(x,[float(r['true_gap']) for r in a],color=color)
        axs[0,col].set_title('Fixed plate' if scenario=='wall' else 'Plate removed at 14 s')
        axs[0,col].set_ylabel('True forward speed (m/s)');axs[0,col].legend()
        axs[1,col].set_ylabel('True body clearance (m)');axs[1,col].set_xlabel('Navigation time (s)')
        axs[1,col].axhline(.1,color='black',ls=':',lw=1,label='configured reserve')
        axs[1,col].set_ylim(-.01,.8)
        for row in (0,1):axs[row,col].grid(alpha=.2)
    backends={r['backend'] for r in records}
    title=('First-order functional checks — NOT PID/PhysX or hardware' if backends=={'model'} else
           'Isaac Sim — firmware PID + EKF, one paired seed' if backends=={'isaac'} else
           'Forward Safety comparison — mixed backends, inspect records')
    fig.suptitle(title)
    fig.savefig(args.output/'forward_comparison.png',dpi=160);plt.close(fig)


if __name__=='__main__':main()
