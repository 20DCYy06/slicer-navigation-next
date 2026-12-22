"""Behavioral regression on isolated installed-node trials, after bench/score.py.

Require actual exit and arrival without consuming a full 15-second cycle on
unexecutable reverse steps. No assumption about the planner or route chosen.
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def read_trial(d):
    a=json.loads((d/'score.json').read_text())
    run=json.loads((d/'trial.json').read_text())
    t0=run['start']
    poses=np.loadtxt(d/'pose.csv',delimiter=',',ndmin=2)
    when=poses[:,0]-t0
    # Keep trials where the initial plan already went elsewhere. They do not
    # test escaping from the corridor, even when the final point was reached.
    x8=round(float(np.interp(8.,when,poses[:,1])),4)
    entered=not run['scene'].startswith('door') or (when[0]<=8.<=when[-1] and x8>=1.)
    commands=np.loadtxt(d/'body.csv',delimiter=',',ndmin=2)
    if np.any(np.diff(commands[:,0])<0):
        raise ValueError('out-of-order applied command')
    reverse=-np.dot(np.minimum(commands[:-1,1],0.),np.diff(commands[:,0]))
    # Count pronounced changes of direction across intervening stops as
    # well. This describes the output stream, not the cause of each turn.
    signs=np.sign(commands[np.abs(commands[:,2])>.05,2])
    switches=int(np.count_nonzero(np.diff(signs)))
    with (d/'status.csv').open() as f:
        backup=any('Backing out after a navigation spin' in line[2] for line in csv.reader(f))
    v=np.loadtxt(d/'planner.csv',delimiter=',',ndmin=2)
    if (d/'bands.csv').stat().st_size:
        bands=np.loadtxt(d/'bands.csv',delimiter=',',ndmin=2)
        if np.any(np.diff(v[:,0])<0) or np.any(np.diff(bands[:,0])<0):
            raise ValueError('out of order')
        # The local path header is stamped after the enclosing command started.
        i=np.searchsorted(v[:,0],bands[:,0],side='right')-1
        delta=bands[:,0]-v[i,0]
        valid=(i>=0)&(delta<=.25)
        late=int(np.count_nonzero((i>=0)&(delta>.25)))
        back=valid & (bands[:,2]<0) & (v[i,1]==0) & (v[i,2]==0)
        t=np.unique(v[i[back],0])
        spans=[s[-1]-s[0] for s in np.split(t,np.flatnonzero(np.diff(t)>.2)+1) if len(s)]
        peak=int(bands[:,1].max())
    else:
        t,spans,peak,late=[],[],0,0
    return dict(run=d.name,code=a['code'],arrived=a['success'],stop=a['stopped'],contact=a['contact'],
                clearance=a['clearance'],error=a['truth_error'],distance=a['distance'],elapsed=a['elapsed'],
                turn=a['turn'],interior=a['idle_interior'],peak=peak,zero_back=len(t),
                entered=bool(entered),x8=x8,back_m=round(abs(float(reverse)),4),backup=backup,
                longest_s=round(max(spans,default=0.),3),zero_back_s=round(sum(spans),3),
                switches=switches,late_paths=late)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('trials',nargs='+',type=Path)
    p.add_argument('--out',type=Path)
    p.add_argument('--assert-escape',action='store_true')
    args=p.parse_args()
    rows=[read_trial(d) for d in args.trials]
    for r in rows:
        print(*r.values(),flush=True)
    if args.out:
        with args.out.open('w',newline='') as f:
            w=csv.DictWriter(f,rows[0].keys(),lineterminator='\n')
            w.writeheader()
            w.writerows(rows)
    if args.assert_escape:
        for d,r in zip(args.trials,rows):
            assert r['entered'],('did not enter before closure',r)
            assert r['arrived'] and r['stop'] and not r['contact'],r
            scene=json.loads((d/'trial.json').read_text())['scene']
            if scene.startswith('door'):
                assert not r['backup'] and not r['back_m'],('unneeded backup in a turnable aisle',r)
            if scene in ('door_reopen','door_delayed'):
                # A direct passage became available while waiting, with no
                # final heading requirement. Penalize a full turn in place.
                assert r['turn']<2*np.pi,('extra rotation after reopening',r)
            # Experiment criterion only. The longest recovered field transient
            # under the same request was 2.10 s. Allow two more plan intervals.
            assert r['longest_s']<4.2,('prolonged reverse requests',r)
