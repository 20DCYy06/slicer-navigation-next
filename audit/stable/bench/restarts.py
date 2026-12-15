"""Summarize a zero command at hard stops and the next command. No interpolation to infer stops."""
import csv
import json
from pathlib import Path
import sys

import numpy as np


def events(directory):
    field=(directory/'base_status.csv').is_file()
    name='base_status' if field else 'base'
    with (directory/(name+'.csv')).open() as f:
        statuses=list(csv.reader(f))
    if field:
        period=np.loadtxt(directory/'body_velocity.csv',delimiter=',')
        body=period[:,[0,2,3]]
        actual=np.loadtxt(directory/'mcu_feedback.csv',delimiter=',')[:,[0,2,3]]
        # Only known fresh feedback, identified by the distinct tick at extraction.
    else:
        body=np.loadtxt(directory/'body.csv',delimiter=',')
        p=np.loadtxt(directory/'pose.csv',delimiter=',')
        dt=np.diff(p[:,0])
        actual=np.c_[p[1:,0],np.hypot(*np.diff(p[:,1:3],axis=0).T)/dt,np.diff(p[:,3])/dt]
    since=float('-inf')
    start=0. if field else json.loads((directory/'trial.json').read_text())['start']
    for row in statuses:
        t=float(row[0])
        if t<since or not row[-1].startswith('HARD_STOP'):continue
        j=np.searchsorted(body[:,0],t-1.e-6)
        if j>=len(body) or abs(body[j,0]-t)>.010 or np.any(body[j,1:]):continue
        ns=np.flatnonzero(np.any(abs(body[j+1:,1:])>.001,axis=1))
        since=body[j+1+ns[0],0] if len(ns) else float('inf')
        def previous_feedback(a):
            idx=np.searchsorted(actual[:,0],a,side='right')-1
            if idx>=0 and a-actual[idx,0]<.2:return actual[idx,1:].round(4).tolist()
        before=previous_feedback(t)
        after=previous_feedback(since)
        speedup=after is not None and (abs(after[0])>.01 or abs(after[1])>.05)
        quiet=any(t<=float(s[0])<=since and (s[7]=='1' if field else s[2:4]==['True','True']) for s in statuses)
        yield dict(at=round(t-start,4),reason=row[-1],before=before,after=after,quiet=quiet,
                   delay=round(since-t,4) if len(ns) else None,still_moving=speedup)


if __name__=='__main__':
    for arg in sys.argv[1:]:
        d=Path(arg)
        if not d.is_dir() or not ((d/'finished').exists() or (d/'base_status.csv').is_file()):continue
        rows=list(events(d))
        (d/'restarts.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
        soon=[e for e in rows if e['still_moving'] and e['delay']<2.]
        print(d.name[:36],len(rows),len(soon),[(e['at'],e['delay'],e['after']) for e in soon[:2]])
