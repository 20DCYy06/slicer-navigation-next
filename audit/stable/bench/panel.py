"""Align mock board events to the physical reveal, separating re-start and coasting."""
import csv
import json
import math
from pathlib import Path
import sys
import numpy as np


def summarize(d):
    trial = json.loads((d/'trial.json').read_text())
    if trial.get('appear') is None:
        return dict(trial=d.name, exposed=False)
    t0 = trial['start'] + trial['appear']
    face = dict(appear=2.30,late=2.15)[trial['scene']]
    def signal(label):
        a = np.loadtxt(d/(label+'.csv'),delimiter=',',ndmin=2)
        a[:,0] -= t0
        return a
    def first(a, mask, after=0):
        times = a[(a[:,0]>=after)&mask,0]
        return float(times[0]) if len(times) and times[0]<3.5 else None

    p,b = signal('pose'),signal('body')
    x,y,a = p[:,1:].T
    front = x + np.maximum(.115*np.cos(a),-.175*np.cos(a)) + .18*abs(np.sin(a))
    gap = face-front
    # Center crossing is equivalent to the first corner crossing only within the panel span.
    overlap=(abs(y)+.18*abs(np.cos(a))+.175*abs(np.sin(a)))<.80
    hit=first(p,overlap & (gap<=0))
    zero=first(b,(b[:,1]==0)&(b[:,2]==0))
    resume=first(b,(b[:,1]>.001)|(abs(b[:,2])>.001),zero) if zero is not None else None
    v=np.diff(x)/np.diff(p[:,0])
    def at(t0, t=p[:,0], val=gap):
        return None if t0 is None else float(np.interp(t0,t,val))
    report=dict(trial=d.name,exposed=True,bumper_gap=at(0),approach_v=at(0,p[1:,0],v),
                zero=zero,zero_gap=at(zero),resume=resume,resume_gap=at(resume),first_overlap=hit,
                max_body_period=float(np.max(np.diff(b[:,0]))))
    if (d/'panel.csv').exists() and (d/'panel.csv').stat().st_size:
        panel,laser = signal('panel'),signal('returns')
        marked=first(panel,panel[:,5]>0)
        missing=first(panel,panel[:,5]==0,marked) if marked is not None else None
        seen=first(laser,(laser[:,5]>0)&(laser[:,6]<1.5))
        lost=first(laser,laser[:,5]==0,seen) if seen is not None else None
        report.update(marked=marked,missing=missing,missing_gap=at(missing),seen=seen,lost=lost,
                      map_dt=float(np.median(np.diff(panel[:,0]))))
    return {k:round(v,4) if isinstance(v,float)else v for k,v in report.items()}


if __name__=='__main__':
    for name in sys.argv[1:]:
        d=Path(name)
        if (d/'finished').exists():
            report=summarize(d)
            (d/'timing.json').write_text(json.dumps(report,indent=2))
            print(' '.join(str(report.get(k,'-')) for k in ('trial','bumper_gap','approach_v','map_dt','seen','marked','lost','missing','zero','zero_gap','resume','resume_gap','first_overlap')))
