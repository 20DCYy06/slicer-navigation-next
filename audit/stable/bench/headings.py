"""Compare the first global chord and the actual first stopped yaw, not a simulated correction."""
from pathlib import Path
import numpy as np
import json,sys,math,csv

def tangent(poses,span=.15):
    last=None
    for p in poses[1:]:
        dx=p[0]-poses[0][0];dy=p[1]-poses[0][1]
        if math.hypot(dx,dy)>=.02:last=math.degrees(math.atan2(dy,dx))
        if math.hypot(dx,dy)>=span:break
    return last

def analyze(d):
    trial=json.loads((d/'trial.json').read_text())
    first=trial['start']
    plans=json.loads((d/'plans.json').read_text())
    x,y=trial['target'][:2]
    t,X,Y,A=np.loadtxt(d/'pose.csv',delimiter=',').T
    status=list(csv.reader((d/'status.csv').open()))
    stamped=[float(row[0]) for row in status if row[2]=='Confirming measured stop after initial turn']
    first_stop=next((tt for tt,nn in zip(stamped,stamped[1:]+[math.inf]) if nn>tt+.25),None)
    heading=math.degrees(math.atan2(y,x))
    yaw=None if first_stop is None else math.degrees(np.interp(first_stop,t,np.unwrap(A)))
    cte=abs(-X*y+Y*x)/math.hypot(x,y) if math.hypot(x,y)>0 else []
    slop=math.degrees(np.abs(np.diff(np.unwrap(A))).sum())
    a=dict(target=heading, n_plans=len(plans), first15=tangent(plans[0][3]) if plans else None,
           first40=tangent(plans[0][3],.4) if plans else None, motion_start_yaw=yaw,
           max_abs_cte=max(cte,default=None), rotation=slop, elapsed=trial['elapsed'], result=trial['code'])
    return {k:round(float(val),4) if isinstance(val,(float,np.floating))else val for k,val in a.items()}

if __name__=='__main__':
    for p in sys.argv[1:]:
        d=Path(p)
        if not (d/'finished').is_file():continue
        vals=analyze(d)
        print(d.name,*vals.values())
        (d/'headings.json').write_text(json.dumps(vals,indent=2,allow_nan=False)+'\n')
