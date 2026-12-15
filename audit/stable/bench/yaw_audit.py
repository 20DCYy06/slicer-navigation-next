"""First stopped turn in ROS1 mock runs. Timing postprocessing only."""
import csv,sys,json
from pathlib import Path
import math
from itertools import groupby
import numpy as np
from slicer_navigation.relative_motion import initial_path_yaw

def measure(d):
    with (d/'status.csv').open() as f:
        changes=[(list(group),reason) for reason,group in groupby(csv.reader(f), key=lambda r:r[2])]
    turned=[g for g,label in changes if label=='Confirming measured stop after initial turn']
    plans=json.loads((d/'plans.json').read_text())
    if not turned or not plans: return
    trial=json.loads((d/'trial.json').read_text())
    nav=np.loadtxt(d/'nav.csv',delimiter=',',ndmin=2)
    start=nav[0,0]
    target=initial_path_yaw(plans[0][3])
    if target is None:return
    stop=float(turned[0][-1][0])
    zero=next(q[0] for q in nav if not q[1] and not q[2])
    def delta(k):
        sig=np.loadtxt(d/(k+'.csv'),delimiter=',')
        a,b=np.interp([start,stop],sig[:,0],np.unwrap(sig[:,-1]))
        return np.degrees(b-a)
    yaw,lio,rel=map(delta,('pose','lio_yaw','relative_yaw'))
    err=math.degrees(math.remainder(target-math.radians(yaw),math.tau))
    report=dict(goal_deg=math.degrees(target),truth_deg=yaw,lio_deg=lio,relative_deg=rel,
               error_deg=err,coast_deg=yaw-np.degrees(np.interp(zero,*np.loadtxt(d/'pose.csv',delimiter=',')[:,[0,3]].T)),
               preturns=len(turned),configuration_retries=sum('Planner configuration timed out' in s and 'Retrying' in s for _,s in changes),
               first_stop_s=stop-trial['start'],total_s=trial['elapsed'],code=trial['code'])
    return {k:(round(float(v),3)if isinstance(v,(np.floating,float)) else v)for k,v in report.items()}

if __name__=='__main__':
    for name in sys.argv[1:]:
        d=Path(name)
        if not (d/'finished').exists():continue
        stats=measure(d)
        if stats:
            print(d.name,*stats.values())
            (d/'yaw-audit.json').write_text(json.dumps(stats,indent=2)+'\n')
