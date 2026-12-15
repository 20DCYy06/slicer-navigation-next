"""Fit one effective body command delay to completed turns, with a session held out."""
import numpy as np
from pathlib import Path
import json
from scipy.optimize import least_squares
root=Path(__file__).resolve().parents[1]

def segments():
    for d in sorted((root/'observed').glob('*')):
        items=[v for v in json.loads((root/'field_events.json').read_text())['turns'] if v['bag']==d.name]
        if not items:continue
        q=np.loadtxt(d/'lio_odom.csv',delimiter=',')
        b=np.loadtxt(d/'body_velocity.csv',delimiter=',')
        # Integral of the issued step changes. No interpolation of commands.
        acc=np.r_[0.,np.cumsum(b[:-1,3]*np.diff(b[:,0]))]
        def area(t,b=b,acc=acc):
            i=np.searchsorted(b[:,0],t,side='right')-1
            assert (i>=0).all()
            return acc[i]+(t-b[i,0])*b[i,3]
        for a in items:
            s,t=a['start'],a['zero']
            sel=(q[:,0]>=s-.12)&(q[:,0]<=t+1.2)
            p=q[sel];yaw=np.unwrap(p[:,4])
            if len(p)<5 or np.max(np.diff(p[:,0]))>.21 or p[0,0]<b[0,0]+.30 or p[-1,0]>b[-1,0]:continue
            yield dict(name=d.name, stamp=s, direction=a['direction'],duration=t-s, area=area,time=p[:,0],yaw=yaw-yaw[0],zero=t)

def error(params,seg):
    t=seg['time'];gain,delay=params
    y=seg['area'](t-delay)*gain
    return np.degrees(y-y[0]-seg['yaw'])

if __name__=='__main__':
    selected=list(segments())
    train=[s for s in selected if '063611' in s['name']]
    val=[s for s in selected if '063611' not in s['name']]
    def objective(params):
        return np.concatenate([error(params,s) for s in train])
    params=least_squares(objective,[1,.10],bounds=([.5,0],[1.5,.30]),loss='soft_l1').x
    report=dict(fit_gain=float(params[0]),delay_s=float(params[1]),training_records=len(train),holdout_records=len(val))
    print(report)
    def scores(arr,p):
        errors=[error(p,s) for s in arr]
        combined=np.concatenate(errors)
        coast=[e[-1]-np.interp(s['zero'],s['time'],e)for s,e in zip(arr,errors)]
        return dict(p95_abs_deg=float(np.percentile(abs(combined),95)),
                    max_abs_deg=float(np.max(abs(combined))),p95_coast_abs_deg=float(np.percentile(np.abs(coast),95)))
    for k,p in [('fit',params),('one_tick',[1,.05]),('two_ticks',[1,.10]),('slow',[1,.21])]:
        report[k]={tag:scores(arr,p) for tag,arr in [('train',train),('holdout',val)]}
        print(k,[[round(r,2) for r in v.values()]for v in report[k].values()])
    (root/'turn-fit.json').write_text(json.dumps(report,indent=2)+'\n')
