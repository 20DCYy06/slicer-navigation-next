"""Paired angular changes on common stamp windows. IMU and relative EKF are not independent."""
from pathlib import Path
import json
import numpy as np

root=Path(__file__).resolve().parent
def summarize(name):
    with np.load(name) as arr:
        members={key:arr[key] for key in ('lio','relative','gyro','body') if key in arr}
        source=str(arr['bag_path'])
    lio,raw=members['lio'],members['gyro']
    t0=max(x[0,0]for x in members.values())
    t1=min(x[-1,0]for x in members.values())
    assert all(np.all(np.diff(x[:,0])>=0) for x in members.values()) and t1-t0>1
    def delta(signal,a,b,idx=4):
        y=np.interp([a,b],signal[:,0],np.unwrap(signal[:,idx]))
        return float(np.degrees(y[1]-y[0]))
    def integrated(a,b):
        t=np.r_[a,raw[(raw[:,0]>a)&(raw[:,0]<b),0],b]
        return float(np.degrees(np.trapz(np.interp(t,raw[:,0],raw[:,4]),t)))
    report=dict(source='/'.join(source.split('/')[-3:]),duration=t1-t0,gyro_deg=integrated(t0,t1),
                lio_deg=delta(lio,t0,t1),max_gap_s={k:float(np.max(np.diff(x[:,0])))for k,x in members.items()})
    report['gyro_minus_lio_dps']=(report['gyro_deg']-report['lio_deg'])/(t1-t0)
    if 'relative' in members:
        rel=members['relative']
        report['relative_deg']=delta(rel,t0,t1)
        report['relative_minus_lio_dps']=(report['relative_deg']-report['lio_deg'])/(t1-t0)
    # Non-overlapping one-second windows with negligible LIO drift and zero commands if recorded.
    quiet=[]
    for a in np.arange(t0,t1-1.,1.):
        b=a+1.
        q=lio[(lio[:,0]>=a)&(lio[:,0]<=b)]
        if len(q)<8 or np.linalg.norm(np.ptp(q[:,2:4],axis=0))>.01 or np.degrees(np.ptp(np.unwrap(q[:,4])))>.5:continue
        if 'body' in members:
            cmd=members['body']
            f=cmd[(cmd[:,0]>=a)&(cmd[:,0]<=b),2:]
            if len(f)<15 or np.max(abs(f))>.001:continue
        z=raw[(raw[:,0]>=a)&(raw[:,0]<=b)]
        if len(z)<160:continue
        quiet.append([delta(lio,a,b),integrated(a,b)]+([delta(rel,a,b)] if 'relative'in members else []))
    if quiet:
        report.update(quiet_seconds=len(quiet),quiet_median_dps=dict(zip(['lio','gyro','relative'],np.median(quiet,axis=0).tolist())))
    return report

if __name__=='__main__':
    reports={}
    for f in sorted((root/'fixtures').glob('*.npz')):
        if '.part.' in f.name: continue
        a=reports[f.stem]=summarize(f)
        print(f.stem,' '.join(str(round(a[k],2)) if k in a else '-' for k in ('duration','lio_deg','relative_deg','gyro_deg','relative_minus_lio_dps','quiet_seconds')),*np.round(list(a.get('quiet_median_dps',{}).values()),2))
    (root/'heading.json').write_text(json.dumps(reports,indent=2)+'\n')
