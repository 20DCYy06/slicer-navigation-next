"""Assess recorded scan stalls and zero-rate transitions. No ROS node, no feedback to replay."""
import json
import csv
from pathlib import Path
import numpy as np

root = Path(__file__).resolve().parent

def rows(d, topic):
    with (d / (topic+'.csv')).open() as f:
        return list(csv.reader(f))

def read(d, topic):
    return np.loadtxt(d/(topic+'.csv'), delimiter=',', ndmin=2)

def integrate(m, t0, t1, col=2):
    t = np.r_[t0, m[(m[:,0] > t0) & (m[:,0] < t1),0], t1]
    if t0 < m[0,0] or t1 > m[-1,0] or np.max(np.diff(t)) > .20:
        return None
    return float(np.trapz(np.abs(np.interp(t, m[:,0], m[:,col])), t))

def stalled(d, cmd, m, pose, lio):
    scan = read(d,'scan')
    results = rows(d,'result')
    base = rows(d, 'base_status')
    for i in np.flatnonzero(np.diff(scan[:,1]) > .5):
        t, seen = scan[i,:2]
        end = scan[i+1,1]
        active = cmd[(cmd[:,0] >= seen-.15) & (cmd[:,0] <= seen)]
        if not len(active) or np.max(abs(active[-1,2:])) < .01:
            continue
        zero = next((q[0] for q in cmd if seen < q[0] < end and not np.any(q[2:])), None)
        slow = next((q[0] for q in m if zero and zero < q[0] < end and abs(q[2]) <= .01 and abs(q[3]) <= .05),None)
        stopped = next((float(q[0]) for q in base if slow and slow < float(q[0]) < end and q[7]=='1'),None)
        obs = dict(bag=d.name, last_header=t, last_receipt=seen, next_receipt=end, receipt_gap=end-seen,
                   source_gap=scan[i+1,0]-t, speed=np.interp(seen,m[:,0],m[:,2]))
        for name,a in [('scan',scan),('lio',lio),('odom',pose),('mcu',m),('cmd',cmd)]:
            # Longest part of this interval with no arrivals. Both edges clipped to scan stall.
            ts=a[(a[:,1]>seen)&(a[:,1]<end),1]
            obs[name+'_pause']=np.max(np.diff(np.r_[seen,ts,end]))
        for name,q in [('zero',zero),('first_slow',slow),('stopped',stopped)]:
            if q is None: continue
            obs[name+'_after_header']=q-t
            obs[name+'_after_receipt']=q-seen
            obs[name+'_from_header_m']=integrate(m,t,q)
        if stopped is not None:
            obs['after_zero_m']=integrate(m,zero,stopped)
            obs['lio_net_m']=np.linalg.norm([np.interp(stopped,lio[:,0],u)-np.interp(t,lio[:,0],u) for u in lio[:,2:4].T])
        fresh=next((q[1] for q in scan[i+1:] if 0 <= q[1]-q[0] < .50), None)
        obs['fresh_receipt']=fresh
        follow = next((q for q in results if float(q[0]) >= seen),None)
        if follow:obs.update(result_stamp=float(follow[0]),code=int(follow[3]),reason=follow[6])
        yield obs

def turns(d, cmd, m, pose, lio):
    if not (d/'nav_velocity.csv').is_file():return
    a=read(d,'nav_velocity')
    idx=np.flatnonzero((abs(a[:,2])<1e-6)&(abs(abs(a[:,3])-.60)<1e-5))
    if not len(idx): return
    for run in np.split(idx,np.flatnonzero((np.diff(idx)>1)|(np.diff(a[idx,0])>.15)|(abs(np.diff(a[idx,3]))>.01))+1):
        i,j=run[0],run[-1]+1
        if j==len(a) or j-i<4 or not np.all(a[j,2:]==0.) or a[j,0]-a[j-1,0]>.1:continue
        s,t=a[[i,j],0]
        tail=a[(a[:,0]>=t)&(a[:,0]<t+1.)]
        if not len(tail) or np.max(abs(tail[:,2:]))>1e-5 or tail[-1,0]<t+.80:continue
        z=np.sign(a[i,3])
        body=cmd[(cmd[:,0]>s)&(cmd[:,0]<t+1.)]
        if not len(body) or np.max(abs(body[:,2]))>.005:continue
        obs=dict(bag=d.name,start=s,zero=t,duration=t-s,direction=int(z),
                 peak_target=np.max(z*body[:,3]),omega=z*np.interp(t,m[:,0],m[:,3]))
        for key,x in [('odom',pose),('lio',lio)]:
            if x[0,0] > s or x[-1,0] < t+1.:continue
            p=x[(x[:,0]>=s-.15)&(x[:,0]<t+1.15)]
            if len(p)<4 or np.max(np.diff(p[:,0]))>.23: continue
            # Cross-check with two pose streams. Neither one is the private relative odometer.
            first,release,settle = np.interp([s,t,t+1.], p[:,0],np.unwrap(p[:,4]))
            obs[key+'_turn_deg']=np.degrees(z*(settle-first))
            obs[key+'_coast_deg']=np.degrees(z*(settle-release))
            obs[key+'_yaw_rate']=z*np.diff(np.interp([t-.10,t],p[:,0],np.unwrap(p[:,4])))[0]/.10
        obs['mcu_coast_rad']=integrate(m,t,t+1.,3)
        yield obs

if __name__ == '__main__':
    summary={'scan_stalls':[],'turns':[]}
    for d in sorted((root/'observed').iterdir()):
        inputs=[read(d,k) for k in ('body_velocity','mcu_feedback','odom','lio_odom')]
        assert all(np.all(np.diff(x[:,0])>0) for x in inputs),d
        summary['scan_stalls'].extend(stalled(d,*inputs))
        summary['turns'].extend(turns(d,*inputs))
    for name,items in summary.items():
        for r in items:
            print(name,r['bag'][:15],' '.join(str(round(r[k],3)) if r.get(k) is not None else '-' for k in
                (('last_receipt','receipt_gap','speed','zero_after_receipt','first_slow_after_receipt','stopped_after_receipt','zero_from_header_m','stopped_from_header_m','lio_net_m','fresh_receipt','result_stamp') if name=='scan_stalls'
                 else ('start','duration','direction','peak_target','omega','odom_turn_deg','odom_coast_deg','lio_coast_deg','mcu_coast_rad'))))
    (root/'field_events.json').write_text(json.dumps(summary,indent=2)+'\n')
