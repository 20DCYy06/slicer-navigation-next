"""Offline geometry and continuity audit. Does not use navigation's costmap or footprint checker."""
import csv,sys,json,math
from pathlib import Path
import numpy as np
from world import scene
def array(d,k):
    return np.loadtxt(d/(k+'.csv'),delimiter=',',ndmin=2)
def rows(d,k):
    with (d/(k+'.csv')).open()as f:return list(csv.reader(f))
def clearance(pose,boxes,rear=-.175,front=.115):
    # Exact rectangle distances at each pose. For intersecting boxes, report signed SAT depth.
    _,x,y,a=pose.T
    s,c=np.sin(a),np.cos(a)
    mid=(rear+front)*.5
    x=x+mid*c;y=y+mid*s
    w,h=(front-rear)*.5,.18
    u,v=abs(c),abs(s)
    best=math.inf
    for x1,y1,x2,y2 in boxes:
        bx,by=(x2-x1)/2,(y2-y1)/2
        dx=(x2+x1)/2-x;dy=(y2+y1)/2-y
        f=dx*c+dy*s;l=dy*c-dx*s
        sep=np.maximum.reduce([abs(dx)-bx-w*u-h*v,abs(dy)-by-h*u-w*v,abs(f)-w-bx*u-by*v,abs(l)-h-by*u-bx*v])
        if sep.min()<=0:best=min(best,float(sep.min()));continue
        if sep.min()>best:continue
        for i,j in ((1,1),(-1,1),(1,-1),(-1,-1)):
            best=min(best,float(np.min(np.hypot(np.maximum(abs(dx+i*w*c-j*h*s)-bx,0),np.maximum(abs(dy+i*w*s+j*h*c)-by,0)))))
            best=min(best,float(np.min(np.hypot(np.maximum(abs(f+i*bx*c+j*by*s)-w,0),np.maximum(abs(l-i*bx*s+j*by*c)-h,0)))))
    return best

def distances(pose,name,appear=None):
    # The simulated driver/plant uses unwrapped yaw. Refine translation+rotation so
    # a point of the hull moves <=2mm between samples, and include reveal boundaries.
    delta=np.diff(pose,axis=0)
    step=np.maximum(1,np.ceil((np.hypot(delta[:,1],delta[:,2])+.26*abs(delta[:,3]))/.002).astype(int))
    t=np.concatenate([np.linspace(q[0],q[0]+dq[0],n,endpoint=False) for q,dq,n in zip(pose,delta,step)]+[pose[-1:,0]])
    if name=='board':t=np.unique(np.r_[t,[z for z in (3.3,6.-1.e-6) if t[0]<=z<=t[-1]]])
    if appear is not None:t=np.unique(np.r_[t,[z for z in (appear,appear+3.5-1.e-6) if t[0]<=z<=t[-1]]])
    z=np.column_stack([t]+[np.interp(t,pose[:,0],col) for col in pose.T[1:]])
    groups={}
    for i,tm in enumerate(t):groups.setdefault(tuple(scene(name,tm,appear)),[]).append(i)
    return [min(clearance(z[idx],boxes,*fp)for boxes,idx in groups.items())for fp in [(-.165,.115),(-.175,.105),(-.175,.115)]]

def stats(d):
    a=json.loads((d/'trial.json').read_text())
    pose=array(d,'pose');body=array(d,'body')
    for x in [pose,body]:x[:,0]-=a['start']
    pose=pose[pose[:,0]>=0];body=body[body[:,0]>=0]
    p=np.diff(pose,axis=0)
    dt=p[:,0];dr=np.hypot(*p[:,1:3].T);dy=abs(p[:,3])
    active=(dr>.01*dt)|(dy>.05*dt)
    t=pose[:-1,0]
    q=np.flatnonzero(active)
    if q.size:
        i,j=q[0],q[-1]+1
        init=t[i];dwell=a['elapsed']-pose[j,0]
        mid=dt[i:j][~active[i:j]].sum()
        pauses=int(sum(t[k]-t[m]-dt[m]>=.25 for m,k in zip(q,q[1:])if k>m+1))
    else:init=mid=dwell=pauses=None
    guards=rows(d,'guard');guard=[float(row[-1]) for row in guards if row[-1] not in ('','nan')]
    ages=[float(r[0])-float(r[3]) for r in guards if r[3]]
    hard=sum('HARD_STOP'in row[1] for row in guards)
    statuses=rows(d,'status')
    trials=[row[2] for row in statuses if 'Retrying' in row[2]]
    gap=np.diff(body[:,0])
    err=np.linalg.norm(np.array(a['target'][:2])-pose[-1,1:3])
    yaw=None if len(a['target'])<3 else abs(math.remainder(a['target'][2]-pose[-1,3],math.tau))
    sm,old,union=distances(pose,a['scene'],a.get('appear'))
    residual_ok=err<=.20 and (yaw is None or yaw<=.2)
    collision=union<=0
    speed=abs(body[:,1])+.16*abs(body[:,2])+.32*body[:,2]**2
    result=dict(label=d.name,scene=a['scene'],code=a['code'],stopped=a['stopped'],truth_error=err,yaw_error=yaw,
        success=bool(a['code']==0 and a['stopped'] and residual_ok and union>.001),contact=bool(collision),
        clearance=union,current_hull=sm,old_hull=old,distance=dr.sum(),turn=dy.sum(),elapsed=a['elapsed'],
        mean_speed=dr.sum()/a['elapsed'],idle_start=init,idle_interior=mid,dwell=dwell,pauses=pauses,
        attempts_seen=len(set(t[:23]for t in trials)),hard=hard,cmd_ms95=np.percentile(gap,95)*1000,cmd_gap_max=gap.max(),peak_budget=speed.max(),
        grid_age_ms95=np.percentile(ages,95)*1000 if ages else None,
        guard_ms95=np.percentile(guard,95) if guard else None,reason=a['reason'])
    return {k:round(float(v),5) if isinstance(v,(float,np.floating))else v for k,v in result.items()}
if __name__=='__main__':
    for arg in sys.argv[1:]:
        d=Path(arg)
        if not (d/'finished').exists():continue
        report=stats(d)
        (d/'score.json').write_text(json.dumps(report,indent=2))
        print(' '.join(str(report[k])for k in ('label','code','success','distance','elapsed','turn','idle_interior','pauses','clearance','hard','cmd_ms95','guard_ms95','attempts_seen')),flush=True)
