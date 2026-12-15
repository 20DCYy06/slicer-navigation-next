"""Compare motion across real delivery stalls and healthy sections, always relative to segment start."""
import json,sys,math,subprocess,io
from pathlib import Path
import numpy as np

names=['vx','wheel','mcu','mcu_yaw','body']
def value(a):return np.arctan2(np.sin(a),np.cos(a))
def interp(p,t):
    return np.stack([np.interp(t,p[:,0],np.unwrap(p[:,k]) if k==4 else p[:,k]) for k in (2,3,4)],axis=-1)
def change(p,t,u):
    a=interp(p,t);b=interp(p,u)
    x,y,yaw=np.moveaxis(b-a,-1,0);c,s=np.cos(a[...,2]),np.sin(a[...,2])
    return np.stack([x*c+y*s,y*c-x*s,value(yaw)],axis=-1)
def inputs(d):
    data=np.load(d/'ekf.npz')
    w=data['wheel'];body=np.loadtxt(d/'mcu_feedback.csv',delimiter=',')
    lio=np.loadtxt(d/'lio_odom.csv',delimiter=',')
    return w,body,lio,data['global_pose']
def replay(d,w,b,l):
    items=[(t,'W',v,0.,a,0.) for t,_,x,y,r,v,side,a,_ in w]
    items.extend((t,'B',v,0.,a,0.) for t,_,v,a,*rest in b)
    for i in range(1,len(l)):
        t,rx,x,y,yaw=l[i,:5];t0,r0,x0,y0,yaw0=l[i-1,:5]
        dt=t-t0
        # Omit backlogged LIO, do not use a future return as an observation.
        if not (.02<=dt<=.25 and rx-t<=.50 and r0-t0<=.50):continue
        a=value(yaw-yaw0);c,s=math.cos(yaw0+a/2),math.sin(yaw0+a/2)
        vx=((x-x0)*c+(y-y0)*s)/dt
        vy=((y-y0)*c-(x-x0)*s)/dt
        items.append((t0+.5*dt,'L',vx,vy,a/dt,dt))
    text=''.join('%.9f %s %.10f %.10f %.10f %.9f\n'%q for q in sorted(items))
    result=subprocess.run(['./velocity_replay'],input=text.encode(),stdout=subprocess.PIPE,check=True)
    out=np.loadtxt(io.BytesIO(result.stdout))
    assert len(out)==len(w) and out.shape[1]==1+6*len(names)
    return {name:np.c_[out[:,0],out[:,0],out[:,1+6*i:1+6*(i+1)]]for i,name in enumerate(names)}
def numbers(a):
    return np.round(a,4).tolist()
def gaps(l):
    u=np.where(np.diff(l[:,1])>.5)[0]
    for i in u:
        k=np.flatnonzero((l[:,1]>=l[i+1,1])&(l[:,1]-l[:,0]<=.5))
        if len(k):yield l[i,0],l[k[0],1],l[i+1,1]-l[i,1]
def summarize(d):
    w,b,l,g=inputs(d)
    methods={'recorded':g,**replay(d,w,b,l)}
    result=dict(healthy={},interruptions=[],angles={})
    start=max(l[0,0],g[0,0],w[0,0],b[0,0])+1.
    stop=min(l[-1,0],g[-1,0],w[-1,0],b[-1,0])
    good=np.arange(start,stop-5.,5.)
    for t0,t1,duration in gaps(l):
        good=good[(good+5<t0-.2)|(good>t1+.5)]
        if duration<2 or t1+.5>stop or t0-.1<start:continue
        t,u=t0-.1,t1+.5
        ref=change(l,t,u)
        rows={}
        for name,p in {'lio':l,**methods}.items():
            a=change(p,t,u)
            rows[name]=numbers([np.linalg.norm(a[:2]),np.degrees(a[2]),np.linalg.norm(a[:2]-ref[:2]),np.degrees(value(a[2]-ref[2]))])
        result['interruptions'].append(dict(start=round(t0,3),delivery_gap=round(duration,3),fresh=round(t1,3),measurements=rows))
    result['healthy_samples']=len(good)
    ref=change(l,good,good+5)
    for name,p in methods.items():
        err=change(p,good,good+5)-ref
        xy=np.linalg.norm(err[:,:2],axis=1)
        yaw=abs(np.degrees(value(err[:,2])))
        result['healthy'][name]=numbers([np.median(xy),np.percentile(xy,95),np.median(yaw),np.percentile(yaw,95)])
    # Non-overlapping 0.6 s windows. Do not calibrate a slip factor from these.
    tt=np.arange(start,stop-.6,.6)
    for t0,t1,_ in gaps(l):tt=tt[(tt+.6<t0-.2)|(tt>t1+.5)]
    angle=change(l,tt,tt+.6)[:,2]
    def integral(p,j):
        t=p[:,0];area=np.cumsum(np.diff(t,prepend=t[0])*p[:,j])
        return np.interp(tt+.6,t,area)-np.interp(tt,t,area)
    wheel=integral(w,7);mcu=integral(b,3);v=abs(integral(w,5))/.6
    for key,choose in [('turn',v<.03),('arc',v>.08)]:
        ix=(abs(angle)>.08)&choose
        if not np.any(ix):continue
        result['angles'][key]=dict(n=int(ix.sum()),wheel=numbers(np.percentile(wheel[ix]/angle[ix],[5,50,95])),
            mcu=numbers(np.percentile(mcu[ix]/angle[ix],[5,50,95])))
    return result

if __name__=='__main__':
    for d in reversed(sorted(Path('../observed').glob('*/'))):
        dst=Path(d.name+'.json')
        if dst.exists():continue
        if Path('../../STOP').is_file():break
        q=summarize(d)
        dst.with_suffix('.part').write_text(json.dumps(q,indent=2)+'\n')
        dst.with_suffix('.part').replace(dst)
        print(d.name,q['healthy_samples'],len(q['interruptions']),flush=True)
