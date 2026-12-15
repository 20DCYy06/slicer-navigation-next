"""Compare true body, map and odom after an artificial sensor interruption."""
import sys,json,math
from pathlib import Path
import numpy as np

def run(p):
    a=json.loads((p/'trial.json').read_text())
    cut=a['cut_s']
    def series(label):
        q=np.loadtxt(p/(label+'.csv'),delimiter=',')
        q[:,0]-=a['start']
        return q
    z=series('pose')
    b=series('body')
    t=b[:,0]
    after=(t>=cut)&(t<cut+a['drop_s'])
    on=(abs(b[:,1])>.0001)|(abs(b[:,2])>.0001)
    e=dict(revision=(p/'revision').read_text().strip(),code=a['code'],stopped=a['stopped'],reported=a['resid'],
           simulated=math.dist(a['target'][:2],a['truth'][:2]),elapsed=a['elapsed'],
           last_nonzero_during_dropout=float(max(t[on&after]-cut,default=0.)))
    for system in ['estimated','continuous']:
        q=series(system)
        times=q[:,0]; px,py,yaw=q[:,2:5].T
        x,y,r=[np.interp(times,z[:,0],c) for c in z[:,1:4].T]
        dyaw=np.degrees(np.arctan2(np.sin(r-yaw),np.cos(r-yaw)))
        xy=np.hypot(px-x,py-y)
        sel=[min(np.searchsorted(times,s),len(times)-1)for s in (cut,cut+a['drop_s']-.15,cut+a['drop_s']+.7,a['elapsed'])]
        out={}
        for i,key in zip(sel,['start','before_return','after_return','result']):
            if times[i] >= cut+a['drop_s']-.20 or key in ('start','result'):
                out[key]=dict(t=times[i],xy_delta=xy[i],yaw_delta_deg=dyaw[i],w=q[i,7])
        e[system]=out
    return json.loads(json.dumps(e),parse_float=lambda x:round(float(x),4))

if __name__=='__main__':
    for p in map(Path,sys.argv[1:]):
        if not (p/'finished').exists() or not (p/'estimated.csv').stat().st_size: continue
        q=run(p)
        (p/'dropout.json').write_text(json.dumps(q,indent=2))
        print(p.name,q['code'],q['reported'],q['simulated'],q['last_nonzero_during_dropout'],*[q[k]['result']['yaw_delta_deg']for k in ('estimated','continuous')])
