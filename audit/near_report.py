"""Describe selected returns before map fusion; no inferred ground truth from future poses."""
from pathlib import Path
import csv,sys
import numpy as np
from paired_cloud import clouds
from turn_replay import lim,g

def classify(p,pose):
    # Same selection semantics as the 3-D extra-hit channel.
    x,y,z=(p[:,:3]+[.06,0,.115]).T
    r2=np.einsum('ij,ij->i',p[:,:3],p[:,:3])
    d=np.hypot(np.maximum(0,np.maximum(-.175-x,x-.105)),np.maximum(0,abs(y)-.18))
    z_ok=(z>=.05)&(z<=.50)
    distance=(r2<=.50**2)
    kept=z_ok&distance&(p[:,3]==0)
    ext=kept&(d>0)
    blocked=z_ok&distance&(p[:,3]!=0)&(d>0)
    X,Y,a=pose
    c,s=np.cos(a),np.sin(a)
    cells=np.column_stack((X+x*c-y*s,Y+x*s+y*c))
    cells=np.floor(cells/.05).astype(int)
    def cellset(m):
        return set(map(tuple,cells[m]))
    n=np.count_nonzero
    return dict(self_pass=n(kept&(d==0)),external=n(ext),rejected=n(blocked),
                under30=n(ext&(r2<=.30**2)),close=n(ext&(d<.07)),
                over30close=n(ext&(d<.07)&(r2>.30**2))),[
        cellset(mask) for mask in (ext,ext&(r2>.30**2),blocked)]

def report(root):
    results=[]
    for sample,pose,a,b in clouds(root):
        stamp,dt,pred,actual,gen,lag=sample
        row=dict(ns=stamp,clock_ns=dt,size_error=actual-pred,task=gen,lag_us=lag)
        overlaps=g._cell_overlap_test(g._grid_footprint(pose,lim.footprint,dict(resolution=.05,origin=(0.,0.,0.))))
        sets=[]
        for label,p in (('raw',a),('registered',b)):
            values,(seen,far,dropped)=classify(p,pose)
            values.update(cells=len(seen),touch=sum(overlaps(*k) for k in seen),
                          touch_over30=sum(overlaps(*k) for k in far),
                          blocked_touch=sum(overlaps(*k) for k in dropped-seen))
            row.update({label+'_'+k:v for k,v in values.items()})
            sets.append(seen)
        row['common_cells']=len(sets[0]&sets[1])
        results.append(row)
    with (root/'paired/summary.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=results[0].keys())
        w.writeheader();w.writerows(results)
    print(len(results),'max time error ns',max(abs(r['clock_ns']) for r in results),
          'count mismatches',sum(r['size_error']!=0 for r in results))
    names=list(results[0].keys())[5:]
    print(names)
    for gen in (-1,*range(7)):
        x=np.array([[r[k] for k in names] for r in results if gen==-1 or r['task']==gen])
        print(gen,len(x),np.count_nonzero(x,axis=0).tolist(),x.sum(axis=0).tolist())
if __name__=='__main__':report(Path(sys.argv[1]))
