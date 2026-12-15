"""Exercise Guard on fixed inputs and compare optimized coverage against the scalar reference."""
import json, math, os, sys, time
from pathlib import Path
import numpy as np
import yaml
from slicer_base.motion_guard import MotionGuard, MotionLimits, _footprint_blockage
root=Path(__file__).resolve().parent
guard=MotionGuard(MotionLimits(yaml.safe_load((root/'preview/track.yaml').read_text())))
body=guard.limits.footprint
rng=np.random.default_rng(782)

def inputs(cell):
    # Each measurement uses views of the same signed occupancy grid.
    z=np.zeros((105,105),dtype='i1')
    m=dict(origin=(-52*cell,-52*cell,0.),resolution=cell,width=105,height=105,data=memoryview(z.ravel()))
    return z,m

def timings(step):
    z,grid=inputs(step)
    results={}
    for name in ('open','corridor','wall','inside'):
        z[:]=0
        width=int(.4/step)
        if name=='corridor':z[[52-width,52+width]]=100
        if name=='wall':z[:,52+width]=100
        if name=='inside':z[52,52]=-1
        obs=(.42,.01,.07);prev=(.44,0.)
        args=((.45,.02),prev,.05,(.01,.01,.05),obs,grid,1.)
        rows=[[],[]]
        for i in range(21):
            for j in (i%2,1-i%2):
                if j:grid['unsigned']=z.view('u1')
                else:grid.pop('unsigned',None)
                t=time.perf_counter()
                outcome=guard.command(*args)
                duration=(time.perf_counter()-t)*1000
                if i==0:base=outcome
                assert outcome==base
                if i:rows[j].append(duration)
        results[name]={'median_ms':np.median(rows,axis=1).round(3).tolist(),'p95_ms':np.percentile(rows,95,axis=1).round(3).tolist(),
                       'command':base}
    return results

def check():
    eq=0
    for step in (.025,.05):
        z,grid=inputs(step)
        for _ in range(2200):
            z[:]=0
            z.ravel()[rng.integers(z.size,size=70)]=rng.choice([-1,99,100],70)
            grid['origin']=(-52*step,-52*step,float(rng.uniform(-.15,.15)))
            inp=(*rng.uniform(-1.8,1.8,2),rng.uniform(-math.pi,math.pi))
            opts=[int(rng.choice([99,100])),bool(rng.integers(4)),bool(rng.integers(2))]
            ref=_footprint_blockage(inp,body,grid,*opts)
            grid['unsigned']=z.view('u1')
            out=_footprint_blockage(inp,body,grid,*opts)
            assert ref==out,(ref,out,inp,opts)
            grid.pop('unsigned');eq+=1
    return eq

if __name__=='__main__':
    print(json.dumps(dict(equivalent=check(),cost={s:timings(s)for s in (.025,.05)}),indent=2))
