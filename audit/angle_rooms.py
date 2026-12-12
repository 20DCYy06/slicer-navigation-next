"""Lab only. Repeat a measured angular pattern, no real distances, no map labels."""
from pathlib import Path
from dataclasses import replace
import sys,os
import numpy as np
from large_rooms import Rolling,worlds
from exploration import evaluate,rooms
from closed_loop import Sensor

from itertools import islice
from compare_grid import blocks
from rear_visibility import optical, scans

def pattern():
    # Before any of the six missions. Discard absolute poses and every measured range.
    bank=[]
    root=Path('../loops').resolve().parent
    for _,tf,_,_,cloud in islice(scans(blocks(root)[0]),100):
        p=optical(cloud,tf)
        r=np.hypot(p[:,0],p[:,1])
        use=(r>1e-4)&np.isfinite(p).all(1)
        bank.append((p[use]/r[use,None]).astype('f4'))
    return bank

class Angles:
    minimum_range=.30  # Synthetic visibility bound only. FAST-LIO is never reconfigured.
    def __init__(self,sim,lib,blind,vary):
        super().__init__(sim,lib,blind,vary)
        self.lo,self.hi=np.deg2rad([-180-blind[0],180-blind[1]])
        self.start=int(os.environ.get('START_RAYS','0'))
        self.warm=int(os.environ.get('WARM_FRAMES','0'))
        for k in range(self.warm):
            super().observe(k,(k-self.warm)*.1)

    def observe(self,seq,stamp):
        super().observe(seq+self.warm,stamp)

    def samples(self,seq,p,laser):
        u=bank[(seq+self.start)%len(bank)]
        a=np.arctan2(u[:,1],u[:,0])
        select=(a>self.lo)&(a<self.hi)
        a=a[select];u=u[select]
        slope=u[:,2]
        wall,_,_=self.sim.raycast(*laser,a.astype(float)+p[2])
        # Vertical walls, level ground, 2.5 m indoor ceiling.
        cover=np.where(slope>=0,2.5-.115,.115)/np.maximum(np.abs(slope),1e-9)
        r=np.minimum(wall,cover)
        xyz=u*r[:,None]
        d2=np.einsum('ij,ij->i',xyz,xyz)
        valid=(d2>self.minimum_range**2)&(d2<20.**2)
        return np.ascontiguousarray((xyz[valid]+[.06,0.,.115]),'f4')

class Floor(Angles,Rolling):pass
class Small(Angles,Sensor):pass
bank=pattern()
if __name__=='__main__':
    cases={k:replace(w,xy_tol=.08) for k,w in {**worlds.WORLDS,**worlds.WORLDS_HOLDOUT}.items()}
    local=rooms()
    names=sys.argv[3:]
    if all(k in local for k in names):cases,sensor=local,Small
    else:sensor=Floor
    evaluate(Path('../loops')/sys.argv[1],sys.argv[2],cases,names,
             limit=780. if sensor is Floor else 250.,sensor=sensor)
