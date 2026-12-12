"""Translate entire plant incl outer walls, keeping physical rays fixed."""
import os,sys,math
from pathlib import Path
from dataclasses import replace
import numpy as np
from angle_rooms import Floor,worlds,evaluate

class Phase(Floor):
    minimum_range=float(os.environ.get("SYNTHETIC_MIN_M",".30"))
    def __init__(self,sim,*args):
        sim.observed.fill(-1)
        self.offset=np.array(sim.world.start[:2])-[8.,15.]
        super().__init__(sim,*args)
    def samples(self,seq,p,laser):
        if not hasattr(self,'moved'):
            self.moved=True
            self.sim._obstacles[-4:]+=np.repeat(self.offset,2)
        return super().samples(seq,p,laser)
    def observe(self,seq,stamp):
        super().observe(seq,stamp)
        if seq==0:
            case=self.sim.world
            target=Path('../loops')/sys.argv[1]/'initial'
            target.mkdir(parents=True,exist_ok=True)
            np.savez_compressed(target/(case.name+'.npz'),plan=self.plan,now=self.now,start=case.start,dims=self.dims,goal=case.goal)
def scenario(dx,dy):
    src=worlds.WORLDS['soft_escape']
    name='offset_%02d_%02d'%(dx,dy)
    move=lambda p:(p[0]+dx/1000,p[1]+dy/1000,p[2])
    worlds._GEOMETRY[name]=worlds._GEOMETRY[src.name]+np.array([dx,dx,dy,dy])/1000
    return replace(src,name=name,start=move(src.start),goal=move(src.goal),xy_tol=.08)
if __name__=='__main__':
    cases={w.name:w for x in (0,25) for y in range(0,50,10) for w in [scenario(x,y)]}
    evaluate(Path('../loops')/sys.argv[1],sys.argv[2],cases,list(cases),limit=170.,sensor=Phase)
