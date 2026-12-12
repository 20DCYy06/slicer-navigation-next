"""Large-room exercise of the same observer and controller. Window paging exists only in the lab."""
import ctypes as ct
from dataclasses import replace
from pathlib import Path
import sys
import numpy as np
from exploration import Sensor,evaluate
import worlds

class Rolling(Sensor):
    def __init__(self,sim,lib,blind,vary):
        super().__init__(sim,lib.with_name('libpages.so'),blind,vary)
        # Simulator constructs its own planar scan. The mapper must be the only source.
        sim.observed.fill(-1)
        # Real surfaces for the ray caster, supplied to the synthetic plant only.
        w,h=worlds.FIELD_SIZE
        sim._obstacles=np.vstack((sim._obstacles,[(-.25,0.,0.,h),(w,w+.25,0.,h),
                                                   (0.,w,-.25,0.),(0.,w,h,h+.25)]))
        self.lib.new_cache.restype=ct.c_void_p
        self.lib.delete_cache.argtypes=[ct.c_void_p]
        self.lib.slide.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_double,ct.c_double]
        self.cache=self.lib.new_cache()
        self.global_now=None

    def observe(self,seq,stamp):
        sim=self.sim
        sim._expand()
        self.lib.slide(self.cache,self.state,*sim.pose[:2])
        super().observe(seq,stamp)
        x,y=np.rint((self.origin-[sim.x0,sim.y0])/.05).astype(int)
        assert x>=0 and y>=0 and np.allclose(self.origin,[sim.x0+.05*x,sim.y0+.05*y])
        if self.global_now is None or self.global_now.shape!=sim.observed.shape:
            self.global_now=np.full(sim.observed.shape,255,'u1')
        else:self.global_now.fill(255)
        belief=sim.observed.view('u1')
        # Current observations are local, old global beliefs remain world-aligned.
        self.global_now[y:y+200,x:x+200]=self.now
        belief[y:y+200,x:x+200]=self.plan
        self.plan=belief;self.now=self.global_now
        self.dims=sim.x0,sim.y0,.05

    def close(self):
        self.lib.delete_cache(self.cache)
        super().close()

if __name__=='__main__':
    cases={k:replace(w,xy_tol=.08) for k,w in {**worlds.WORLDS,**worlds.WORLDS_HOLDOUT}.items()}
    evaluate(Path('../loops')/sys.argv[1],sys.argv[2],cases,sys.argv[3:],limit=780.,sensor=Rolling)
