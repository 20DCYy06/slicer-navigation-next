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
        # Ignore the simulator's scan and its goal-sized allocation. Only
        # virtual observations determine the origin and extent of this map.
        sim.observed = None
        self.whole = self.world0 = None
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
        self.lib.slide(self.cache,self.state,*self.sim.pose[:2])
        super().observe(seq,stamp)
        h, w = self.plan.shape
        if self.whole is None:
            self.world0 = self.origin.copy()
            self.whole = self.plan.copy()
        x, y = np.rint((self.origin-self.world0)/.05).astype(int)
        assert np.allclose(self.world0 + np.array([x,y])*.05, self.origin, rtol=0)
        rows, cols = self.whole.shape
        left, right = max(-x,0), max(x+w-cols,0)
        bottom, top = max(-y,0), max(y+h-rows,0)
        if left+right+bottom+top:
            self.whole = np.pad(self.whole, ((bottom,top),(left,right)), constant_values=255)
            self.world0 -= np.array([left,bottom])*.05
            x, y = x+left, y+bottom
        # Preserve the global belief outside this window, never the live hits.
        self.whole[y:y+h,x:x+w] = self.plan
        if self.global_now is None or self.global_now.shape != self.whole.shape:
            self.global_now = np.full_like(self.whole,255)
        else:
            self.global_now.fill(255)
        self.global_now[y:y+h,x:x+w] = self.now
        self.plan, self.now = self.whole, self.global_now
        self.dims = (*self.world0,.05)

    def close(self):
        self.lib.delete_cache(self.cache)
        super().close()

if __name__=='__main__':
    cases={k:replace(w,xy_tol=.08) for k,w in {**worlds.WORLDS,**worlds.WORLDS_HOLDOUT}.items()}
    evaluate(Path('../loops')/sys.argv[1],sys.argv[2],cases,sys.argv[3:],limit=780.,sensor=Rolling)
