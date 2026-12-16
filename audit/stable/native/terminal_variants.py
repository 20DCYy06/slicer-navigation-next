"""Change only the polyline tail, keeping the requested destination. For offline probes."""
from pathlib import Path
import numpy as np

def variants(q):
    yield 'raw', q
    # Consecutive zero-length segments have no heading.
    p = q[np.r_[np.linalg.norm(np.diff(q, axis=0), axis=1)>1e-8,True]]
    if len(p) < 2:
        raise ValueError('zero extent')
    yield 'unique', p
    # Ablations only. Replacing the corner or crossing to the exact point
    # can cut through a wall and would need geometric checking on a vehicle.
    yield 'exact', np.vstack((p[:-2],p[-1])) if len(p)>2 else p
    keep = np.linalg.norm(p[:-1]-p[-1],axis=1) >= .2
    keep[0] = True
    yield 'outer', np.vstack((p[:-1][keep],p[-1]))

if __name__=='__main__':
    with open('terminal.in','w') as dst:
        for line in Path('../terminal.in').read_text().splitlines():
            vals=line.split()
            for kind,p in variants(np.array(vals[8:],float).reshape(-1,2)):
                print(kind+'_'+vals[0], *vals[1:7], len(p), *p.ravel(),file=dst)
