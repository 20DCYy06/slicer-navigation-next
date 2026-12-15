"""Repeat one axis-aligned wall at subcell phases. All returns are finite."""
import numpy as np
from pathlib import Path
from prepare import frame

def fixed():
    m=np.zeros(1,dtype=frame)
    theta=-np.pi+np.arange(720)*np.pi/360.
    c=np.cos(theta)
    for i,(g,x) in enumerate((g,x) for g in range(5,121,5) for x in range(1,50,2)):
        d=.115+g*.001
        m['s'][0]=.1*i,x*.001+.00043,.0011,0.,-np.pi,np.pi/360.,.03,12.
        m['r'][0]=11.9
        m['r'][0,c>0]=np.minimum(11.9,d/c[c>0])
        yield m.copy()

if __name__=='__main__':
    target=Path('wall-phase')
    step=float(Path('cell_size_m').read_text()) if Path('cell_size_m').exists() else .05
    scans=np.concatenate(list(fixed()))
    if not target.with_suffix('.in').exists():
        scans.tofile(target.with_suffix('.in'))
    assert np.array_equal(np.fromfile(target.with_suffix('.in'),dtype=frame),scans)
    if target.with_suffix('.dat').exists():
        from prepare import layer
        g=np.fromfile(target.with_suffix('.dat'),dtype=layer).reshape((-1,4))
        # Check the actual hit column. Distant cells from earlier frames do not count.
        wall_x=scans["s"][:,1]+scans["r"][:,360]
        col=np.rint((wall_x-g["origin"][:,0,0])/step).astype(int)
        lethal=g["grid"][np.arange(len(scans)),:,31:34,col]==254
        n=lethal.any(axis=-1)
        print('gap_mm without_occupied_center_per_25_phases [stock finite split nofoot]')
        for h,p in zip(range(5,121,5),n.reshape(-1,25,4)):
            print(h,(~p).sum(0).tolist())
        assert not (~n[:,2:]).any()
