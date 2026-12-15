"""Stage captured matching 720-beam scans for native single-update comparisons."""
from pathlib import Path
import numpy as np
from os import getenv
root=Path(__file__).resolve().parents[1]
frame=np.dtype([('s','f8',8),('r','f4',720)])
layer=np.dtype([('origin','f8',2),('grid','u1',(64,64))])
def prepare(p):
    with np.load(p) as data:
        if p.name=='laser.npz':
            import json
            config=json.loads((p.parent/'turn_sources.json').read_text())['scan']
            dt=data['stamps'];r=data['ranges']
            odom=np.loadtxt(p.parent/'odom.csv',delimiter=',')
            dest=root/'native'/p.parent.name
        else:
            config=[str(data['scan_frame']),*data['scan_params']]
            dt=data['scan'];r=data['scan_ranges']
            odom=data['odom'] if 'odom'in data else data['lio']
            dest=root/'native'/p.stem
    tmp=Path(str(dest)+'.in')
    if tmp.exists():return
    assert config[0]=='base_link' and r.shape[1]==720
    t=dt[:,0];q=odom
    # Pose at acquisition, analogous to interpolating TF at the header stamp.
    assert np.all(np.diff(q[:,0])>0)
    mask=(t>=q[0,0])&(t<=q[-1,0])
    t=t[mask];r=r[mask]
    out=np.empty(len(t),dtype=frame)
    out['s'][:,0]=t
    out['s'][:,1:4]=np.column_stack([np.interp(t,q[:,0],col)for col in (q[:,2],q[:,3],np.unwrap(q[:,4]))])
    out['s'][:,4:]=config[1:]
    out['r']=r
    tmp.with_suffix('.part').write_bytes(out.tobytes())
    tmp.with_suffix('.part').replace(tmp)
    print(dest.name,len(t))

if __name__=='__main__':
    for p in list(sorted((root/'fixtures').glob('*.npz')))+sorted((root/'observed').glob('*/laser.npz')):
        if (root.parent/'STOP').exists():break
        if not p.name.endswith('.part.npz'):prepare(p)
