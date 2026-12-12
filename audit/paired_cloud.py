"""Matched original and body-registered near-field evidence. Offline only."""
from pathlib import Path
import ctypes as c
import sys
import numpy as np
from compare_grid import blocks
from rear_visibility import scans,livox,optical
from turn_replay import tasks,pose

def pack(lib,p,near_only=True):
    # Preselect a superset of the complete 50 cm + 3 cm search support.
    a=np.asarray(p,dtype='f4')
    d=np.einsum('ij,ij->i',a,a)
    q=np.ascontiguousarray(a[(d>0)&(d<(.531**2 if near_only else np.inf))])
    refused=np.empty(len(q),'u1')
    if lib.near_mask(q.ctypes.data,len(q),refused.ctypes.data):raise ValueError('native filter')
    return np.column_stack((q,refused))

def compute(root,field):
    folder=root/'paired'
    folder.mkdir(exist_ok=True)
    lib=c.CDLL(str(root/'bin/edge/cloud_probe.so'))
    lib.near_mask.argtypes=[c.c_void_p,c.c_uint,c.c_void_p]
    phases=tasks(field)
    # The lidar driver may publish in the previous 30 s block.
    prev={}
    dirs=blocks(root)
    for i,block in enumerate(dirs):
        dest=folder/(block.name+'.npz')
        if dest.exists():prev=None;continue
        if (root/'STOP').exists():return
        if prev is None:
            prev={t:(r,n,p) for t,r,n,p in livox(dirs[i-1]) if r>=int(block.name)-1}
        prev.update({t:(r,n,p) for t,r,n,p in livox(block)})
        times=[];transforms=[];rr=[];cc=[];off=[[0,0]]
        with np.load(block/'bag.npz') as bag:receipt=bag['observed_timing'][:,0]
        for j,(ts,tf,_,_,q) in enumerate(scans(block)):
            best=min(prev,key=lambda t:abs(ts-t))
            r,n,p=prev.pop(best)
            assert abs(ts-best)<5000000 and r<=receipt[j],(ts,best,r,receipt[j])
            gen=next((g for g,(a,b) in phases.items() if a<=receipt[j]<=b),0)
            times.append([ts,best-ts,n,len(q),gen,round((receipt[j]-r)*1e6)])
            transforms.append(pose(tf))
            rr.append(pack(lib,p))
            cc.append(pack(lib,optical(q,tf)))
            off.append([off[-1][0]+len(rr[-1]),off[-1][1]+len(cc[-1])])
        prev={t:v for t,v in prev.items() if v[0]>=int(block.name)+29}
        with dest.with_suffix('.tmp').open('wb') as f:
            np.savez(f,times=np.asarray(times,dtype='i8'),poses=np.asarray(transforms),
                     off=np.asarray(off),raw=np.concatenate(rr),reg=np.concatenate(cc))
        dest.with_suffix('.tmp').replace(dest)
        print(dest.name,len(rr),off[-1],flush=True)

def clouds(root):
    for block in blocks(root):
        with np.load(root/'paired'/(block.name+'.npz')) as a:
            times,poses,off,raw,reg=(a[k] for k in ('times','poses','off','raw','reg'))
        for i,record in enumerate(times):
            yield record,poses[i],raw[off[i,0]:off[i+1,0]],reg[off[i,1]:off[i+1,1]]

if __name__=='__main__':
    compute(*map(Path,sys.argv[1:]))
