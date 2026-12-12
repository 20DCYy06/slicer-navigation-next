"""Reconstruct archived near-field gen7/8 inputs without replaying onto a ROS graph."""
import itertools,sys,struct,shutil,subprocess
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

def frames(file):
    with file.open('rb') as f:
        while True:
            header=f.read(344)
            if not header:return
            stamp,*tr=struct.unpack('<Q42d',header)
            raw=bytearray()
            for _ in range(3):
                size=f.read(4)
                raw.extend(size)
                raw.extend(f.read(struct.unpack('<I',size)[0]))
            yield stamp,np.reshape(tr,(6,7)),raw

def prepare(root,gen,arch,file,seed):
    folder=root/gen;folder.mkdir(parents=True,exist_ok=True)
    path=folder/'inputs.bin'
    if path.exists():return path
    items=itertools.chain(itertools.islice(frames(seed),7),frames(file)) if seed else frames(file)
    stamps=[]
    with path.with_suffix('.tmp').open('wb') as f:
        for ns,p,msgs in items:
            if stamps and ns<=stamps[-1]:continue
            a,l=Rotation.from_quat(p[0,3:]),Rotation.from_quat(p[1,3:])
            laser=[*a.inv().apply(p[1,:3]-p[0,:3]),*(a.inv()*l).as_quat()]
            if not stamps:mount=laser
            assert np.allclose(mount,laser,atol=1.e-6)
            f.write(struct.pack('<Q49d',ns,*p[:5].ravel(),*mount,*p[5]))
            f.write(msgs)
            stamps.append(ns)
    assert stamps==[int(r.split()[0]) for r in (arch/'odom.tsv').read_text().splitlines()]
    path.with_suffix('.tmp').replace(path)
    return path

def run(e,d,variants):
    root=e/'incidents'
    source=d/'field-104-review/odom-grid'
    new=d/'field-1244-review/candidate/input.bin'
    for gen,file,seed in [('gen7',source/'input.bin',new),('gen8',new,None)]:
        arch=d/'nearfield-ror-study/candidate-deployment'/gen/'production'
        path=prepare(root,gen,arch,file,seed)
        for name in variants:
            if (e/'STOP').exists():raise SystemExit('paused')
            folder=root/name/gen
            subprocess.run([e/'bin'/name/'replay',folder.parent,path],check=True)
            data=np.memmap(folder/'grids.bin',mode='r',dtype=[('ns','<u8'),('grid','i1',(4,40000))])
            stamps=[int(r.split()[0]) for r in (arch/'odom.tsv').read_text().splitlines()]
            assert list(data['ns'])==stamps
            for k,base in [(0,'map'),(1,'global_map'),(3,'odom')]:
                before=np.memmap(arch/(base+'.bin'),mode='r',dtype='i1').reshape(-1,40000)
                now=data['grid'][:,k]
                print(gen,name,base,len(now),np.count_nonzero(now!=before),np.count_nonzero((before==100)&(now!=100)),flush=True)
            data['grid'][:,3].tofile(folder/'odom.bin')
            for q in ('odom.tsv','queries-header.txt','queries-received.txt'):
                shutil.copyfile(arch/q,folder/q)
    shutil.copy2(source/'build/local',root/'local')
    shutil.copy2(source/'effective-5.yaml',root/'effective.yaml')

if __name__=='__main__':run(Path(sys.argv[1]).resolve(),Path(sys.argv[2]),sys.argv[3:])
