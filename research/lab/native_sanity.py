"""Small offline controls for prior_grid; the two missed cells are intentional."""
import argparse
import csv
import gzip
import io
from pathlib import Path
import struct
import subprocess
from tempfile import TemporaryDirectory
import numpy as np
from endpoints import overlap

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('replay',type=Path)
p.add_argument('config',type=Path)
args=p.parse_args()
body=np.array([[-.165,-.18],[.115,-.18],[.115,.18],[-.165,.18]])
m=np.zeros((640,640),np.uint8)
origin=np.array([-8.,-8.])
m[320,325]=254
assert not overlap(m,origin,.025,(0,0,0),body)
assert overlap(m,origin,.025,(0,0,0),body+np.sign(body)*.03)
assert overlap(m,origin,.025,(0,0,np.pi),body)
assert overlap(m,origin,.025,(0,0,np.pi/2),body)

# Include both a detected cell and a skipped one in the one metre spacing test.
cases=[(.945,254,.1),(.945,255,.1),(.345,254,.1),(.64,254,1.),(.661,254,1.),(.345,253,.1),(0,0,.1)]
with TemporaryDirectory() as name:
    tmp=Path(name)
    maps,binfile=tmp/'map.gz',tmp/'pose.bin'
    with gzip.open(maps,'wb') as grids,binfile.open('wb') as raw:
        for i,(x,code,dx) in enumerate(cases):
            m.fill(0)
            m[322,int((8+x)/.025)]=code
            grids.write(struct.pack('<7d2I',i,0,0,-8,-8,.025,.03,640,640))
            grids.write(m.tobytes())
            path=np.zeros((int(round(1./dx))+1,3))
            path[:,0]=np.arange(len(path))*dx
            raw.write(struct.pack('<6d3I',i,0,0,0,0,0,len(path),len(path),0))
            raw.write(path.tobytes()*2)
    result=subprocess.check_output([str(args.replay.resolve()),str(args.config),str(binfile),
                                    '--grids',str(maps),'--recorded'],text=True)
    hits=[int(r['reject_i']) for r in csv.DictReader(io.StringIO(result))]
    print('First infeasible prefix (-1 passes)',hits)
    assert hits==[8,-1,2,-1,1,-1,-1]
