"""Reproduce an installed mock-only variant. No service, run script or vehicle entry point."""
from pathlib import Path
from hashlib import sha256
import argparse
import shutil
import subprocess

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('lab',type=Path)
p.add_argument('change',choices=['patience','matched'])
a=p.parse_args()
src=a.lab/'b-base'
subprocess.run(['sha256sum','-c','--quiet','SHA256SUMS'],cwd=src,check=True)
dst=a.lab/('b-'+a.change)
dst.mkdir()
install=dst/'release/install'
shutil.copytree(src/'release/install',install)
file=install/'share/slicer_navigation/config/planner.yaml'
original=file.read_text()
assert original.count('controller_patience: 15.0\n')==1
budget={'patience':3.,'matched':5.}[a.change]
file.write_text(original.replace('controller_patience: 15.0\n',f'controller_patience: {budget}\n'))
tag=install/'.slicer-candidate-revision'
tag.write_text(tag.read_text().strip()+'-sim-'+a.change+'-'+sha256(file.read_bytes()).hexdigest()[:12]+'\n')
with (dst/'SHA256SUMS').open('w') as f:
    for x in sorted(install.rglob('*')):
        if x.is_file():
            f.write(sha256(x.read_bytes()).hexdigest()+'  '+str(x.relative_to(dst))+'\n')
subprocess.run(['sha256sum','-c','--quiet','SHA256SUMS'],cwd=dst,check=True)
print(dst,tag.read_text().strip())
