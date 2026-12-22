"""Reproduce an installed mock-only variant. No service, run script or vehicle entry point."""
from pathlib import Path
from hashlib import sha256
import argparse
import shutil
import subprocess

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('lab',type=Path)
p.add_argument('change',choices=['patience','matched','rebuilt','pivot','arc','aim','signed','owned'])
a=p.parse_args()
src=a.lab/'b-base'
subprocess.run(['sha256sum','-c','--quiet','SHA256SUMS'],cwd=src,check=True)
dst=a.lab/('b-'+a.change)
dst.mkdir()
install=dst/'release/install'
shutil.copytree(src/'release/install',install)
if a.change in ('patience','matched'):
    file=install/'share/slicer_navigation/config/planner.yaml'
    original=file.read_text()
    assert original.count('controller_patience: 15.0\n')==1
    budget={'patience':3.,'matched':5.}[a.change]
    file.write_text(original.replace('controller_patience: 15.0\n',f'controller_patience: {budget}\n'))
else:
    file=install/'lib/libslicer_native_teb_planner.so'
    assert file.is_file() and not file.is_symlink()
    plugin='pivot' if a.change=='arc' else a.change
    shutil.copyfile(a.lab/'offline'/(plugin+'.so'),file)
    if a.change in ('arc','aim','signed','owned'):
        server=install/'lib/slicer_navigation/navigate_server.py'
        if sha256(server.read_bytes()).hexdigest()!='47b8cf9ec23e5301b263dd2527667d2141cb35fc1c7d750eeea61ed6b04d4b5f':
            raise ValueError('different navigation server')
        patch=Path(__file__).resolve().with_name('candidates')/'arc.patch'
        subprocess.run(['patch','-p1','--fuzz=0','--batch','-i',str(patch)],cwd=install,check=True)
digest=sha256(file.read_bytes())
if a.change in ('arc','aim','signed','owned'):
    digest.update((install/'lib/slicer_navigation/navigate_server.py').read_bytes())
tag=install/'.slicer-candidate-revision'
tag.write_text(tag.read_text().strip()+'-sim-'+a.change+'-'+digest.hexdigest()[:12]+'\n')
with (dst/'SHA256SUMS').open('w') as f:
    for x in sorted(install.rglob('*')):
        if x.is_file():
            f.write(sha256(x.read_bytes()).hexdigest()+'  '+str(x.relative_to(dst))+'\n')
subprocess.run(['sha256sum','-c','--quiet','SHA256SUMS'],cwd=dst,check=True)
print(dst,tag.read_text().strip())
