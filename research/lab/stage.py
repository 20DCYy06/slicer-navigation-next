#!/usr/bin/env python3
"""Prepare a private lab copy from the hash-checked B2 field release; never start it."""
from pathlib import Path
from hashlib import sha256
import argparse
import json
import shutil
import subprocess


def replace(path, old, new):
    text = path.read_text()
    if text.count(old) != 1:
        raise ValueError(str(path)+': input changed')
    path.write_text(text.replace(old,new))


def stage(ws, name):
    src = ws/'field-1219-b2'
    source_hash = sha256((src/'SHA256SUMS').read_bytes()).hexdigest()
    if source_hash != '3cd427216345d8c52f43c2b38c50276e3e80cd0f6bdb26583d6e6e6a05da004d':
        raise ValueError('expected the archived Zigong B2 manifest')
    subprocess.run(['sha256sum','--quiet','-c','SHA256SUMS'],cwd=src,check=True)
    exp = ws/'data/slicer-lab-20261222'
    (exp/'runs').mkdir(exist_ok=True,parents=True)
    (exp/'prep').mkdir(exist_ok=True)
    dest = exp/('b-'+name)
    shutil.copytree(src,dest)
    install = dest/'release/install'
    planner = install/'share/slicer_navigation/config/planner.yaml'
    if name == 'refresh':
        replace(planner, '  max_samples: 500\n','  max_samples: 500\n  force_reinit_new_goal_dist: 0.10\n')
    # No GNSS receiver, corrections or georeference needed in this experiment.
    for arg in ('start_gnss','ntrip'):
        replace(dest/'a.launch', f'name="{arg}" value="true"',f'name="{arg}" value="false"')
    replace(dest/'session.py','data/field-1219/runs','data/slicer-lab-20261222/runs')
    replace(dest/'session.py','gnss_record_only=True','gnss_record_only=False')
    replace(dest/'env','data/field-1219/prep','data/slicer-lab-20261222/prep')
    replace(dest/'record.py',", '/research/uniheading_raw'",'')
    # Keep raw data. The public topic list and timings are shared with B2.
    tag=install/'.slicer-candidate-revision'
    edits=[planner,dest/'session.py',dest/'a.launch',dest/'env',dest/'record.py']
    (dest/'README.md').write_text(
        '实验室独立副本。所有运动需现场批准、清场和独立急停。只测 map 位置，限速 0.20 m/s。\n'
        '启动前 ./run check，./run b 交接到 Hold，./run status 复核，./run hold 驻车，'
        './run restore 封包并交还原环境。未启动地理定位输入。\n')
    # release.json continues to identify the original compiled release.
    replace(dest/'session.py',"ROOT/'a.launch',ROOT/'SHA256SUMS'","ROOT/'a.launch',ROOT/'SHA256SUMS',ROOT/'lab.json'")
    # Derive both identity and audit metadata from the final bytes.
    stamp=sha256(b''.join(p.read_bytes() for p in edits)).hexdigest()[:12]
    tag.write_text((src/'release/install/.slicer-candidate-revision').read_text().strip()+'-lab1222-'+name+'-'+stamp+'\n')
    (dest/'lab.json').write_text(json.dumps(dict(source=source_hash,variant=name,
        changes={str(p.relative_to(dest)):sha256(p.read_bytes()).hexdigest() for p in edits}),
        indent=2)+'\n')
    with (dest/'SHA256SUMS').open('w') as f:
        for p in sorted(dest.rglob('*')):
            if p.is_file() and p!=dest/'SHA256SUMS':
                f.write(sha256(p.read_bytes()).hexdigest()+'  '+str(p.relative_to(dest))+'\n')
    subprocess.run(['sha256sum','--quiet','-c','SHA256SUMS'],cwd=dest,check=True)
    print(dest,tag.read_text().strip())


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('variant',choices=['base','refresh'])
    ap.add_argument('--workspace',type=Path,default=Path.home()/'workspace')
    a=ap.parse_args()
    stage(a.workspace,a.variant)
