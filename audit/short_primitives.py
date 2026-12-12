"""Isolate straight endpoint spacing. Keep all upstream turn/spin primitives unchanged."""
import json,sys
from pathlib import Path
from math import hypot

def create(source,stock,out):
    sys.path.insert(0,str(source))
    from generate_motion_primitives import LatticeGenerator, read_config, write_to_json
    out.mkdir(exist_ok=True,parents=True)
    files=[]
    for r in (.5,.2):
        cfg=read_config(source/'config.json')
        cfg.update(motion_model='diff',turning_radius=r)
        f=out/f'r{r}.json'
        write_to_json(f,LatticeGenerator(cfg).run(),cfg)
        files.append(json.loads(f.read_text()))
    original=json.loads(stock.read_text())
    assert files[0]['primitives']==original['primitives']
    lines={p['start_angle_index']:p for p in files[1]['primitives']
           if p['start_angle_index']==p['end_angle_index']}
    count=0
    for i,p in enumerate(original['primitives']):
        if p['start_angle_index']!=p['end_angle_index']:continue
        line=lines[p['start_angle_index']]
        assert line['arc_length']==p['arc_length']==0
        x,y,a=line['poses'][-1]
        assert hypot(x,y)>0 and abs(line['trajectory_length']-hypot(x,y))<1e-4
        assert a==p['poses'][-1][2] and line['trajectory_length']<p['trajectory_length']
        original['primitives'][i]={**line,'trajectory_id':p['trajectory_id']}
        count+=1
    assert count==len(lines)==16
    (out/'short-lines.json').write_text(json.dumps(original,indent=2))

if __name__=='__main__':create(*map(Path,sys.argv[1:]))
