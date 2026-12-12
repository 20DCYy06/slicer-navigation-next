"""Replay actual planning requests on the latest causally available belief of each mapper."""
from pathlib import Path
import csv,json,sys
import numpy as np
from compare_grid import blocks,replay
from terminal import Native,length

def inputs(root,variant,cases):
    index=0
    current=None
    for d in blocks(root):
        with np.load(d/'bag.npz') as z:
            times=z['map_timing']
        a=replay(root,variant,d)
        assert len(a)==len(times)
        for row,t in zip(a,times):
            while index<len(cases) and min(cases[index]['rt'],cases[index]['stamp'])<t[0]:
                assert current is not None
                yield cases[index],current
                index+=1
            current=(t[0],t[1],row['maps'][1])
    for c in cases[index:]:yield c,current

def compare(root,variant):
    cases=json.loads(Path('cases.json').read_text())
    with Native() as nav:
        for c,(rt,ts,grid) in inputs(root,variant,cases):
            assert max(rt,ts)<=min(c['stamp'],c['rt'])
            m=np.where(grid==100,254,np.where(grid<0,255,0)).astype('u1')
            x,y,z=c['dims']
            i,j=[int((v-a)/z) for v,a in zip(c['goal'],(x,y))]
            answer=nav.step(m,c['start'],[*c['goal'],c['fixed']],c['dims'],c['speed'])
            p=np.array(answer['global_plan'])
            yield dict(gen=c['gen'],id=c['id'],stamp=ts,gap=c['gap'],goal=grid[j,i],ok=answer['global_valid'],
                       length=length(p),ms=answer['plan_ms'],unknown=int((grid<0).sum()),occupied=int((grid==100).sum()))

if __name__=='__main__':
    for label in sys.argv[1:]:
        output=Path('paths-'+label+'.csv')
        if output.exists():continue
        rows=list(compare(Path('..'),label))
        with output.with_suffix('.tmp').open('w') as f:
            w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
        output.with_suffix('.tmp').replace(output)
        print(label,len(rows),sum(r['ok'] for r in rows),[r['id'] for r in rows if not r['ok']],flush=True)
