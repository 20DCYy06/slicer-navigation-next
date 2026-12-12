"""Offline path retention test on the published costs; never run real field actions."""
import csv,sys,json
from pathlib import Path
import numpy as np
from terminal import Native,length

def compare(cases,maps):
    last=None
    with Native() as worker:
        for c,grid in zip(cases,maps):
            unchanged=last and last['gen']==c['gen']
            goal=[*c['goal'],c['fixed']]
            def check(src):
                # Polygon cost from the closest path point forward, as in Jazzy planner_server.
                n=worker.step(grid,c['loc'],goal,c['dims'],c['speed'],path=src['recorded'])
                return n['path_valid']
            keep=bool(unchanged and check(last))
            previous=cases[c['id']-1]
            prev_ok=check(previous) if unchanged else False
            if not keep:last=c
            p=np.array(last['recorded'])
            d=np.linalg.norm(p[:,:2]-c['loc'][:2],axis=1)
            i=int(d.argmin())
            yield dict(gen=c['gen'],id=c['id'],t=c['t'],gap=c['gap'],new_m=c['length'],
                       prev_ok=int(prev_ok),keep=int(keep),active=last['id'],approach=d[i],
                       remaining=d[i]+(length(p[i:]) or 0.),
                       active_end_error=np.linalg.norm(p[-1,:2]-c['goal']))

if __name__=='__main__':
    cases=json.loads(Path('cases.json').read_text())
    rows=list(compare(cases,np.load('snapshots.npy')))
    with Path('reuse.tmp').open('w') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
    Path('reuse.tmp').replace('reuse.csv')
    print('snapshots',len(rows),'valid previous',sum(r['prev_ok'] for r in rows),
          'valid retained',sum(r['keep'] for r in rows))
    for r in rows:
        if r['gen']==5 and r['gap']<.25:
            print(r['id'],round(r['gap'],3),round(r['new_m'],3),r['prev_ok'],r['active'],
                  round(r['approach'],3),round(r['remaining'],3))
