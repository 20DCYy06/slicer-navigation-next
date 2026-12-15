"""Summarize mock wall tests independently of navigation's success code."""
import csv
import json
import sys
from pathlib import Path
import numpy as np

def evidence(d):
    def load(name):
        return np.loadtxt(d/(name+'.csv'), delimiter=',', ndmin=2)
    p=load('pose')
    s=load('scan')
    g=load('grid') if (d/'grid.csv').stat().st_size else []
    wall=p[0,4]
    contact=np.flatnonzero(p[:,5]<=0.)
    first=p[contact[0],0] if len(contact) else None
    changes=[]
    on=False
    for stamp,x,y,yaw,_,gap,v,w in p:
        if abs(v)>.001 or on:
            if (abs(v)>.001) != on:
                on=not on
                changes.append([round(stamp,3),round(gap,4),on])
    observations=[]
    prev=None
    for stamp,rx,x,y,origin,res,count,*cols in g:
        if stamp<p[0,0] or rx>p[-1,0] or (first and rx>=first):continue
        # Compare a received grid to the last received scan. Both clocks are recorded.
        now=s[s[:,1]<=rx]
        if not len(now):continue
        center=100 in cols
        if center!=prev:
            observations.append(dict(grid_stamp=round(stamp,4),received=round(rx,4),
                center=center,lethal=int(count),near_x=round(wall-x,4),
                measured_m=round(now[-1,2],4),scan_stamp=round(now[-1,0],4)))
            prev=center
    return dict(revision=(d/'revision').read_text().strip(),wall_x=round(wall,5),
                min_gap_m=round(np.min(p[:,5]),5),commands=changes,first_contact_s=first,
                visibility_changes=observations,actions=json.loads((d/'wall.json').read_text())['events']
                if (d/'wall.json').exists() else None)

if __name__=='__main__':
    results={d.name:evidence(d) for d in map(Path,sys.argv[1:])}
    print(json.dumps(results,indent=2,allow_nan=False))
