"""Audit real blocked frames against their *prior* grid only, never predict future visibility."""
import argparse
import csv
import gzip
import json
from pathlib import Path
import struct

import numpy as np


def touched(local, step, headings, fp):
    """Separating axes of each rotated rectangle and each closed grid square."""
    lo, hi = np.min(fp, axis=0), np.max(fp, axis=0)
    ox, oy = (lo+hi)*.5
    u, v = (hi-lo)*.5
    c = np.cos(headings[:, None])
    s = np.sin(headings[:, None])
    a, b = np.abs(c), np.abs(s)
    dx = local[:, 0] - (c*ox-s*oy)
    dy = local[:, 1] - (s*ox+c*oy)
    e = step*.5
    return ((np.abs(dx) <= a*u+b*v+e) & (np.abs(dy) <= b*u+a*v+e) &
            (np.abs(c*dx+s*dy) <= u+e*(a+b)) & (np.abs(c*dy-s*dx) <= v+e*(a+b)))


def snapshot(xy, costs, pose, delta, step, fp):
    # Vertices travel up to 2 mm between samples. No grid is cleared. New cells
    # are a lower bound: a square can already straddle the initial rectangle.
    r = np.linalg.norm(np.max(abs(fp),axis=0))
    n = max(1, int(np.ceil(abs(delta)*r/.002)))
    hit = touched(xy-pose[:2], step, pose[2]+np.linspace(0.,delta,n+1), fp)
    swept = hit.any(axis=0)
    return {key: int(mask.sum()) for key,mask in (
        ('initial_unknown',hit[0] & (costs==255)),
        ('new_unknown',swept & ~hit[0] & (costs==255)),
        ('swept_lethal',swept & (costs==254)))}


def read(d, task, intervals):
    cfg=json.loads((d/(task+'.json')).read_text())
    fp=np.array(cfg['footprint_model']['vertices'])
    with (d/(task+'.bin')).open('rb') as inp, gzip.open(d/(task+'.grids.gz')) as maps:
        while True:
            header=inp.read(60)
            if not header:break
            t,latency,v,w,cmd,omega,n,m,o=struct.unpack('<6d3I',header)
            tm,age,_,x,y,h,pad,width,height=struct.unpack('<7d2I',maps.read(64))
            if abs(tm-t)>1e-7:
                raise ValueError('unpaired plan')
            g=np.frombuffer(inp.read(n*24),'<f8').reshape(n,3)
            pose=np.frombuffer(inp.read(24),'<f8')
            inp.seek((m-1)*24+o*16,1)
            cost=np.frombuffer(maps.read(width*height),np.uint8).reshape(height,width)
            if cmd or omega: continue
            episode=next((a for a,b in intervals if a-1e-5<=t<=b+1e-5),None)
            if episode is None:continue
            dx,dy=g[:,:2].T-pose[:2,None]
            angles=np.angle((dx+1j*dy)*np.exp(-1j*pose[2]))
            bearing=next((a for a,l in zip(angles,np.hypot(dx,dy))
                          if l>=cfg['global_plan_viapoint_sep']),angles[-1])
            # Do not accidentally crop relevant squares at the edge.
            i,j=np.floor((pose[:2]-[x,y])/h).astype(int)
            r=int(np.ceil((np.linalg.norm(np.max(abs(fp),axis=0)+pad))/h))+2
            if min(i,j,width-i-1,height-j-1)<r:
                raise ValueError('insufficient grid extent')
            cut=cost[j-r:j+r+1,i-r:i+r+1]
            jj,ii=np.where(cut>=254)
            xy=np.column_stack((ii+i-r+.5,jj+j-r+.5))*h+[x,y]
            costs=cut[jj,ii]
            row=dict(task=task,episode=episode,t=t,age=age,v=v,w=w,
                     heading=np.degrees(bearing),tip=np.degrees(angles[-1]))
            for name,foot in [('body',fp),('padded',fp+pad*np.sign(fp))]:
                row.update({name+'_'+k:v for k,v in snapshot(xy,costs,pose,bearing,h,foot).items()})
            yield row
        if maps.read(1): raise ValueError('extra map')


def summarize(group):
    def col(name):
        return np.array([r[name] for r in group])
    out=dict(task=group[0]['task'],first_s=group[0]['episode'],paired=len(group),
             near_deg=round(float(np.median(col('heading'))),2),
             tip_deg=round(float(np.median(col('tip'))),2),
             stopped_x=int((abs(col('v'))<=.01).sum()),
             off_axis=int((abs(col('heading'))>45.).sum()),
             max_grid_ms=round(max(col('age')),2))
    for k in group[0]:
        if k.startswith(('body_', 'padded_')):
            out[k]=int(np.count_nonzero(col(k)))
    return out


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path,nargs='+')
    p.add_argument('--out',type=Path)
    args=p.parse_args()
    with Path(__file__).with_name('evidence').joinpath('episodes.csv').open() as f:
        episodes=[r for r in csv.DictReader(f) if r['control_abort_s']]
    results=[]
    for k in sorted({r['task'] for r in episodes}):
        d=next(d for d in args.root if (d/(k+'.grids.gz')).is_file())
        bounds=[(float(r['first_s']),float(r['last_s'])) for r in episodes if r['task']==k]
        rows=list(read(d,k,bounds))
        for a,_ in bounds:
            results.append(summarize([r for r in rows if r['episode']==a]))
            print(*results[-1].values(),flush=True)
    if args.out:
        with args.out.open('w') as f:
            w=csv.DictWriter(f,results[0].keys(),lineterminator='\n')
            w.writeheader()
            w.writerows(results)
