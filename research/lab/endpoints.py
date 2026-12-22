"""Compare fixed TEB goal poses with preceding cell areas, independent of TEB.

Each 25 mm cell is a square. This point-in-time audit is not a swept check.
The recorded plan after pruning may change length without a new setPlan.
"""
from pathlib import Path
import argparse
import csv
import gzip
import json
import struct
import numpy as np


def overlap(costs, origin, step, pose, corners):
    """Test each square against a possibly off-centre rectangle by four axes."""
    x,y,yaw=pose
    c,s=np.cos(yaw),np.sin(yaw)
    low,high=corners.min(axis=0),corners.max(axis=0)
    a,b=(high+low)/2
    u,v=(high-low)/2
    x,y=x+c*a-s*b,y+s*a+c*b
    half=step/2
    hx,hy=u*abs(c)+v*abs(s)+half,v*abs(c)+u*abs(s)+half
    ix,iy=np.floor((np.array([x-hx,y-hy])-origin)/step).astype(int)
    jx,jy=np.ceil((np.array([x+hx,y+hy])-origin)/step).astype(int)
    if ix<0 or iy<0 or jx>costs.shape[1] or jy>costs.shape[0]:
        raise ValueError('outside grid')
    part=costs[iy:jy,ix:jx]
    dy,dx=np.where(part==254)
    if not len(dx):
        return False
    dx=origin[0]+(ix+dx+.5)*step-x
    dy=origin[1]+(iy+dy+.5)*step-y
    edge=(abs(c)+abs(s))*half
    return bool(((abs(dx)<=hx)&(abs(dy)<=hy)&
                 (abs(c*dx+s*dy)<=u+edge)&(abs(c*dy-s*dx)<=v+edge)).any())


def evaluate(d,k):
    with (d/(k+'.csv')).open() as f:
        commands=list(csv.DictReader(f))
    valid=[r for r in commands if r.get('obstacles')]
    raw=np.atleast_1d(np.genfromtxt(d/(k+'-recorded.csv'),names=True,delimiter=','))
    if len(raw)!=len(valid):
        raise ValueError('wrong number of checks')
    fp=np.array(json.loads((d/(k+'.json')).read_text())['footprint_model']['vertices'])
    if len(set(fp[:,0]))!=2 or len(set(fp[:,1]))!=2 or len(set(map(tuple,fp)))!=4:
        raise ValueError('non-rectangular footprint')
    rows=[]
    with gzip.open(d/(k+'.grids.gz')) as maps, (d/(k+'.bin')).open('rb') as poses:
        for r,rec in zip(valid,raw):
            t,age,src,x,y,h,pad,w,n=struct.unpack('<7d2I',maps.read(64))
            if abs(t-rec['t'])>6e-6 or abs(t-float(r['elapsed']))>6e-6 or float(r['end_diff'])>.0001:
                raise ValueError('different time or local target')
            grid=np.frombuffer(maps.read(w*n),np.uint8).reshape(n,w)
            tp,*_,ng,nl,no=struct.unpack('<6d3I',poses.read(60))
            poses.seek(ng*24,1)
            path=np.frombuffer(poses.read(nl*24),'<f8').reshape(nl,3)
            poses.seek(no*16,1)
            pose=np.array([float(r['goal_'+p]) for p in ('x','y','yaw')])
            if abs(tp-t)>1e-7 or np.linalg.norm(pose[:2]-path[-1,:2])>.0001:
                raise ValueError('unpaired path')
            origin=np.array([x,y])
            i,j=np.floor((pose[:2]-origin)/h).astype(int)
            cost=int(grid[j,i])
            hard=int(overlap(grid,origin,h,pose,fp))
            padded=fp+pad*np.sign(fp)
            plus=int(overlap(grid,origin,h,pose,padded))
            near=any(overlap(grid,origin,h,a,padded) for a in path[:6])
            body=near and any(overlap(grid,origin,h,a,fp) for a in path[:6])
            hit=int(rec['reject_i'])
            rows.append(dict(t=round(t,5),pose_n=int(rec['n']),age_ms=round(rec['field_age_ms'],3),
                   map_ms=round(age,3),source_ms=round(src,3),center=cost,body=hard,padded=plus,
                   reject_i=hit,reject_m=round(rec['reject_m'],3),at_end=int(hit==int(rec['n'])-1),
                   prefix_body=int(body),prefix_padded=int(near)))
        if maps.read(1):
            raise ValueError('extra maps')
    return rows,commands


def write(path,rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,rows[0].keys(),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def summary(k,rows,commands):
    times=[float(z['elapsed']) for z in commands if float(z['age_ms'])>250]
    rejected=[r for r in rows if r['reject_i']>=0]
    return dict(task=k,commands=len(commands),valid=len(rows),expired=len(times),
                expired_valid=sum(r['age_ms']>250 for r in rows),
                through_5=sum(r['reject_i']<=5 for r in rejected),
                next_45=sum(5<r['reject_i']<=50 for r in rejected),
                later=sum(r['reject_i']>50 for r in rejected),
                at_endpoint=sum(r['at_end'] for r in rejected),
                tip_padded=sum(r['padded'] for r in rows),tip_body=sum(r['body'] for r in rows),
                body_center_passable=sum(r['body'] and r['center']<253 for r in rows),
                prefix_body=sum(r['prefix_body'] for r in rows),
                prefix_padded=sum(r['prefix_padded'] for r in rows),
                first_hit=round(rejected[0]['t'],3) if rejected else '',
                first_expired=round(times[0],3) if times else '',
                rejected_before_late=sum(r['t']<times[0]-.00001 for r in rejected) if times else '',
                last_map_age_max_ms=max(r['map_ms'] for r in rows),
                gap_s=round(max(np.diff([r['t'] for r in rows]),default=0.),3))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('data',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('keys',nargs='+')
    a=p.parse_args()
    a.out.mkdir(exist_ok=True,parents=True)
    table=[]
    for key in a.keys:
        rows,commands=evaluate(a.data,key)
        write(a.out/(key+'-tip.csv'),rows)
        table.append(summary(key,rows,commands))
        print(*list(table[-1].values())[:13],flush=True)
    write(a.out/'endpoints.csv',table)
