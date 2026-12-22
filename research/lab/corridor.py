"""Portable receipts-only audit of the lab corridor. Requires NumPy only.

The earlier route is defined by measured base_link poses, not by a plan.
Map and scan overlays use the last pose/transform that was already available.
The fitted physical contour of the box is deliberately not assumed.
"""
from pathlib import Path
import argparse
import csv
import numpy as np


def previous(series, when):
    idx=np.searchsorted(series[:,0],when,side='right')-1
    if np.any(idx<0):
        raise ValueError('no previous observation')
    return idx


def read_case(path):
    with np.load(path,allow_pickle=False) as f:
        d=dict(f)
    for name in ('pose','coarse','fine','scan','plan','map_odom','base'):
        if np.any(np.diff(d[name][:,0])<0):
            raise ValueError('arrival order '+name)
    plans=d['plan']
    d['paths']=np.split(d['plan_points'],np.cumsum(plans[:,2].astype(int))[:-1])
    return d


def transform(x,y,yaw,dx,dy):
    c,s=np.cos(yaw),np.sin(yaw)
    return x+c*dx-s*dy,y+s*dx+c*dy


def track(d,index):
    start,end=d['request'][index,:2]
    z=d['pose']
    return z[(z[:,0]>=start)&(z[:,0]<=end),:5]


def scans(d,lo,hi):
    """Only measured finite endpoints. Never credit rays extending through hits."""
    r=d['scan']
    idx=np.flatnonzero((r[:,0]>=lo)&(r[:,0]<hi))
    f=r[idx]
    # Both receipt and source time must precede the respective scan clocks.
    p=d['pose']
    if np.any(np.diff(p[:,1])<0):
        raise ValueError('pose source stamp went backwards')
    j=np.minimum(previous(p,f[:,0]),np.searchsorted(p[:,1],f[:,1],side='right')-1)
    if np.any(j<0) or np.max(f[:,1]-p[j,1])>.15:
        raise ValueError('missing recent pose')
    u,v,theta=p[j,2:5].T
    ranges=d['ranges'][idx]
    a=f[:,2,None]+f[:,3,None]*np.arange(ranges.shape[1])
    r=np.where(np.isfinite(ranges)&(ranges>=f[:,4,None])&(ranges<f[:,5,None]),ranges,np.nan)
    x,y=transform(u[:,None],v[:,None],theta[:,None],r*np.cos(a),r*np.sin(a))
    return f[:,0],x,y,f[:,1]-p[j,1]


def inside(x,y,path,fp,margin=0.):
    """Exact point-in-footprint at measured poses. No assumption across gaps."""
    corners=fp[:,:2]
    low=corners.min(axis=0)+margin
    high=corners.max(axis=0)-margin
    if any(high<=low) or len(set(map(tuple,corners)))!=4 or len(set(corners[:,0]))!=2 or len(set(corners[:,1]))!=2:
        raise ValueError('expected a nondegenerate axis-aligned rectangular body')
    result=np.zeros(np.shape(x),dtype=bool)
    radius=np.max(np.hypot(*corners.T))
    xx,yy=x.ravel(),y.ravel()
    flat=np.flatnonzero(np.isfinite(xx)&np.isfinite(yy))
    low_box,high_box=path[:,:2].min(axis=0)-radius,path[:,:2].max(axis=0)+radius
    keep=(xx[flat]>=low_box[0])&(xx[flat]<=high_box[0])&(yy[flat]>=low_box[1])&(yy[flat]<=high_box[1])
    flat=flat[keep]
    a,b,yaw=path.T
    c,s=np.cos(yaw),np.sin(yaw)
    for at in range(0,len(flat),512):
        ids=flat[at:at+512]
        dx,dy=xx[ids,None]-a,yy[ids,None]-b
        along=c*dx+s*dy
        side=-s*dx+c*dy
        result.ravel()[ids]=np.any((along>=low[0])&(along<=high[0])&(side>=low[1])&(side<=high[1]),axis=1)
    return result


def window_grid(d,t,fine=False):
    """Last receipt before t in map coordinates. Fine layer is an odom grid."""
    a=d['fine' if fine else 'coarse']
    i=previous(a,t)
    at,_,x,y,r=a[i]
    if fine:
        points=np.unpackbits(d['fine_lethal'][i],axis=1)[:,:d['fine_size'][1]]!=0
    else:
        points=d['cost'][i]==100
    iy,ix=np.where(points)
    px=x+(ix+.5)*r
    py=y+(iy+.5)*r
    if fine:
        tf=d['map_odom'][previous(d['map_odom'],at)]
        if at-tf[0]>.2:
            raise ValueError('no recent map transform')
        px,py=transform(*tf[2:5],px,py)
    return at,px,py


def cross(path,x):
    a,b=path[:-1],path[1:]
    hit=np.flatnonzero(((a[:,0]<=x)&(b[:,0]>x))|((a[:,0]>=x)&(b[:,0]<x)))
    if len(hit)!=1:
        raise ValueError('crossing is not unique')
    i=hit[0]
    return a[i,1]+(b[i,1]-a[i,1])*(x-a[i,0])/(b[i,0]-a[i,0])


def report(d):
    earlier=track(d,0)
    # Cross-section fixed in map frame along the original outward corridor.
    # Use only the middle part to avoid counting people preparing at the ends.
    route=earlier[(earlier[:,2]>=1.5)&(earlier[:,2]<=3.5),2:5]
    rows=[]
    fp=d['footprint']
    for j,(start,end,gx,gy,code,err) in enumerate(d['request']):
        plan_ids=np.flatnonzero((d['plan'][:,0]>=start)&(d['plan'][:,0]<=end))
        first=plan_ids[0]
        ts,x,y,lag=scans(d,start-5,start)
        az,ch,cw=window_grid(d,start)
        at,lh,lw=window_grid(d,start,True)
        pose=track(d,j)
        base=d['base']
        moving=(abs(base[:,3])>.02)|(abs(base[:,4])>.05)
        active=np.flatnonzero((base[:,0]>=start)&(base[:,0]<=end)&moving)
        if not len(active):
            raise ValueError('no confirmed motion')
        row=dict(task=d['task'][j],plan_s=d['plan'][first,0]-start,first_motion_s=base[active[0],0]-start,
                 global_grid_age_s=start-az,local_grid_age_s=start-at,pose_gap_max_ms=1000*lag.max(),
                 plan_y_at_2p5m=cross(d['paths'][first],2.5),actual_y_at_2p5m=cross(pose[:,2:5],2.5),
                 prior_scan_frames=len(ts))
        for margin,tag in [(0.,'full'),(.05,'inner')]:
            hit=inside(x,y,route,fp,margin)
            row[tag+'_frames']=int(np.sum(hit.any(axis=1)))
            row[tag+'_points']=int(hit.sum())
            row[tag+'_last_s']=ts[hit.any(axis=1)][-1]-start if hit.any() else ''
            row[tag+'_last_second']=int(np.sum(hit[ts>=start-1].any(axis=1)))
            row[tag+'_global']=int(inside(ch,cw,route,fp,margin).sum())
            row[tag+'_local']=int(inside(lh,lw,route,fp,margin).sum())
        rows.append(row)
    return rows


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('case',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    rows=report(read_case(args.case))
    with args.out.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
        w.writeheader()
        for row in rows:
            w.writerow({k:round(v,5) if isinstance(v,(float,np.floating)) else v for k,v in row.items()})
    print(args.out.read_text(),end='')
