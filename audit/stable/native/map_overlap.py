"""Matched near-field hits and overlap with the vehicle. No motion after a historical decision."""
from pathlib import Path
import json
import numpy as np
from prepare import layer,frame
cell_size=Path("cell_size_m")
step=float(cell_size.read_text().strip()) if cell_size.exists() else .05
radius=int(np.ceil(.52/step))
region=slice(32-radius,32+radius)
offsets=np.arange(32-radius,32+radius)*step

variants=['stock','finite','split','nofoot']
# ROIs follow the Dec 9 static bag analysis, in base_link. The time windows
# do not use any map decision to select frames.
front=(.14,.46,-.075,.075)
rear=(-.46,-.19,-.075,.075)
left=(-.18,.18,.245,.285)
cases={'01-empty': [('front',0,12,front),('rear',0,12,rear),('left',0,12,left)],
       '02-front-board':[('front early',104.4,106.4,front),('front hold',107,120,front)],
       '03-left-board':[('left hold',87.7,94,left)],
       '04-rear-board':[('rear hold',65.1,79,rear)],
       '05-board-removal':[('rear before',0,93,rear),('rear after',95,109,rear)]}

def matched(p):
    q=np.memmap(p.with_suffix('.in'),mode='r',dtype=frame)
    a=np.memmap(p,mode='r',dtype=layer).reshape(-1,len(variants))
    assert len(a)==len(q)
    assert np.allclose(a['origin'],a['origin'][:,:1],rtol=0,atol=1e-7)
    return q,a

def box(x,y,c,s,l,r,b,t,half=step/2.):
    # SAT for an odom-aligned cell against a base-aligned rectangle.
    cx,cy=x-.5*(r+l),y-.5*(t+b)
    hx,hy=(r-l)*.5,(t-b)*.5
    pad=half*(abs(c)+abs(s))
    return ((abs(cx)<=hx+pad)&(abs(cy)<=hy+pad)&
            (abs(cx*c-cy*s)<=hx*abs(c)+hy*abs(s)+half)&
            (abs(cx*s+cy*c)<=hx*abs(s)+hy*abs(c)+half))

def episodes(t,z):
    start=np.where(z & ~np.r_[False,z[:-1]])[0]
    end=np.where(z & ~np.r_[z[1:],False])[0]
    spans=t[end]-t[start]
    return dict(frames=int(z.sum()),segments=len(start),longest_s=round(float(max(spans,default=0.)),2),
                first_s=round(float(t[start[0]]),2) if len(start) else None)

def score(p):
    q,a=matched(p)
    t=q['s'][:,0]
    hit=np.empty((len(q),4),dtype=bool)
    unknown=np.empty_like(hit)
    rois={}
    underlying=np.empty((len(q),2),dtype=bool)
    for i in range(0,len(q),96):
        r=slice(i,i+96)
        v=q['s'][r]
        c,s=np.cos(v[:,3,None,None]),np.sin(v[:,3,None,None])
        u=a['origin'][r,0]-v[:,1:3]
        dx=u[:,0,None,None]+offsets[None,None,:]
        dy=u[:,1,None,None]+offsets[None,:,None]
        x,y=dx*c+dy*s,dy*c-dx*s
        z=a['grid'][r,:,region,region]
        body=box(x,y,c,s,-.165,.115,-.18,.18)[:,None]
        hit[r]=((z==254)&body).any(axis=(-1,-2))
        unknown[r]=((z==255)&body).any(axis=(-1,-2))
        angle=v[:,4,None]+np.arange(720)*v[:,5,None]
        d=q['r'][r].astype(float)
        d[~((d>=v[:,6,None])&(d<v[:,7,None]))]=99.
        sx,sy=d*np.cos(angle),d*np.sin(angle)
        inside=(sx>=-.165)&(sx<=.115)&(abs(sy)<=.18)
        underlying[r,0]=inside.any(axis=1)
        # Rasterize the current finite endpoints only. Use the layer's actual
        # origin. The map can also carry older observations from earlier scans.
        gx=np.rint((sx*c[:,:,0]-sy*s[:,:,0]-u[:,0,None])/step)*step+u[:,0,None]
        gy=np.rint((sx*s[:,:,0]+sy*c[:,:,0]-u[:,1,None])/step)*step+u[:,1,None]
        cell=box(gx*c[:,:,0]+gy*s[:,:,0],gy*c[:,:,0]-gx*s[:,:,0],
                 c[:,:,0],s[:,:,0],-.165,.115,-.18,.18)
        underlying[r,1]=cell.any(axis=1)
        for label,start,stop,bounds in cases.get(p.stem,[]):
            use=(v[:,0]>=start)&(v[:,0]<stop)
            if not use.any():continue
            l,h,b,j=bounds
            point=((sx>=l)&(sx<=h)&(sy>=b)&(sy<=j)).any(axis=-1)
            cell=((z==254)&box(x,y,c,s,*bounds)[:,None]).any(axis=(-1,-2))
            row=np.c_[point,cell]
            rois.setdefault(label,[]).append(row[use])
    stats=dict(frames=len(q),body_occupied={},body_unknown={},regions={})
    stats['attribution']={'point_inside':int(underlying[:,0].sum()),'cell_including_point':int(underlying[:,1].sum())}
    assert not (underlying[:,0]&~underlying[:,1]).any()
    for k,name in enumerate(variants):
        stats['attribution'][name]=dict(current_cell=int((hit[:,k]&underlying[:,1]).sum()),
            previous_only=int((hit[:,k]&~underlying[:,1]).sum()),
            current_missing=int((~hit[:,k]&underlying[:,1]).sum()))
        stats['body_occupied'][name]=episodes(t,hit[:,k])
        stats['body_unknown'][name]=episodes(t,unknown[:,k])
    for label,data in rois.items():
        rows=np.vstack(data)
        stats['regions'][label]=dict(frames=len(rows),hit_scan=int(rows[:,0].sum()),
                       hit_cell=dict(zip(variants,rows[:,1:].sum(axis=0).tolist())))
    return stats

if __name__=='__main__':
    import sys
    results={}
    for p in sorted(Path('.').glob('*.dat')):
        if p.name.startswith('wall-') or (sys.argv[1:] and p.stem not in sys.argv[1:]):continue
        if Path('../../STOP').is_file():break
        results[p.stem]=score(p)
    print(json.dumps(results,indent=2,allow_nan=False))
