"""Evaluate measured stop attempts and alternatives against causal, unaltered evidence."""
import math,sys,csv,json
from collections import defaultdict, Counter
from pathlib import Path
import yaml,numpy as np
from compare_grid import blocks,replay
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/slicer_base/src'))
from slicer_base import motion_guard as g
lim=g.MotionLimits(yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text()))
cfg=g.MotionGuard(lim)
def pose(tr):
    return (float(tr[0]),float(tr[1]),2*math.atan2(tr[5],tr[6]))

def sliver(start,stop,cell,grid):
    """Enclose the pure spin and compute its rear-only part inside one cell, in metres."""
    x,y=start[:2];c,s=math.cos(start[2]),math.sin(start[2])
    th=stop[2]-start[2]
    u,v=math.cos(th),math.sin(th)
    foot=lim.footprint
    end=[(a*u-b*v,a*v+b*u) for a,b in foot]
    half=.5*math.tan(th/2)
    tangents=[((a+d)/2+half*(e-b),(b+e)/2-half*(d-a)) for (a,b),(d,e) in zip(foot,end)]
    # Include the full end pose as a lower bound as well as the outer tangent hull.
    # The production sweep checks shorter segments and can be tighter than this upper bound.
    cap=g._outside_edge(g._hull(list(foot)+end+tangents),foot[-1],foot[0])
    actual=g._outside_edge(end,foot[-1],foot[0])
    ix,iy=cell
    poly=[]
    for i,j in g._cell_corners(ix,iy):
        a=grid['origin'][0]+i*grid['resolution']-x;b=grid['origin'][1]+j*grid['resolution']-y
        poly.append((a*c+b*s,-a*s+b*c))
    for a,b in zip(poly,poly[1:]+poly[:1]):
        if not cap:break
        cap=g._outside_edge(cap,b,a)
        if actual:actual=g._outside_edge(actual,b,a)
    if not cap:return None
    depth=max(0.,foot[0][0]-min(a for a,b in cap))
    area=.5*abs(sum(a*e-b*d for (a,b),(d,e) in zip(cap,cap[1:]+cap[:1])))
    end_depth=foot[0][0]-min((a for a,b in actual),default=foot[0][0])
    return depth*1000,area*1e6,end_depth*1000,np.array([(x+c*a-s*b,y+s*a+c*b) for a,b in cap])

def prior_margin(history,poly):
    # One earlier footprint must completely contain the newly swept polygon.
    # This is a geometric upper bound. No localization error or dynamic blockers are modeled here.
    poses=np.array(history)
    dx=poly[None,:,0]-poses[:,0:1]
    dy=poly[None,:,1]-poses[:,1:2]
    c=np.cos(poses[:,2:3]);s=np.sin(poses[:,2:3])
    x,y=dx*c+dy*s,-dx*s+dy*c
    return np.minimum.reduce([x+.175,.105-x,y+.18,.18-y]).min(axis=1)

def tasks(folder):
    log=[json.loads(r) for r in (folder/'bridge.jsonl').read_text().splitlines()]
    return {i:tuple(next(e['wall'] for e in log if e.get('gen')==i and e['type']==what)
                 for what in ('goal','result')) for i in range(1,7)}

def attempts(root,field):
    spans=tasks(field)
    marks={}
    diagnostics=[]
    for d in blocks(root):
        rows=json.loads((d/'events.json').read_text())
        for t,n,*p in rows['marks']:marks[n]=p
        for t,n,msg,diag in rows['debug']:
            gen=next((i for i,(t0,t1) in spans.items() if t0<=t<t1),None)
            if gen and diag['trigger']=='output' and diag['output_check_collision']=='unknown':
                diagnostics.append((gen,n,diag))
    by_stamp=defaultdict(list)
    for gen,n,z in diagnostics:
        ts=float(z['costmap_stamp_s'])
        by_stamp[round(ts*1e6)].append((gen,n/1e9,z,tuple(marks[n])))
    return by_stamp

def frozen_prefix(pose,v,w,grid,sec):
    """Constant-radius arc followed by the existing braking model. Use only this frozen map."""
    twist=(v,0.,w)
    final=g._advance(pose,v*sec,0.,w*sec)
    stop=g._stopping_sweep(final,twist,twist,lim,grid,.05)
    def at(t):
        if t<=sec:return g._advance(pose,v*t,0.,w*t)
        return stop.pose_at(t-sec)
    duration=sec+stop.stop_time_s
    n=math.ceil(duration/.05)
    return not g._first_collision(at,lim.footprint,grid,duration,n,current_body_known=True)[1]

def walk(root,field,variant,draw=False):
    rows=attempts(root,field)
    records=[]
    mem=g.LocalFreeSpaceMemory(lim.free_memory_s,lim.footprint)
    poses=[];times=[];events=[]
    for d in blocks(root):
        hist=np.load(d/'bag.npz')
        src=replay(root,variant,d)
        assert len(src)==len(hist['transforms'])
        timings=hist['observed_timing'];transforms=hist['transforms']
        for idx,(timing,tr,snap) in enumerate(zip(timings,transforms,src)):
            rt,ts,seq,x,y,res=timing
            base=pose(tr[2:9]);laser=tr[9:11];align=pose(tr[44:51])
            obs,belief,ev,_=snap['maps']
            grid=dict(frame='map',origin=(float(x),float(y),0.),width=200,height=200,
                      resolution=float(res),sequence=int(seq),data=memoryview(obs.reshape(-1)))
            mem.observe(grid,ts,rt,laser,base,align)
            poses.append(base);times.append(ts)
            events.append((obs,ev))
            for gen,t,z,p in rows.get(round(ts*1e6),[]):
                assert ts<=t and abs(float(z['costmap_stamp_s'])-ts)<1e-6
                twist=tuple(float(z['output_check_'+a]) for a in ('v_mps','vy_mps','w_radps'))
                v,vy,w=twist
                dt=float(z['output_check_stop_time_s'])-max(math.hypot(v,vy)/lim.linear_braking_mps2,
                       abs(w)/lim.angular_acceleration_rps2)-lim.guard_reaction_sec
                assert -.0001<=dt<=.055
                dt=max(0.,dt)
                trace=g.GuardTrace()
                current=dict(grid,data=mem.view(grid,t,t),trace=trace)
                result=g._stopping_sweep(p,twist,twist,lim,current,dt)
                cause=result.cause or 'clear'
                rec=dict(gen=gen,t=t,stamp=ts,v=v,w=w,dt=dt,cause=cause,observed=z['observed_check_motion_type'],
                         recorded_sweep_match=abs(result.pose_at(result.end)[2]-p[2]-float(z['output_check_swept_yaw_rad']))<1e-8)
                if trace.collision_cell:
                    ix,iy,value=trace.collision_cell
                    rec.update(ix=ix,iy=iy,belief=int(belief[iy,ix]),now=int(obs[iy,ix]))
                    if v==vy==0 and w!=0:
                        cap=sliver(p,result.pose_at(result.stop_time_s),(ix,iy),grid)
                        if cap:
                            depth,area,actual,vertices=cap
                            rec.update(depth_mm=depth,area_mm2=area,end_depth_mm=actual)
                            if draw:
                                margins=prior_margin(poses[:-1],vertices)
                                rec['best_margin_mm']=float(np.max(margins))*1000
                                rec['best_age_s']=t-times[int(np.argmax(margins))]
                                for mm in [0,5,10,20]:
                                    support=np.flatnonzero(margins>=mm*.001)
                                    rec['last_body_%dmm'%mm]=t-times[int(support[-1])] if len(support) else ''
                if rec['observed']=='stationary':
                    sign=1 if w>0 else -1
                    # Same pose and reported rest, new requested velocity, full ramp and braking checks.
                    tests=dict(spin=(0.,sign*.15),opposite=(0.,-sign*.15),
                               forward=(.12,0.),arc=(.12,sign*.24))
                    clean=dict(current);del clean['trace']
                    for label,req in tests.items():
                        out,why=cfg.command(req,(0.,0.),dt,p,(0.,0.,0.),clean,ts)
                        rec[label]=int(any(out) and not why)
                    if draw and gen in (1,3,6):
                        for typ,omega in [('straight',0.),('curve',sign*.24)]:
                            for sec in [1.,2.]:
                                rec[typ+str(int(sec))]=int(frozen_prefix(p,.12,omega,clean,sec))
                records.append(rec)
        hist.close()
    assert len(records)==sum(map(len,rows.values())),len(records)
    if draw:
        p=np.array(poses);t=np.array(times)
        for ix,iy in set((r['ix'],r['iy']) for r in records if 'depth_mm' in r):
            measured=np.array([e[iy,ix] and m[iy,ix]==0 for m,e in events])
            seen=np.array([m[iy,ix] for m,e in events])
            # Exclude whole-cell footprint inference and any traversal entirely inside.
            c=np.cos(p[:,2]);s=np.sin(p[:,2])
            a=x+(ix+.5)*.05-p[:,0];b=y+(iy+.5)*.05-p[:,1]
            xi=a*c+b*s;yi=-a*s+b*c
            half=.025*(abs(c)+abs(s))
            interior=(xi-half>=-.175)&(xi+half<=.105)&(abs(yi)+half<=.18)
            measured=measured&~interior
            for r in records:
                if (r.get('ix'),r.get('iy'))!=(ix,iy):continue
                earlier=t<r['stamp']
                hits=np.flatnonzero(earlier & (seen==100))
                samples=np.flatnonzero(earlier & measured)
                r.update(prior_external=int(len(samples)),prior_body_interior=int((earlier&interior).sum()),
                         last_external_s=r['t']-t[samples[-1]] if len(samples) else '',
                         past_occupied=int(len(hits)),last_hit_s=r['t']-t[hits[-1]] if len(hits) else '')
    return records

def save(out,records):
    with out.with_suffix('.tmp').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in records for k in r)))
        w.writeheader();w.writerows(records)
    out.with_suffix('.tmp').replace(out)
    for gen in [1,2,3,5,6]:
        s=[r for r in records if r['gen']==gen]
        print(gen,len(s),Counter(r['cause'] for r in s),Counter((r['ix'],r['iy']) for r in s if 'ix' in r).most_common(3),
          'stationary',sum('spin' in r for r in s),{k:sum(r[k] for r in s if k in r) for k in ['spin','opposite','forward','arc','straight1','curve1','straight2','curve2'] if any(k in r for r in s)},
          'sweep_match',sum(r['recorded_sweep_match'] for r in s),flush=True)
if __name__=='__main__':
    root,field=map(Path,sys.argv[1:3])
    for variant in sys.argv[3:]:
        save(root/'turn'/(variant+'.csv'),walk(root,field,variant,variant!='base'))
