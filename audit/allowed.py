"""Would actual accepted moving commands still pass the original stopping envelopes?"""
from pathlib import Path
import csv,json,math,sys
from collections import defaultdict
from datetime import datetime
import numpy as np
from turn_replay import tasks,blocks,replay,g,pose,lim

def capture(root,field,bag):
    import rosbag
    if field.suffix=='.csv':
        # A public task can send several private goals after a stop.
        with field.open() as f:
            ranges={
                int(r['order']):tuple(datetime.fromisoformat(r[k]).timestamp()
                                      for k in ('start_utc','end_utc'))
                for r in csv.DictReader(f)
            }
    else:
        ranges=tasks(field)
    events=[]
    with rosbag.Bag(str(bag)) as b:
        for _,m,_ in b.read_messages(topics=['/ugv/internal/guard_debug']):
            if (root/'STOP').exists():raise SystemExit('offline work paused')
            ns=m.header.stamp.to_nsec()
            gen=next((k for k,(a,z) in ranges.items() if a<=ns/1e9<=z),0)
            if not gen:continue
            for rec in m.status:
                if rec.name!='slicer_guard':continue
                d={k.key:k.value for k in rec.values}
                if d.get('source')!='nav' or d.get('phase')!='evaluated' or d.get('trigger'):continue
                if not any(float(d[k]) for k in ('output_v_mps','output_w_radps')):continue
                events.append((ns,gen,d))
    out=root/'turn/allowed.json'
    out.with_suffix('.tmp').write_text(json.dumps(events))
    out.with_suffix('.tmp').replace(out)
    print(len(events),'moving decisions',flush=True)

def records(root):
    marks={}
    for b in blocks(root):
        marks.update({i:tuple(p) for _,i,*p in json.loads((b/'events.json').read_text())['marks']})
    by=defaultdict(list)
    for ns,gen,d in json.loads((root/'turn/allowed.json').read_text()):
        if ns not in marks:continue
        def twist(prefix):
            return tuple(float(d[prefix+'_check_'+k]) for k in ('v_mps','vy_mps','w_radps'))
        v,vy,w=output=twist('output')
        dt=float(d['output_check_stop_time_s'])-max(math.hypot(v,vy)/lim.linear_braking_mps2,
                    abs(w)/lim.angular_acceleration_rps2)-lim.guard_reaction_sec
        assert -.0001<=dt<=.055
        motions=[]
        obs=twist('observed')
        for src in ('observed','output','in_flight','transition'):
            if src+'_check_v_mps' in d:
                cmd=twist(src)
                motions.append((src,obs if src=='transition' else cmd,cmd))
        by[round(float(d['costmap_stamp_s'])*1e6)].append((gen,ns/1e9,marks[ns],max(0.,dt),motions))
    return by

def check(root,version,decisions,memory=None):
    mem=g.LocalFreeSpaceMemory(lim.free_memory_s,lim.footprint)
    if memory is not None:mem=memory
    previous=max(decisions);since=min(decisions)-lim.free_memory_s*1e6
    for block in blocks(root):
        with np.load(block/'bag.npz') as data:
            times=data['observed_timing']
            if times[-1,1]*1e6<since or times[0,1]*1e6>previous+1:continue
            tf=data['transforms']
            maps=data['observed'] if version=='recorded' else replay(root,version,block)['maps'][:,0]
        assert len(maps)==len(times)==len(tf)
        for timing,tr,row in zip(times,tf,maps):
            if (root/'STOP').exists():raise SystemExit('offline work paused')
            rt,ts,seq,x,y,res=timing
            grid=dict(frame='map',origin=(float(x),float(y),0.),width=200,height=200,
                      resolution=g.observation_resolution(float(res)),
                      sequence=int(seq),data=memoryview(row.reshape(-1)))
            mem.observe(grid,ts,rt,tr[9:11],pose(tr[2:9]),pose(tr[44:51]))
            for gen,t,p,dt,motions in decisions.get(round(ts*1e6),[]):
                assert ts<=t
                def first(s):
                    for label,entry,cmd in motions:
                        result=g._stopping_sweep(p,entry,cmd,lim,s,dt)
                        if result.cause:return label+'/'+result.cause
                    return ''
                view=mem.view(grid,t,t)
                tr=g.GuardTrace()
                current=first(dict(grid,data=g._LocalFreeView(grid,(),0.),trace=tr))
                with_history=''
                if current:
                    # A clear second pass may reset the trace while bisecting.
                    # Keep the actual rejection cell from the relevant sweep.
                    second=g.GuardTrace()
                    with_history=first(dict(grid,data=view,trace=second))
                    if with_history:tr=second
                age=t-view.oldest_used.stamp if view.oldest_used is not None else ''
                ix=iy=bx=by=cause=''
                if tr.collision_cell:
                    ix,iy,_=tr.collision_cell
                    c,s=math.cos(p[2]),math.sin(p[2])
                    dx,dy=float(x)+(ix+.5)*float(res)-p[0],float(y)+(iy+.5)*float(res)-p[1]
                    bx,by=c*dx+s*dy,-s*dx+c*dy
                    cause=view.reason(iy*200+ix)
                yield dict(task=gen,t=t,stamp=ts,checks=len(motions),time_only=current,history=with_history,
                           age=age,ix=ix,iy=iy,x_body=bx,y_body=by,cause=cause)

if __name__=='__main__':
    root=Path(sys.argv[1])
    if sys.argv[2]=='capture':
        capture(root,*map(Path,sys.argv[3:]))
        sys.exit()
    events=records(root)
    for label in sys.argv[2:]:
        name,_,inset=label.partition('+')
        target=root/'turn'/('allowed-detail-'+label+'.csv')
        memory=None
        if inset:
            from occupied_history import BodyHistory
            memory=BodyHistory(float(inset))
        result=list(check(root,name,events,memory))
        assert len(result)==sum(map(len,events.values()))
        with target.with_suffix('.tmp').open('w') as f:
            w=csv.DictWriter(f,fieldnames=result[0].keys());w.writeheader();w.writerows(result)
        target.with_suffix('.tmp').replace(target)
        for task in [0,*sorted({r['task'] for r in result})]:
            s=[r for r in result if task==0 or r['task']==task]
            print(name,task,len(s),sum(bool(r['history']) for r in s),sum(bool(r['time_only']) for r in s),flush=True)
