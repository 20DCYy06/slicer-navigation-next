"""Inspect output refusals using the map and pose recorded by the isolated ROS1 mock."""
import sys, math, json, csv
from collections import Counter
from pathlib import Path
import rosbag
import numpy as np
from turn_replay import cfg,g,lim
from extract_session import marker_pose,p3

def analyze(folder):
    goals=[];marks={};diagnostics=[];maps={};poses=[];paths=[]
    topics=['/ugv/internal/guard_debug','/ugv/internal/guard_sweep','/ugv/research/observed',
            '/ugv/navigate/goal','/ugv/research/nav2/path','/odometry/global']
    with rosbag.Bag(str(folder/'navigation.bag')) as b:
        for name,m,recv in b.read_messages(topics=topics):
            if name.endswith('goal'):goals.append(recv.to_sec())
            elif name.endswith('path'):paths.append((len(goals),len(m.poses),*p3(m.poses[0].pose)))
            elif name.endswith('global'):poses.append((recv.to_sec(),*p3(m.pose.pose)))
            elif name.endswith('observed'):
                p=m.info.origin.position
                maps[round(m.header.stamp.to_sec()*1e6)]=dict(frame='map',origin=(p.x,p.y,0.),
                     resolution=m.info.resolution,sequence=m.header.seq,width=m.info.width,
                     height=m.info.height,data=np.asarray(m.data,'i1'))
            elif name.endswith('guard_sweep'):
                for mr in m.markers:
                    if mr.ns=='output' and len(mr.points)>=4:
                        marks[mr.header.stamp.to_nsec()]=marker_pose(mr)
            else:
                for st in m.status:
                    d={kv.key:kv.value for kv in st.values}
                    if d.get('trigger')=='output' and d.get('output_check_collision')=='unknown':
                        diagnostics.append((len(goals),m.header.stamp.to_nsec(),d))
    rows=[]
    for gen,ns,d in diagnostics:
        stamp=float(d['costmap_stamp_s'])
        p=marks[ns]
        grid=maps[round(stamp*1e6)]
        v,w=(float(d['output_check_'+s]) for s in ['v_mps','w_radps'])
        dt=max(0.,float(d['output_check_stop_time_s'])-lim.guard_reaction_sec-
               max(abs(v)/lim.linear_braking_mps2,abs(w)/lim.angular_acceleration_rps2))
        twist=(v,0.,w)
        tr=g.GuardTrace()
        check=g._stopping_sweep(p,twist,twist,lim,dict(grid,trace=tr),dt)
        if not check.cause:continue
        assert tr.collision_cell
        x,y,val=tr.collision_cell
        r=grid['resolution']
        dx=(x+.5)*r+grid['origin'][0]-p[0];dy=(y+.5)*r+grid['origin'][1]-p[1]
        c,s=math.cos(p[2]),math.sin(p[2])
        rec=dict(gen=gen,stamp=stamp,t=ns*1e-9-goals[gen-1],x=p[0],y=p[1],yaw=p[2],v=v,w=w,
                 ix=x,iy=y,cell_x=c*dx+s*dy,cell_y=-s*dx+c*dy,kind=check.cause)
        for key,alt in [('forward',(.06,0.)),('left',(.04,.13)),('right',(.04,-.13)),
                        ('matched',(float(d['requested_v_mps']),float(d['requested_w_radps'])))]:
            # Stationary counterfactual on just this frame. Never reused as a motion command.
            u,why=cfg.command(alt,(0.,0.),.05,p,(0.,0.,0.),grid,stamp)
            rec[key]=int(bool(any(u)) and not why)
        rows.append(rec)
    if rows:
        with (folder/'cells.csv').open('w') as f:
            w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    print(folder.name,'plans',np.round(paths,3).tolist()[:4],'final pose',np.round(poses[-1][1:],3),
          'still blocked',len(rows),'of',len(diagnostics))
    for gen in range(1,len(goals)+1):
        s=[r for r in rows if r['gen']==gen]
        if not s:continue
        print(gen,len(s),Counter((r['ix'],r['iy']) for r in s).most_common(3),
              np.round([s[-1][key] for key in ['cell_x','cell_y','yaw']],4),
              {k:sum(r[k] for r in s) for k in ['forward','left','right','matched']})

if __name__=='__main__':
    for path in sys.argv[1:]:analyze(Path(path))
