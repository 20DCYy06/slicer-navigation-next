#!/usr/bin/env python3
"""Extract one task at a time from finalized Zigong bags. No ROS node or publishers.

The zero-th optimized pose and the companion reference are observations of the
solver input at this iteration. The costmap and odometry are approximations,
strictly from earlier receipts. Do not use this for closed-loop success claims.
"""
import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import struct
from collections import defaultdict
import numpy as np
import rosbag
import genpy
from nav_msgs.msg import OccupancyGrid

MB = '/ugv/internal/move_base/'
T = MB + 'TebLocalPlannerROS/'
GRID = MB + 'local_costmap/costmap'
NAV = '/ugv/internal/nav_velocity'
BODY = '/ugv/internal/body_velocity'
GUARD = '/ugv/internal/guard_debug'
BASE = '/ugv/internal/base_status'
TOPICS = [T+'command', T+'global_plan', T+'local_plan', NAV, BODY, BASE, GUARD, '/odom']


def xyh(p):
    q = p.orientation
    return [p.position.x, p.position.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]


def path(m):
    if m.header.frame_id != 'odom':
        raise ValueError(m.header.frame_id)
    return np.array([xyh(u.pose) for u in m.poses],dtype='<f8').reshape(-1,3)


def row_for_grid(raw):
    g = OccupancyGrid().deserialize_numpy(raw, np)
    if g.header.frame_id != 'odom' or abs(g.info.origin.orientation.z)>1e-6:
        raise ValueError('wrong local grid frame')
    # Costmap2DPublisher encodes lethal as 100. TEB iterates to size-1.
    r = g.info.resolution
    y,x = np.where(g.data.reshape(g.info.height, g.info.width)[:-1,:-1]==100)
    return np.stack((g.info.origin.position.x+(x+.5)*r,
                     g.info.origin.position.y+(y+.5)*r),axis=1)


def earlier(times, rows, t):
    i = bisect_right(times,t)-1
    if i<0:
        return np.inf, None
    return (t-times[i])*1e-9, rows[i]


def effective(root):
    # The B17 parameter snapshot preceded dynamic_reconfigure startup.
    # Read the recorded latched values, never infer them from another run.
    cfg=json.loads((root/'params.json').read_text())['/ugv/internal/move_base']['TebLocalPlannerROS']
    with rosbag.Bag(str(root/'field_0.bag')) as bag:
        msg=next(bag.read_messages(topics=[T+'parameter_updates'])).message
        cfg.update({p.name:p.value for group in (msg.bools,msg.doubles,msg.ints,msg.strs) for p in group})
    return cfg


def extract(q, out, segs, task, frames):
    key = task['client'].split('-')[0]
    begin,end = float(task['send_s']),float(task['result_s'])
    root = q/'runs'/task['session']
    keys = TOPICS + ([GRID] if frames else [])
    times, data = defaultdict(list), defaultdict(list)
    for item in segs:
        if (item['session']!=root.name or float(item['end'])<begin-.6
                or float(item['start'])>end+.2):
            continue
        with rosbag.Bag(str(root/item['file'])) as bag:
            for k, raw, rt in bag.read_messages(topics=keys,raw=True,
                    start_time=genpy.Time.from_sec(begin-.6), end_time=genpy.Time.from_sec(end+.2)):
                if k==GRID:
                    val=row_for_grid(raw[1])
                else:
                    m=raw[-1]().deserialize(raw[1])
                    if k in (T+'global_plan',T+'local_plan'):
                        val=(m.header.seq, m.header.stamp.to_nsec(), path(m))
                    elif k==BASE:
                        val=(m.velocity.header.stamp.to_nsec(), m.velocity.twist.linear.x,
                             m.velocity.twist.angular.z, m.active_velocity_source)
                    elif k==GUARD:
                        val=' '.join(a.message for a in m.status)
                    else:
                        twist=m.twist.twist if k=='/odom' else m.twist
                        val=(m.header.stamp.to_nsec(),twist.linear.x,twist.angular.z,
                             m.target_stamp.to_nsec() if k==T+'command' else 0)
                times[k].append(rt.to_nsec())
                data[k].append(val)
    gp, lp, cmd = T+'global_plan',T+'local_plan',T+'command'
    g_by_seq={v[0]:(ts,v) for ts,v in zip(times[gp],data[gp])}
    forwarded = {v[0] for v in data[NAV]}
    pairs={}
    for tl,(seq, pub, a) in zip(times[lp],data[lp]):
        if not (len(a)>=2 and seq in g_by_seq):
            continue
        tg,(_,sg,g) = g_by_seq[seq]
        if not len(g) or abs(tl-tg)>5e7:
            continue
        i=bisect_right(times[cmd],tl)
        j=min((j for j in (i-1,i) if 0<=j<len(data[cmd])),key=lambda j:abs(times[cmd][j]-tl),default=None)
        if (j is None or abs(times[cmd][j]-tl)>5e7 or
                data[cmd][j][0]>pub or times[cmd][j]-pub>1e8):
            continue
        if j in pairs:
            raise ValueError('ambiguous command pair')
        pairs[j]=(seq, pub, sg, a, g)
    records=[]
    binary=(out/(key+'.partial')).open('wb') if frames else None
    try:
        for j,(tc,(stamp,v,w,leg)) in enumerate(zip(times[cmd],data[cmd])):
            if not begin<=tc*1e-9<=end:
                continue
            age=(tc-stamp)*1e-6
            row=dict(goal=key,elapsed=round(stamp*1e-9-begin,5),stamp=stamp,leg=leg,
                     age_ms=round(age,3),v=v,w=w,forwarded=int(stamp in forwarded))
            for k in [BASE,GUARD]:
                dt,s=earlier(times[k],data[k],stamp)
                if s is None or dt>.3:
                    continue
                if k==BASE:
                    row.update(v_mcu=s[1],w_mcu=s[2],owner=s[3])
                else:
                    row.update(guard=s)
            records.append(row)
            if j not in pairs:
                continue
            seq,pub,sg,a,g=pairs[j]
            delta=np.diff(a,axis=0)
            distance=np.hypot(delta[:,0],delta[:,1])
            dyaw=np.arctan2(np.sin(delta[:,2]),np.cos(delta[:,2]))
            chord=np.linalg.norm(g[-1,:2]-g[0,:2])
            # TEB 0.9.1, nonholonomic, control_look_ahead_poses=1. Published
            # Path has no time deltas, so only infer sign, never speed.
            heading=np.array([math.cos(a[0,2]),math.sin(a[0,2])])
            row.update(seq=seq,solve_to_visual_ms=round((pub-stamp)*1e-6,3),
                       via_n=len(g),via_m=round(float(np.linalg.norm(np.diff(g[:,:2],axis=0),axis=1).sum()),4),
                       chord_m=round(float(chord),4),pose_n=len(a),length_m=round(float(distance.sum()),5),
                       abs_turn=round(float(abs(dyaw).sum()),5),micro=int((distance<.01).sum()),
                       start_x=a[0,0],start_y=a[0,1],start_yaw=a[0,2],goal_x=g[-1,0],goal_y=g[-1,1],
                       first_forward_m=delta[0,:2]@heading,first_chord_m=distance[0],first_turn=dyaw[0],
                       goal_forward_m=(g[-1,:2]-a[0,:2])@heading,
                       goal_yaw=g[-1,2],end_diff=round(float(np.linalg.norm(a[-1,:2]-g[-1,:2])),4))
            if not frames:
                continue
            dg,obs=earlier(times[GRID],data[GRID],stamp)
            dr,odom=earlier(times['/odom'],data['/odom'],stamp)
            row.update(map_age_ms=round(dg*1000,2),odom_age_ms=round(dr*1000,2))
            if dg>.4 or dr>.25:
                continue
            row['obstacles']=len(obs)
            # Include the full observed plan and measured trajectory for comparison.
            binary.write(struct.pack('<6d3I',stamp*1e-9-begin,age,odom[1],odom[2],v,w,len(g),len(a),len(obs)))
            for array in (g,a,obs):
                binary.write(array.astype('<f8',copy=False).tobytes())
    finally:
        if binary:
            binary.close()
    fields=list(dict.fromkeys(k for r in records for k in r))
    with (out/(key+'.csv.part')).open('w') as f:
        writer=csv.DictWriter(f,fields)
        writer.writeheader()
        writer.writerows(records)
    (out/(key+'.csv.part')).replace(out/(key+'.csv'))
    if frames:
        (out/(key+'.partial')).replace(out/(key+'.bin'))
        cfg=effective(root)
        (out/(key+'.json')).write_text(json.dumps(cfg,indent=2)+'\n')
    print(key,len(records),'cmd',len(pairs),'pairs',len(data[lp]),'local',
          max((r.get('pose_n',0) for r in records),default=0),'peak',
          sum('obstacles' in r for r in records),'frames',flush=True)


def sessions(q, lab=False):
    if lab:
        segs,tasks=[],{}
        for root in sorted((q/'runs').glob('*/offline')):
            with (root/'segments.csv').open(encoding='utf-8-sig') as f:
                segs.extend(dict(d,session=root.parent.name) for d in csv.DictReader(f))
            with (root/'tasks.csv').open(encoding='utf-8-sig') as f:
                for d in csv.DictReader(f):
                    if d['task'] in tasks:
                        raise ValueError('ambiguous task '+d['task'])
                    tasks[d['task']]=dict(d,client=d['task'],session=root.parent.name)
        return segs,tasks
    segs=[]
    for tag in ('first','second'):
        with (q/'battery2'/('segments-'+tag+'.csv')).open() as f:
            segs+=list(csv.DictReader(f))
    with (q/'records/client-actions.csv').open() as f:
        tasks={r['client'].split('-')[0]:r for r in csv.DictReader(f)}
    return segs,tasks


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('q',type=Path)
    ap.add_argument('out',type=Path)
    ap.add_argument('goals',nargs='*')
    ap.add_argument('--lab',action='store_true',help='use lab_run.py task index')
    ap.add_argument('--frames',action='store_true')
    ap.add_argument('--resume',action='store_true')
    args=ap.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    segs,tasks=sessions(args.q,args.lab)
    for key in args.goals or list(tasks):
        suffixes=['.csv','.bin','.json'] if args.frames else ['.csv']
        if args.resume and all((args.out/(key+e)).is_file() for e in suffixes):
            continue
        extract(args.q,args.out,segs,tasks[key],args.frames)
