"""Reduce one sealed lab ROS1 session to portable numeric evidence. No ROS master.

Retain the bag arrival clock and source stamp separately. All trajectory rows
are in their original frames. The maps are exact axis-aligned subwindows of
each published costmap. Never convert unknown space to observed free space.
"""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rosbag
from series import xyh, MB, T, BASE, GUARD, GRID, BODY, NAV


TOPICS = {'/odometry/global': 'pose', '/odom': 'odom', '/scan': 'scan',
          MB+'GlobalPlanner/plan': 'plan', T+'local_plan': 'teb',
          T+'command': 'cmd', BODY: 'body', NAV: 'nav', BASE: 'base',
          GUARD: 'guard', '/ugv/navigate/feedback': 'action',
          MB+'goal': 'leg', '/tf': 'tf', '/lio/odom': 'lio',
          '/ugv/internal/wheel_odom': 'wheel', '/ugv/internal/mcu_feedback': 'mcu',
          MB+'global_costmap/costmap': 'coarse', GRID: 'fine'}


def crop(raw, frame, bounds):
    m=OccupancyGrid().deserialize_numpy(raw, np)
    p=m.info.origin
    if m.header.frame_id!=frame or abs(p.orientation.z)>1e-6 or abs(p.orientation.w)<.999:
        raise ValueError('unhandled costmap transform')
    r=m.info.resolution
    origin=np.array([p.position.x,p.position.y])
    offset=np.rint((bounds[:2]-origin)/r).astype(int)
    nx,ny=np.rint((bounds[2:]-bounds[:2])/r).astype(int)
    x,y=offset
    if min(x,y)<0 or x+nx>m.info.width or y+ny>m.info.height:
        raise ValueError('ROI beyond map')
    window=m.data.reshape(m.info.height,m.info.width)[y:y+ny,x:x+nx]
    return (m.header.stamp.to_sec(),*(origin+r*offset),r),window.copy()


def extract(root, output, bounds):
    if list(root.glob('*.bag.active')):
        raise ValueError('recording is in progress')
    with (root/'offline/tasks.csv').open(encoding='utf-8-sig') as f:
        led=list(csv.DictReader(f))
    params=json.loads((root/'params.json').read_text())
    arrays={'task':np.array([r['task'] for r in led]),
            'request':np.array([[float(r[k]) for k in ('send_s','result_s','goal_x','goal_y','code','result_m')]
                                for r in led]),'footprint':np.array(params['/ugv/motion']['footprint'])}
    data=defaultdict(list)
    frames={}
    for path in sorted(root.glob('field_*.bag'),key=lambda p:int(p.stem.split('_')[1])):
        with rosbag.Bag(str(path)) as bag:
            for channel,raw,when in bag.read_messages(topics=list(TOPICS),raw=True):
                k=TOPICS[channel]
                t=when.to_sec()
                if k in ('coarse','fine'):
                    frame='map' if k=='coarse' else 'odom'
                    meta,z=crop(raw[1],frame,bounds)
                    data[k].append((t,*meta))
                    if k=='coarse':
                        data['cost'].append(z)
                    else:
                        # Keep lethal cells and unknown separately, at native 2.5 cm.
                        data['fine_lethal'].append(np.packbits(z==100,axis=1))
                        data['fine_unknown'].append(np.packbits(z<0,axis=1))
                        arrays['fine_size']=np.array(z.shape)
                    continue
                m=raw[-1]().deserialize(raw[1])
                if k=='tf':
                    for a in m.transforms:
                        if (a.header.frame_id,a.child_frame_id)==('map','odom'):
                            q=a.transform.rotation
                            data['map_odom'].append((t,a.header.stamp.to_sec(),a.transform.translation.x,
                                                     a.transform.translation.y,2*np.arctan2(q.z,q.w)))
                    continue
                h=m.header
                prefix=(t,h.stamp.to_sec())
                if k in ('pose','odom','lio','wheel'):
                    frames[k]=[h.frame_id,m.child_frame_id]
                    data[k].append((*prefix,*xyh(m.pose.pose),m.twist.twist.linear.x,m.twist.twist.angular.z))
                elif k=='scan':
                    if h.frame_id!='base_link' or m.time_increment!=0:
                        raise ValueError('need time-resolved scan or extrinsics')
                    data[k].append((*prefix,m.angle_min,m.angle_increment,m.range_min,m.range_max))
                    data['ranges'].append(np.asarray(m.ranges,dtype=np.float32))
                elif k in ('plan','teb'):
                    if h.frame_id!=('map' if k=='plan' else 'odom'):
                        raise ValueError('changed planned path frame')
                    data[k].append((*prefix,len(m.poses)))
                    data[k+'_points'].extend(xyh(v.pose) for v in m.poses)
                elif k=='leg':
                    if m.goal.target_pose.header.frame_id!='map':
                        raise ValueError('leg outside map frame')
                    data[k].append((*prefix,*xyh(m.goal.target_pose.pose)))
                elif k=='base':
                    v=m.velocity
                    data[k].append((*prefix,v.header.stamp.to_sec(),v.twist.linear.x,v.twist.angular.z,
                                    m.velocity_valid,m.stop_valid,m.stopped,m.hold,m.manual_override,m.estop))
                elif k in ('body','nav','cmd'):
                    data[k].append((*prefix,m.twist.linear.x,m.twist.angular.z))
                elif k=='guard':
                    d={v.key:v.value for s in m.status for v in s.values}
                    data[k].append((*prefix,*(float(d.get(n,np.nan)) for n in
                        ('requested_v_mps','requested_w_radps','output_v_mps','output_w_radps','elapsed_ms'))))
                    data['guard_reason'].append(' '.join(s.message for s in m.status))
                elif k=='action':
                    data[k].append((*prefix,m.feedback.phase))
                    data['action_reason'].append(m.feedback.reason)
                elif k=='mcu':
                    d={v.key:v.value for s in m.status for v in s.values}
                    data[k].append((*prefix,*(float(d.get(n,np.nan)) for n in
                        ('body_mcu_tick_us','body_vx_mps','body_wz_rps','body_target_vx_mps',
                         'body_target_wz_rps','wheel_voltage_v'))))
    for k,frame in [('pose','map'),('odom','odom')]:
        if frames[k]!=[frame,'base_link']:
            raise ValueError(str(frames))
    arrays['frames']=np.array(json.dumps(frames))
    for k in list(data):
        arrays[k]=np.asarray(data.pop(k))
        if arrays[k].dtype.hasobject:
            raise ValueError('uneven rows '+k)
    tmp=output.with_suffix('.partial')
    with tmp.open('wb') as fp:
        np.savez_compressed(fp,**arrays)
    tmp.replace(output)
    print(output,output.stat().st_size,{k:arrays[k].shape for k in ('pose','map_odom','ranges','plan','leg','teb','cost','fine_lethal')},flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--bounds',nargs=4,type=float,default=[-.8,-1.6,5.6,1.6])
    a=p.parse_args()
    extract(a.run,a.out,np.asarray(a.bounds))
