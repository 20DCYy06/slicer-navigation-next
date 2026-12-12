"""Extract 30-second ROS1 bag blocks. No ROS master or business packages required."""
from collections import defaultdict
import json, math, struct, sys
from pathlib import Path

import numpy as np
import rosbag, rospy, tf2_py

NS = 1000000000
def ns(wire):
    sec, nsec = struct.unpack_from('<II', wire, 4)
    return sec*NS+nsec

def p3(p):
    q=p.orientation
    return [p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]

def tfvec(tf):
    p,q=tf.transform.translation,tf.transform.rotation
    return [p.x,p.y,p.z,q.x,q.y,q.z,q.w]

def marker_pose(m):
    a,b=m.points[2:4]
    th=math.atan2(b.y-a.y,b.x-a.x)
    c,s=math.cos(th),math.sin(th)
    assert abs(math.hypot(b.y-a.y,b.x-a.x)-.28)<1e-5
    return [a.x+.175*c-.180*s,a.y+.175*s+.180*c,th]

def extract(bag, root, lo, hi, static):
    final=root/str(lo)
    if (final/'ready.json').exists(): return
    final.mkdir(exist_ok=True)
    tf=tf2_py.BufferCore(rospy.Duration(10))
    for m in static: tf.set_transform_static(m,'replay')
    U='/ugv/research/'
    I='/ugv/internal/'
    sensors=['/scan','/scan_raw','/cloud_registered_body']
    grids={U+t:t.split('/')[-1] for t in ['map','observed','observed_odom','nav2/global_costmap','nav2/local_costmap']}
    topics=[*sensors,*grids,'/tf','/odometry/global','/odom',I+'body_velocity',I+'guard_sweep',I+'guard_debug',
            '/livox/lidar',U+'nav2/path',U+'nav2/candidate_velocity',I+'wheel_odom']
    table=defaultdict(list)
    paths=[]
    marks=[]
    debug=[]
    sensors_at=defaultdict(dict)
    waiting=[]
    def write_frame(ts,stream,clock):
        when=rospy.Time(ts//NS,ts%NS)
        tf_values=[]
        for frame,obj in [('map','base_link'),('map','laser_link'),('odom','base_link'),
                          ('odom','laser_link'),('base_link','body'),('base_link','laser_link'),('map','odom')]:
            try: tf_values.extend(tfvec(tf.lookup_transform_core(frame,obj,when)))
            except tf2_py.TransformException: return False
        rec=sensors_at[ts]
        if any(name not in rec for name in sensors): return False
        assert all(rec[name][0]<=clock for name in sensors)
        table['transforms'].append([ts/NS,clock,*tf_values])
        stream.write(struct.pack('<Q49d',ts,*tf_values))
        for name in sensors:
            w=rec[name][1]
            stream.write(struct.pack('<I',len(w))); stream.write(w)
        del sensors_at[ts]
        return True
    with (final/'inputs.bin').open('wb') as ins, (final/'livox.bin').open('wb') as raw:
        for topic,record,t in bag.read_messages(topics=topics,start_time=rospy.Time(lo-1),
                                              end_time=rospy.Time(hi+1),raw=True):
            w=record[1]
            rt=t.to_sec()
            if topic=='/tf':
                for item in record[-1]().deserialize(w).transforms:
                    tf.set_transform(item,'replay')
                    if lo<=rt<hi: table['tf_'+item.child_frame_id].append([rt,item.header.stamp.to_sec(),*tfvec(item)])
                while waiting and write_frame(waiting[0],ins,rt):waiting.pop(0)
                continue
            if topic in sensors:
                ts=ns(w)
                sensors_at[ts][topic]=(rt,w)
                for k in list(sensors_at):
                    if k<ts-NS and k not in waiting:del sensors_at[k]
                continue
            if not lo<=rt<hi:continue
            if topic in grids:
                tag=grids[topic]
                start=16+struct.unpack_from('<I',w,12)[0]
                res,width,height,x,y=struct.unpack_from('<fIIdd',w,start+8)
                n=width*height
                assert len(w)==start+80+n
                ts=ns(w)
                table[tag].append(np.frombuffer(w,dtype=np.int8,count=n,offset=len(w)-n).reshape((height,width)))
                table[tag+'_timing'].append([rt,ts/NS,struct.unpack_from('<I',w)[0],x,y,res])
                if tag=='observed':
                    waiting.append(ts)
                    while waiting and write_frame(waiting[0],ins,rt):waiting.pop(0)
                continue
            if topic=='/livox/lidar':
                raw.write(struct.pack('<QdI',ns(w),rt,len(w)));raw.write(w)
                table['livox_timing'].append((rt,ns(w)/NS))
                continue
            m=record[-1]().deserialize(w)
            if topic.endswith('guard_sweep'):
                for mr in m.markers:
                    if mr.ns=='output' and len(mr.points)>=4:
                        marks.append([rt,mr.header.stamp.to_nsec(),*marker_pose(mr)])
            elif topic.endswith('guard_debug'):
                for st in m.status:
                    if st.name=='slicer_guard' and st.message.startswith('HARD_STOP'):
                        debug.append([rt,m.header.stamp.to_nsec(),st.message,{kv.key:kv.value for kv in st.values}])
            elif topic.endswith('/path'):
                paths.append([rt,m.header.stamp.to_sec(),[p3(p.pose) for p in m.poses]])
            elif topic.endswith('velocity'):
                table[topic.split('/')[-1]].append([rt,m.header.stamp.to_sec(),m.twist.linear.x,m.twist.angular.z])
            else:
                table[topic.split('/')[-1]].append([rt,m.header.stamp.to_sec(),*p3(m.pose.pose),m.twist.twist.linear.x,m.twist.twist.angular.z])
        assert not waiting, (lo,len(waiting),waiting[:2])
    table={k:np.asarray(v) for k,v in table.items()}
    assert len(table['transforms'])==len(table['observed'])
    assert abs(table['transforms'][:,0]-table['observed_timing'][:,1]).max()<1e-6
    np.savez(final/'bag.npz',**table)
    (final/'events.json').write_text(json.dumps(dict(marks=marks,debug=debug,paths=paths)))
    result=dict(secs=[lo,hi],frames=len(table['observed']),raw_frames=len(table['livox_timing']),
                tf_after_observation=int((table['transforms'][:,1]>table['observed_timing'][:,0]).sum()),
                paths=len(paths),marks=len(marks),hard_stop=len(debug))
    (final/'pending').write_text(json.dumps(result))
    (final/'pending').replace(final/'ready.json')
    print(result,flush=True)

if __name__=='__main__':
    root=Path(sys.argv[2])
    with rosbag.Bag(sys.argv[1]) as bag:
        static=[t for k,m,r in bag.read_messages(topics=['/tf_static']) for t in m.transforms]
        ticks=list(range(int(bag.get_start_time()),int(bag.get_end_time())+1,30))
        for j in [int(i) for i in sys.argv[3:]] or range(len(ticks)):
            extract(bag,root,ticks[j],ticks[j]+30,static)
