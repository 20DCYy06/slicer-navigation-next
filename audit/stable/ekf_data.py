"""Recover wheel twist, published map poses and available external fixes from each original bag once."""
from pathlib import Path
import numpy as np
import rosbag,math
from nav_msgs.msg import Odometry
root=Path(__file__).resolve().parent
keys={'/ugv/internal/wheel_odom':'wheel','/odometry/global':'global_pose'}
for d in sorted((root/'observed').iterdir(),reverse=True):
    path=Path.home()/'.local/share/slicer/field-data'/d.name/'navigation.bag'
    target=d/'ekf.npz'
    if target.exists() or not path.is_file():continue
    data={k:[] for k in keys.values()}
    with rosbag.Bag(str(path)) as bag:
        t0=bag.get_start_time()
        for i,(topic,buf,tr) in enumerate(bag.read_messages(topics=list(keys),raw=True)):
            if i%100==0 and (root.parent/'STOP').exists():raise SystemExit(9)
            assert buf[2]==Odometry._md5sum
            m=Odometry().deserialize(buf[1]);p=m.pose.pose
            q=p.orientation
            v=m.twist.twist
            data[keys[topic]].append((m.header.stamp.to_sec()-t0,tr.to_sec()-t0,p.position.x,p.position.y,
                math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y)),
                v.linear.x,v.linear.y,v.angular.z,m.twist.covariance[35]))
        topics=bag.get_type_and_topic_info().topics
        counts={k:v.message_count for k,v in topics.items() if 'gnss' in k or 'geographic' in k}
    with target.with_suffix('.tmp').open('wb') as f:np.savez(f,**data)
    target.with_suffix('.tmp').replace(target)
    print(d.name,[len(v) for v in data.values()],counts,flush=True)
