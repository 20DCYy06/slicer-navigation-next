"""Sidecar for order of ROS1 configure, plan, motion and measured map pose."""
from pathlib import Path
import json
import numpy as np
import math
import rosbag
from nav_msgs.msg import Path as Plan, Odometry
from dynamic_reconfigure.msg import Config
from sensor_msgs.msg import LaserScan

root=Path(__file__).resolve().parent
prefix='/ugv/internal/move_base/'
topics={prefix+'GlobalPlanner/plan':Plan,prefix+'DWAPlannerROS/parameter_updates':Config,'/odometry/global':Odometry,'/scan':LaserScan}
def reduce(d):
    f=Path.home()/'.local/share/slicer/field-data'/d.name/'navigation.bag'
    out=d/'turn_sources.json'
    if out.is_file():return
    events={'plans':[],'configs':[],'poses':[]}
    ranges=[]; stamps=[]
    with rosbag.Bag(str(f)) as b:
        start=b.get_start_time()
        for i,(topic,buf,stamp) in enumerate(b.read_messages(topics=list(topics),raw=True)):
            if not i%100 and (root.parent/'STOP').exists():raise SystemExit(9)
            r=stamp.to_sec()-start
            cls=topics[topic]
            assert cls._md5sum==buf[2]
            m=cls().deserialize(buf[1])
            if cls==Config:
                events['configs'].append([r,{v.name:v.value for v in m.doubles if 'tolerance' in v.name}])
                continue
            t=m.header.stamp.to_sec()-start
            if cls==LaserScan:
                ranges.append(m.ranges)
                stamps.append([t,r])
                events['scan']=[m.header.frame_id,m.angle_min,m.angle_increment,m.range_min,m.range_max]
            if cls==Odometry:
                p=m.pose.pose;q=p.orientation
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z**2+q.y**2))
                events['poses'].append([t,r,p.position.x,p.position.y,yaw])
            if cls==Plan:
                pts=[[p.pose.position.x,p.pose.position.y] for p in m.poses]
                events['plans'].append([t,r,m.header.frame_id,len(pts),pts[:10],pts[-6:]])
    np.savez_compressed(d/'laser.npz',stamps=np.array(stamps),ranges=np.array(ranges,dtype='f4'))
    out.with_suffix('.part').write_text(json.dumps(events));out.with_suffix('.part').replace(out)
    print(d.name,[len(u) for u in events.values()],len(stamps),flush=True)

if __name__=='__main__':
    for d in sorted((root/'observed').iterdir(),reverse=True):
        reduce(d)
