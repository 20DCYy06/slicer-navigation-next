"""Existing MID-360 and navigation records only. Cache message stamps and small numeric channels."""
from pathlib import Path
import json
import numpy as np
import math
import rosbag
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu,LaserScan
root=Path(__file__).resolve().parent
dest=root/'fixtures'
dest.mkdir(exist_ok=True)
topics={'/livox/imu': (Imu,'gyro'),'/ugv/internal/relative_odom':(Odometry,'relative'),
        '/odom':(Odometry,'odom'),'/lio/odom':(Odometry,'lio'),'/scan':(LaserScan,'scan'),
        '/scan_raw':(LaserScan,'raw'),'/ugv/internal/body_velocity':(TwistStamped,'body')}

def reduce(f):
    out=dest/((f.stem if f.stem!='course' else f.parent.name)+'.npz')
    if out.is_file():return
    data={}
    with rosbag.Bag(str(f)) as b:
        start=b.get_start_time()
        for i,(topic,buf,stamp) in enumerate(b.read_messages(topics=list(topics),raw=True)):
            if not i%500 and (root.parent/'STOP').exists():raise SystemExit(9)
            cls,k=topics[topic]
            assert cls._md5sum == buf[2]
            m=cls().deserialize(buf[1])
            rec=[m.header.stamp.to_sec()-start,stamp.to_sec()-start]
            if cls==LaserScan:
                data[k+'_params']=[m.angle_min,m.angle_increment,m.range_min,m.range_max]
                data[k+'_frame']=m.header.frame_id
                data.setdefault(k+'_ranges',[]).append(np.asarray(m.ranges,dtype='f4'))
            elif cls==Odometry:
                p=m.pose.pose;q=p.orientation
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z**2+q.y**2))
                rec.extend([p.position.x,p.position.y,yaw,m.twist.twist.angular.z])
            elif cls==Imu:
                rec.extend([m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z])
            elif cls==TwistStamped:
                rec.extend([m.twist.linear.x,m.twist.angular.z])
            data.setdefault(k,[]).append(rec)
    data['bag_path']=str(f)
    tmp=out.with_suffix('.part.npz')
    np.savez_compressed(tmp,**data)
    tmp.replace(out)
    print(out.stem,len(data.get('gyro',[])),len(data.get('scan',[])),flush=True)
if __name__=='__main__':
    with (root/'logs/recorded-topics.jsonl').open() as file:
        for row in file:
            fn,_,available=json.loads(row)
            if '/livox/imu' in available and 'static-fixtures' not in fn:reduce(Path(fn))
