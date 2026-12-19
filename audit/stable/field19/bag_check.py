"""Short field checks on a closed native bag, without a ROS connection."""
import sys,rosbag,math
from pathlib import Path
from datetime import datetime,timezone
from collections import Counter
from statistics import median

def check(name):
    if Path(name).suffix!='.bag':
        raise SystemExit('wait for a closed segment')
    with rosbag.Bag(name) as bag:
        span=bag.get_end_time()-bag.get_start_time()
        print(Path(name).name,'UTC',datetime.fromtimestamp(bag.get_start_time(),timezone.utc).isoformat(),round(span,1),'s',round(Path(name).stat().st_size/2**20,1),'MiB')
        actual=bag.get_type_and_topic_info().topics
        for key in sorted(actual):
            info=actual[key]
            if info.message_count:
                print(key,info.message_count,round(info.message_count/max(span,.01),2))
        times={}
        for topic,data,receipt in bag.read_messages(topics=['/livox/lidar','/livox/imu','/lio/odom','/scan','/ugv/internal/mcu_feedback','/tf','/ugv/internal/body_velocity'],raw=True):
            import struct
            if topic=='/tf':continue
            seq,sec,nsec=struct.unpack_from('<III',data[1])
            if not sec:continue
            time=sec+nsec/1e9
            times.setdefault(topic,[]).append((time,receipt.to_sec()-time,seq))
        for k,v in times.items():
            if len(v)>1:
                print('timing',k,'age_median_ms',round(median(i[1] for i in v)*1000,1),
                      'max_interval_ms',round(max(b[0]-a[0] for a,b in zip(v,v[1:]))*1000,1),
                      'seq_gaps',sum(b[2]!=a[2]+1 for a,b in zip(v,v[1:])))
        states=[]
        for topic,msg,receipt in bag.read_messages(topics=['/ugv/status','/ugv/navigate/goal','/ugv/navigate/result','/ugv/internal/move_base/goal']):
            if topic.endswith('/goal'):
                q=msg.goal.local_target if topic.startswith('/ugv/navigate/') else msg.goal.target_pose
                print('goal',topic,receipt.to_sec(),round(q.pose.position.x,3),round(q.pose.position.y,3))
            elif topic.endswith('/result'):
                print('result',receipt.to_sec(),msg.result.code,msg.result.reason,msg.result.stopped)
            else:states.append(msg)
        if states:
            print('states',Counter((m.hold,m.stopped,m.active_velocity_source,m.gnss_fix_type) for m in states))
            print('peak v w',*[round(max(abs(f(m.velocity.twist)) for m in states),3) for f in (lambda v:v.linear.x,lambda v:v.angular.z)])
for name in sys.argv[1:]:
    check(name)
