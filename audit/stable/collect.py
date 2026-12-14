"""Read-only field reduction. No ROS node or network. Per-bag atomic checkpoints."""
import csv,os,json,sys
from pathlib import Path
from collections import defaultdict
import rosbag,yaml,math
from tf.transformations import euler_from_quaternion
from sensor_msgs.msg import LaserScan
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from slicer_interfaces.msg import UgvStatus,NavigationVelocity,NavigateToPointActionGoal,NavigateToPointActionResult
S=Path(__file__).parent;T=S/'observed';T.mkdir(exist_ok=True)
def yaw(p):
 q=p.orientation;return euler_from_quaternion([q.x,q.y,q.z,q.w])[2]
def vel(v):return [v.linear.x,v.angular.z]
def collect(f):
 dst=T/f.parent.name
 if (dst/'meta.json').exists():return
 dst.mkdir(exist_ok=True)
 run=json.load((f.parent/'run.json').open())
 d=defaultdict(list);tick=None
 types={'/ugv/internal/'+k:v for k,v in [('base_status',UgvStatus),('body_velocity',TwistStamped),('nav_velocity',NavigationVelocity),('mcu_feedback',DiagnosticArray)]}
 types.update({'/ugv/navigate/goal':NavigateToPointActionGoal,'/ugv/navigate/result':NavigateToPointActionResult,'/scan':LaserScan,'/lio/odom':Odometry,'/odom':Odometry})
 print('reading',f.parent.name,flush=True)
 with rosbag.Bag(str(f))as b:
  t0=b.get_start_time()
  for i,(topic,buf,recv)in enumerate(b.read_messages(topics=list(types),raw=True)):
   if not i%100 and (S.parent/'STOP').exists():sys.exit(9)
   if types[topic]._md5sum!=buf[2]:continue
   m=types[topic]().deserialize(buf[1]);tr=recv.to_sec()-t0;t=m.header.stamp.to_sec()-t0
   k=topic.split('/')[-1]
   if k=='base_status':row=[m.velocity.header.stamp.to_sec()-t0]+vel(m.velocity.twist)+[int(m.velocity_valid),int(m.base_online),int(m.stopped and m.stop_valid),m.active_velocity_source,m.reason]
   elif k in ('body_velocity','nav_velocity'):row=vel(m.twist)
   elif k=='mcu_feedback':
    a={q.key:q.value for v in m.status if v.name=='C30D telemetry' for q in v.values}
    if a.get('body_fresh')!='True' or a.get('body_mcu_tick_us')in (None,tick):continue
    tick=a['body_mcu_tick_us']
    row=[float(a[u])for u in ('body_vx_mps','body_wz_rps','body_target_vx_mps','body_target_wz_rps','wheel_command_ack_seq')]+[tick]
   elif k=='goal':row=[m.goal_id.id,m.goal.mode,int(m.goal.has_yaw),m.goal.xy_tolerance_m,m.goal.timeout.to_sec()]
   elif k=='result':row=[m.status.goal_id.id,m.result.code,int(m.result.stopped and m.result.stop_valid),m.result.position_error_m if m.result.position_error_valid else '',m.result.reason]
   elif k=='scan':
    row=[len(m.ranges),sum(map(math.isfinite,m.ranges))]
   elif k=='odom':
    k=topic.lstrip('/').replace('/','_')
    q=m.pose.pose;row=[q.position.x,q.position.y,yaw(q)]+vel(m.twist.twist)
   d[k].append([t,tr]+row)
  meta=dict(duration=b.get_end_time()-t0,rev=run['source_revision'],motion=yaml.safe_load((f.parent/'motion.yaml').read_text()),counts={k:len(v)for k,v in d.items()})
 for k,v in d.items():
  with (dst/(k+'.csv')).open('w')as out:csv.writer(out).writerows(v)
 (dst/'meta.tmp').write_text(json.dumps(meta));(dst/'meta.tmp').replace(dst/'meta.json')
 print(f.parent.name,meta['counts'],flush=True)
if __name__=='__main__':
 for f in sorted((Path.home()/'.local/share/slicer/field-data').glob('*/navigation.bag'),reverse=True):
  if f.parent.name>='20261208':collect(f)
