"""Exercise installed ROS1 nodes through an isolated mock chassis. SI coordinates."""
import csv,json,os,math,time,sys,threading
from pathlib import Path
import numpy as np
import actionlib,rospy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path as RosPath, OccupancyGrid, Odometry
from rospy.numpy_msg import numpy_msg
from diagnostic_msgs.msg import DiagnosticArray
from slicer_interfaces.msg import NavigateToPointAction, UgvStatus, NavigationVelocity
from slicer_interfaces.srv import Control
from slicer_navigation.msg import PlannerVelocity
from check_local_ros import Plant, goal, wait_for
from geometry_msgs.msg import TwistStamped

out=Path(os.environ['ST_RESULT']) if __name__=='__main__' else None
# Rectangles. No obstacle locations are sent to navigation.
wall=lambda y: (.45,y-.035,3.25,y+.035)
SCENES={
 'open':((5.,0.),[]),
 'diagonal':((3.,1.8),[]),
 'left':((0.,1.6),[]),
 'outage':((0.,3.2),[]),
 'loss':((4.,0.),[]),
 'turnloss':((0.,2.2),[]),
 'right':((0.,-1.6),[]),
 'behind':((-2.2,-.6),[]),
 'short':((.68,.07),[]),
 'slant':((2.35,1.85),[]),
 'slant_r':((2.27,-1.96),[]),
 'turn_in':((2.4,1.94),[(.72,-1.22,.82,.26)]),
 'shallow':((2.,.52),[]),
 'across':((4.,0.),[(1.65,-.60,1.74,.45)]),
 'aisle':((3.8,0.),[wall(-.46),wall(.46)]),
 'offset':((3.8,.16),[wall(-.30),wall(.62)]),
 'board':((3.4,0.),[]),
 'gap':((3.6,0.),[]),
 'blocked':((3.6,0.),[(1.8,-5.,1.9,5.)]),
 'appear':((4.,0.),[]),
 'late':((4.,0.),[]),
 'kink':((4.8,.3),[(1.4,-2.,1.5,.25),(3.5,-.12,3.6,2.)]),
 'side':((3.1,-1.2),[(.85,-1.8,.96,-.25),(1.95,.3,2.9,.42)]),
 'corner':((3.2,1.55),[(1.55,.45,3.7,.55),(1.55,-2,1.65,.45)]),
 'wallend':((2.20,.03),[(2.25,-1.,2.34,1.2)]),
 'heading':((1.35,.55,1.25),[]),
 # Frozen after 333c978 packaging. Only synthetic lidar receives these surfaces.
 'lane100':((4.12,-.11),[wall(-.715),wall(.355)]),
 'lane130':((4.45,.83),[wall(-.405),wall(.965)]),
 'island':((4.55,-.22),[(1.51,-.56,2.76,.91),(2.01,-2.45,3.95,-1.65)]),
 'recess':((3.62,.12),[(.64,1.04,2.68,1.14),(.64,-.89,2.68,-.79),(2.58,-.79,2.68,1.04)]),
}
# Held-out sequences use consecutive public actions in one unchanged ROS session.
TOURS={
 'lap':[(3.72,.71),(3.49,3.21),(-.91,2.78),(0.,0.)],
 'outback':[(4.77,.13),(0.,0.)],
 'weave':[(5.59,-.57),(2.92,.97),(-.23,1.15)],
}
SCENES.update({
 'lap':(TOURS['lap'][0],[(1.05,1.31,2.72,2.12)]),
 'outback':(TOURS['outback'][0],[(1.,-.39,3.64,-.32),(1.,.53,3.64,.60)]),
 'weave':(TOURS['weave'][0],[(1.79,-3.5,1.86,.55),(3.87,-1.45,3.94,3.85)]),
})
ROOM=[(-6,-5,-5.9,5),(8,-5,8.1,5),(-6,4.95,8,5),(-6,-5,8,-4.95)]
def scene(name,elapsed,appear=None):
 boxes=SCENES[name][1]
 if name=='board' and 3.3<=elapsed<6.0:boxes=[(1.92,-.7,2.,.7)]
 if appear is not None and appear<=elapsed<appear+3.5:
  face={'appear':2.3,'late':2.15}[name]
  boxes=[(face,-.8,face+.08,.8)]
 return boxes+ROOM

def ranges(pose,boxes):
 # Raycast at laser origin, bin wrt base_link like cloud_to_scan.
 x,y,a=pose
 ox,oy=x+.06*math.cos(a),y+.06*math.sin(a)
 angles=BEAMS+a
 ix,iy=1./np.cos(angles),1./np.sin(angles)
 r=np.full(len(ix),np.inf)
 for xmin,ymin,xmax,ymax in boxes:
  u,v=(xmin-ox)*ix,(xmax-ox)*ix
  w,z=(ymin-oy)*iy,(ymax-oy)*iy
  d=np.maximum(np.minimum(u,v),np.minimum(w,z))
  reach=np.minimum(np.maximum(u,v),np.maximum(w,z))
  np.minimum(r,d,out=r,where=(d>=0)&(reach>=d))
 # Synthetic fixed rear occlusion, with no artificial returns for missing rays.
 good=(r>=.30)&(r<45)&(abs(BEAMS)<math.radians(151))
 xx,yy=.06+r[good]*np.cos(BEAMS[good]),r[good]*np.sin(BEAMS[good])
 rg=np.full(720,np.inf)
 np.minimum.at(rg,((np.arctan2(yy,xx)+math.pi)*720/math.tau).astype(int)%720,np.hypot(xx,yy))
 return rg.tolist()
BEAMS=np.linspace(-math.pi,math.pi,2880,endpoint=False)+math.pi/2880

class World(Plant):
 def on_velocity(self,msg):
  if not self.delayed:super().on_velocity(msg)
 def measured(self,msg):
  if msg.velocity_valid:super().on_velocity(msg.velocity)
 def __init__(self,name):
  self.delayed=os.getenv('COAST')=='1'
  self.scene=name;self.start=math.inf;self.appear=None;self.poses=[];self.ticks=0
  self.outage=float(os.getenv('TEST_DROP_SEC','9.88')) if name in ('outage','loss','turnloss') else 0.
  self.cut={'outage':8.,'turnloss':1.75,'loss':3.5}.get(name,math.inf)
  self.returns=[]
  self.raw=rospy.Publisher('/scan_raw',LaserScan,queue_size=1)
  super().__init__(publish_gyro=True)
  self.publish_scan=False
  self.scan.unregister()
  bias=math.radians(float(os.getenv('TEST_GYRO_DPS','0')))
  if bias:
   gyro=self.gyro_pub.publish
   def biased(m):
    w=m.angular_velocity
    w.x,w.y,w.z=np.array([w.x,w.y,w.z])+bias*self.base_to_imu[2,:3]
    gyro(m)
   self.gyro_pub.publish=biased
  if os.getenv('TEST_LIO_10HZ')=='1':
   send=self.lio.publish
   self.pending=None
   def lower_rate(m):
    # Record at 10 Hz, deliver one 50 ms tick later.
    if self.pending is None:self.pending=m
    else:send(self.pending);self.pending=None
   self.lio.publish=lower_rate
  if self.outage:
   emit=self.lio.publish
   def drop_odom(m):
    if self.missing(m.header.stamp.to_sec()-self.start):
     self.pending=None
    else:emit(m)
   self.lio.publish=drop_odom
  if self.delayed:self.sensed=rospy.Subscriber('/ugv/internal/driver_status',UgvStatus,self.measured,queue_size=1,tcp_nodelay=True)
 def missing(self,e):
  return self.cut<=e<self.cut+self.outage
 def tick(self,event):
  super().tick(event)
  with self.lock:pose=self.x,self.y,self.yaw
  now=rospy.Time.now()
  e=now.to_sec()-self.start
  if self.scene in ('appear','late') and self.appear is None and e>=0 and pose[0]>=1.50:
   stamp,x,_,_=self.poses[-1]
   self.appear=stamp-self.start+(now.to_sec()-stamp)*(1.5-x)/(pose[0]-x)
  self.poses.append((now.to_sec(),*pose));self.ticks+=1
  if self.ticks%2:return
  if self.missing(e) or (self.scene=='gap' and 3.0<=e<3.9):return
  t,x,y,a=self.poses[-2]
  msg=LaserScan(angle_min=-math.pi,angle_max=math.pi,angle_increment=math.tau/720,range_min=.05,range_max=45.,scan_time=.1)
  msg.header.stamp=rospy.Time.from_sec(t);msg.header.frame_id='base_link'
  msg.ranges=ranges((x,y,a),scene(self.scene,t-self.start,self.appear))
  self.raw.publish(msg)
  if self.scene in ('appear','late','board'):
   center=np.array(msg.ranges[347:374])
   self.returns.append((t,rospy.Time.now().to_sec(),x,y,a,np.isfinite(center).sum(),np.min(center)))

def process_snapshot():
 # PID namespace of this particular test. Sum of RSS double counts shared pages.
 import psutil
 data={}
 for proc in psutil.process_iter(['pid','name','cpu_times','memory_info','cmdline']):
  info=proc.info
  if info['pid']==os.getpid() or not info['cpu_times'] or not info['memory_info']:continue
  label=next((s.split(':=')[1] for s in (info['cmdline'] or []) if s.startswith('__name:=')),info['name'])
  c=info['cpu_times']
  data[proc.pid]=(label,c.user+c.system,info['memory_info'].rss/1048576.)
 return data

def main(name):
 assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:12130'
 assert not Path('/dev/c30d').exists() and not Path('/dev/input').exists()
 rospy.init_node('installed_teb_bench',argv=[sys.argv[0],'/scan:=/unconnected_plant_scan'])
 assert rospy.get_param('/slicer_base_driver/mock') is True
 p=World(name);maps=[];plans=[];status=[];body=[];planner=[];guard=[];base=[]
 def local(m):
  # Observer only. Record complete cross-sections in odom near the synthetic panel.
  pos=m.info.origin.position
  a=m.data.reshape(m.info.height,m.info.width)
  f={'appear':2.30,'late':2.15,'board':1.92}[name]
  x=int((f-pos.x)/m.info.resolution);y=int((0.-pos.y)/m.info.resolution)
  stride=round(.05/m.info.resolution)
  half=17*stride
  area=a[y-half:y+half,x-2*stride:x+2*stride+1]
  center=area[half-4*stride:half+4*stride]
  maps.append((m.header.stamp.to_sec(),rospy.Time.now().to_sec(),pos.x,pos.y,
               (area==100).sum(),(center==100).sum(),(center<0).sum(),
               *(area.max(axis=1).tolist())))
 def plan(m):
  plans.append((rospy.Time.now().to_sec(),m.header.stamp.to_sec(),m.header.frame_id,[(q.pose.position.x,q.pose.position.y) for q in m.poses]))
 def g(m):
  for s in m.status:
   a={v.key:v.value for v in s.values}
   guard.append([m.header.stamp.to_sec(),s.message]+[a.get(k,'')for k in ('trigger','costmap_stamp_s','requested_v_mps','requested_w_radps','output_v_mps','output_w_radps','elapsed_ms')])
 def read(dst):
  def add(m):dst.append((m.header.stamp.to_sec(),m.twist.linear.x,m.twist.angular.z))
  return add
 nav=[];lio=[];relative=[];estimated=[];continuous=[]
 def estimate(dst):
  def add(m):
   p=m.pose.pose.position
   q=m.pose.pose.orientation
   w=m.twist.twist
   dst.append((m.header.stamp.to_sec(),rospy.Time.now().to_sec(),p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z**2+q.y**2)),w.linear.x,w.linear.y,w.angular.z))
  return add
 def yaw(dst):
  def add(m):
   q=m.pose.pose.orientation
   dst.append((m.header.stamp.to_sec(),rospy.Time.now().to_sec(),math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z**2+q.y**2))))
  return add
 subs=[rospy.Subscriber('/ugv/internal/move_base/GlobalPlanner/plan',RosPath,plan,queue_size=1),
  rospy.Subscriber('/ugv/internal/nav_velocity',NavigationVelocity,read(nav)),
  rospy.Subscriber('/lio/odom',Odometry,yaw(lio)),
  rospy.Subscriber('/ugv/internal/relative_odom',Odometry,yaw(relative)),
  rospy.Subscriber('/ugv/status',UgvStatus,status.append),rospy.Subscriber('/ugv/internal/base_status',UgvStatus,base.append),
  rospy.Subscriber('/ugv/internal/body_velocity',TwistStamped,read(body)),
  rospy.Subscriber('/ugv/internal/move_base/TebLocalPlannerROS/command',PlannerVelocity,read(planner)),
  rospy.Subscriber('/ugv/internal/guard_debug',DiagnosticArray,g)]
 if p.outage or name in TOURS:
  subs.extend([rospy.Subscriber('/odometry/global',Odometry,estimate(estimated),queue_size=5),
               rospy.Subscriber('/odom',Odometry,estimate(continuous),queue_size=5)])
 if name in ('appear','late','board'):
  subs.append(rospy.Subscriber('/ugv/internal/move_base/local_costmap/costmap',numpy_msg(OccupancyGrid),local,queue_size=1,buff_size=4*1024**2))
 c=actionlib.ActionClient('/ugv/navigate',NavigateToPointAction)
 try:
  assert c.wait_for_server(rospy.Duration(20))
  wait_for(lambda: status and status[-1].pose_valid and status[-1].stopped and len(guard)>5,15)
  wait_for(lambda:rospy.get_param('/ugv/internal/move_base/GlobalPlanner/lethal_cost',None) is not None,15)
  time.sleep(1.3)
  from subprocess import check_output
  for key in ('motion','internal/move_base'):
   (out/(key.split('/')[-1]+'-ready.yaml')).write_bytes(check_output(['rosparam','get','/ugv/'+key]))
  assert rospy.ServiceProxy('/ugv/control/release',Control)().accepted
  wait_for(lambda: not status[-1].hold);assert p.motion_count==0
  if name in TOURS:
   from score import stats
  for index,target in enumerate(TOURS.get(name,[SCENES[name][0]]),1):
   if Path(os.environ['A'],'STOP').exists(): raise InterruptedError('study paused')
   dest=out if name not in TOURS else out/f"leg-{index}"
   dest.mkdir(exist_ok=True)
   since=0. if index==1 else rospy.Time.now().to_sec()
   origin=[p.x,p.y,p.yaw]
   req=goal(*target[:2]);req.timeout=rospy.Duration(34)
   if len(target)==3:
    req.has_yaw=True;req.local_target.pose.orientation.w=math.cos(target[2]/2);req.local_target.pose.orientation.z=math.sin(target[2]/2);req.yaw_tolerance_rad=.2
   at_start=process_snapshot()
   p.start=rospy.Time.now().to_sec()
   h=c.send_goal(req)
   def done():
    if Path(os.environ['A'],'STOP').exists():h.cancel();raise InterruptedError('study paused')
    return h.get_result()
   try:
    wait_for(done,43)
    end=rospy.Time.now().to_sec()
    costs=[(name,round((cpu-at_start[pid][1])/(end-p.start),3),round(rss,2))
           for pid,(name,cpu,rss) in process_snapshot().items() if pid in at_start]
    (dest/'cpu.json').write_text(json.dumps(sorted(costs,key=lambda x:-x[1]),indent=2))
    result=h.get_result();time.sleep(.9)
    summary=dict(scene=name,origin=origin,cut_s=p.cut if p.outage else None,drop_s=p.outage,appear=p.appear,coast=p.delayed,start=p.start,elapsed=end-p.start,code=result.code,reason=result.reason,stopped=result.stop_valid and result.stopped,resid=result.position_error_m if result.position_error_valid else None,truth=[p.x,p.y,p.yaw],target=target)
    print(json.dumps(summary,ensure_ascii=False),flush=True)
    summary.update(profile={k:v for k,v in os.environ.items() if k.startswith('TEST_')})
   finally:
    (dest/'plans.json').write_text(json.dumps([r for r in plans if r[0]>=since]))
    for key,rows in [('estimated',estimated),('continuous',continuous),('nav',nav),('lio_yaw',lio),('relative_yaw',relative),('panel',maps),('returns',p.returns),('pose',p.poses),('body',body),('guard',guard),('planner',planner),('base',[(m.header.stamp.to_sec(),m.active_velocity_source,m.stop_valid,m.stopped,m.reason)for m in base]),('status',[(m.header.stamp.to_sec(),m.phase,m.navigation_reason,m.pose_valid,m.stopped)for m in status])]:
     with (dest/(key+'.csv')).open('w') as f:csv.writer(f).writerows([r for r in rows if r[0]>=since])
   (dest/'trial.json').write_text(json.dumps(summary,indent=2))
   if name in TOURS:
    evaluation=stats(dest)
    (dest/'score.json').write_text(json.dumps(evaluation,indent=2))
    (dest/'revision').write_text((out/'revision').read_text())
    (dest/'finished').touch()
    if not evaluation["success"]: break
 finally:
  p.stop()
if __name__=='__main__':main(sys.argv[1])
