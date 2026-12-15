"""Apply the existing mock BT wall test to either isolated install. Log contact independently."""
import os, csv, time, json, math
from pathlib import Path
import actionlib, rospy
import numpy as np
from rospy.numpy_msg import numpy_msg
import check_bt_motion_ros as test
from slicer_interfaces.msg import UgvStatus
from sensor_msgs.msg import LaserScan

out=Path(os.environ['ST_RESULT'])
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:12130' and not Path('/dev/c30d').exists()
rospy.init_node('wall_evidence')
assert rospy.get_param('/slicer_base_driver/mock',False)
p=test.MotionPlant()
status=[];grids=[];samples=[];scans=[];t0=rospy.Time.now().to_sec()
def tick(_):
    with p.lock:
        f,x,y,yaw,cmd=p.wall_x,p.x,p.y,p.yaw,p.last_command
    if f is not None and cmd is not None:
        front=x+max(.115*math.cos(yaw),-.175*math.cos(yaw))+.180*abs(math.sin(yaw))
        samples.append([rospy.Time.now().to_sec()-t0,x,y,yaw,f,f-front,cmd.twist.linear.x,cmd.twist.angular.z])
def grid(m):
    with p.lock:x,y=p.x,p.y
    z=m.data.reshape(m.info.height,m.info.width)
    res=m.info.resolution
    i=int((x-m.info.origin.position.x)/res);j=int((y-m.info.origin.position.y)/res)
    if i<20 or j<20 or i+20>=m.info.width or j+20>=m.info.height:return
    a=z[j-1:j+2,i-15:i+16].max(axis=0)
    b=z[j-5:j+6,i-15:i+16]
    grids.append([m.header.stamp.to_sec()-t0,rospy.Time.now().to_sec()-t0,x,y,
        m.info.origin.position.x+res*(i-15),res,(b==100).sum(),*(int(v) for v in a)])
def scan(m):
    scans.append([m.header.stamp.to_sec()-t0,rospy.Time.now().to_sec()-t0,m.ranges[len(m.ranges)//2]])
def info(m):
    status.append([m.header.stamp.to_sec()-t0,m.active_velocity_source,m.stopped,m.reason])
timer=rospy.Timer(rospy.Duration(.02),tick)
subs=[rospy.Subscriber('/ugv/internal/move_base/local_costmap/costmap',numpy_msg(test.OccupancyGrid),grid,queue_size=1,buff_size=4000000),
      rospy.Subscriber('/ugv/internal/base_status',UgvStatus,info),
      rospy.Subscriber('/scan',LaserScan,scan)]
clients=[actionlib.ActionClient(name,kind)for name,kind in [
  ('/ugv/base/go',test.BaseGoAction),('/ugv/navigate_direct',test.NavigateDirectAction)]]
events=[]
def act(name,h):
    when=rospy.Time.now().to_sec()-t0
    test.wait_for(h.get_result,25.)
    a=h.get_result()
    events.append([name,when,rospy.Time.now().to_sec()-t0,a.code,a.reason,a.stop_valid and a.stopped,p.x])
    print(events[-1],flush=True)
try:
    for c in clients:assert c.wait_for_server(rospy.Duration(15.))
    test.wait_for(lambda: grids and status and status[-1][2],15)
    assert rospy.ServiceProxy('/ugv/control/release',test.Control)().accepted
    time.sleep(.5)
    with p.lock:p.wall_x=p.x+float(os.getenv('TEST_WALL_X','.42'))
    # Exclude an initially empty map as the explanation.
    test.wait_for(lambda: grids and 100 in grids[-1][7:],4)
    time.sleep(.3)
    act('direct',clients[1].send_goal(test.direct_goal(p.x+.8)))
    if p.x+.115<p.wall_x:
        act('go',clients[0].send_goal(test.go_goal(.8)))
    time.sleep(.4)
finally:
    timer.shutdown();p.scan_timer.shutdown();p.stop()
    for label,rows in [('grid',grids),('pose',samples),('status',status),('scan',scans)]:
        with (out/(label+'.csv')).open('w') as f:csv.writer(f).writerows(rows)
    gap=min((q[5] for q in samples),default=None)
    print("min gap",gap,flush=True)
    (out/'wall.json').write_text(json.dumps(dict(events=events,min_gap=gap),indent=2))
