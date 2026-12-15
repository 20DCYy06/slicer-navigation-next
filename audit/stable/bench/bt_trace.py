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
action=test.verify_actions
def observed(plant, clients, public, grid_messages):
    global p, t0, status, grids, samples, scans
    p=plant
    status=[];grids=[];samples=[];scans=[];t0=rospy.Time.now().to_sec()
    timer=rospy.Timer(rospy.Duration(.02),tick)
    listeners=[rospy.Subscriber('/ugv/internal/move_base/local_costmap/costmap',numpy_msg(test.OccupancyGrid),grid,queue_size=1,buff_size=4000000),
               rospy.Subscriber('/ugv/internal/base_status',UgvStatus,info),
               rospy.Subscriber('/scan',LaserScan,scan)]
    try: action(plant,clients,public,grid_messages)
    finally:
        timer.shutdown();timer.join(timeout=.5)
        for sub in listeners:sub.unregister()
        for label,rows in [('grid',grids),('pose',samples),('status',status),('scan',scans)]:
            with (out/(label+'.csv')).open('w') as f:csv.writer(f).writerows(rows)
        print('wall geometry',samples[0][1:6] if samples else [],'min gap',min((q[5] for q in samples),default=None),flush=True)
        if samples:assert min(q[5]for q in samples)>0.,'swept nose vs wall'

def tick(_):
    with p.lock:
        f,x,y,yaw,cmd=p.wall_x,p.x,p.y,p.yaw,p.last_command
    if f is not None and cmd is not None:
        front=x+max(.115*math.cos(yaw),-.175*math.cos(yaw))+.180*abs(math.sin(yaw))
        samples.append([rospy.Time.now().to_sec()-t0,x,y,yaw,f,f-front,cmd.twist.linear.x,cmd.twist.angular.z])
def grid(m):
    with p.lock:x,y=p.x,p.y
    res=m.info.resolution
    i=int((x-m.info.origin.position.x)/res);j=int((y-m.info.origin.position.y)/res)
    if i<20 or j<20 or i+20>=m.info.width or j+20>=m.info.height:return
    # rospy shares the original test's tuple subscription. Copy just the ROI.
    b=np.asarray([m.data[l*m.info.width+i-15:l*m.info.width+i+16] for l in range(j-5,j+6)])
    a=b[4:7].max(axis=0)
    grids.append([m.header.stamp.to_sec()-t0,rospy.Time.now().to_sec()-t0,x,y,
        m.info.origin.position.x+res*(i-15),res,(b==100).sum(),*(int(v) for v in a)])
def scan(m):
    scans.append([m.header.stamp.to_sec()-t0,rospy.Time.now().to_sec()-t0,m.ranges[len(m.ranges)//2]])
def info(m):
    status.append([m.header.stamp.to_sec()-t0,m.active_velocity_source,m.stopped,m.reason])
test.verify_actions=observed
test.main()
