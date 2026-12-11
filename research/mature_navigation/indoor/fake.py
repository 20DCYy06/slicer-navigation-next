"""Simulated room scans and localization driven by the existing mock C30D's feedback."""
import json
import math
import os
from pathlib import Path
import sys
import signal
import time

import actionlib
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointGoal, UgvStatus
from slicer_interfaces.srv import Control
from std_msgs.msg import Bool


def transform(stamp, parent, child, x=0., y=0., z=0., yaw=0.):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
    return t


def plant():
    feedback = [0., 0.]
    def wheel(msg):
        feedback[:] = [msg.twist.twist.linear.x, msg.twist.twist.angular.z]
    rospy.Subscriber('/ugv/internal/wheel_odom', Odometry, wheel, queue_size=1)
    odoms = [rospy.Publisher(k, Odometry, queue_size=2) for k in ('/odom','/lio/odom','/odometry/global')]
    lasers = [rospy.Publisher(name,LaserScan,queue_size=1) for name in ('/scan','/scan_raw')]
    cloud = rospy.Publisher('/cloud_registered_body',PointCloud2,queue_size=1)
    fixed, tf = tf2_ros.StaticTransformBroadcaster(), tf2_ros.TransformBroadcaster()
    now = rospy.Time.now()
    fixed.sendTransform([transform(now,'map','odom'),transform(now,'base_link','laser_link',.06,0.,.115)])
    angles = np.deg2rad(np.arange(-180.,180.,.5))
    x = y = h = 0.
    last, tick = time.monotonic(), 0
    rate = rospy.Rate(25)
    while not rospy.is_shutdown():
        stamp, now = rospy.Time.now(), time.monotonic()
        dt, last = min(now-last,.12), now
        v,w = feedback
        x += v*dt*math.cos(h+w*dt/2)
        y += v*dt*math.sin(h+w*dt/2)
        h += w*dt
        pose = transform(stamp,'odom','base_link',x,y,0.,h)
        tf.sendTransform(pose)
        odom = Odometry(header=pose.header, child_frame_id='base_link')
        odom.pose.pose.position.x, odom.pose.pose.position.y = x,y
        odom.pose.pose.orientation = pose.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v,w
        for pub in odoms:
            odom.header.frame_id = 'map' if pub is odoms[-1] else 'odom'
            pub.publish(odom)
        if tick % 2 == 0:
            # Intersect base-frame virtual scan bearings with the four walls;
            # with a convex empty room all selected endpoints are lidar-visible.
            ca,sa = np.cos(h+angles),np.sin(h+angles)
            with np.errstate(divide='ignore'):
                ranges = np.minimum(np.maximum((3.-x)/ca,(-3.-x)/ca),
                                    np.maximum((2.-y)/sa,(-2.-y)/sa))
            ranges[np.abs(angles)>math.radians(135)] = np.nan
            scan = LaserScan()
            scan.header.stamp,scan.header.frame_id=stamp,'base_link'
            scan.angle_min,scan.angle_max,scan.angle_increment=angles[0],angles[-1],math.radians(.5)
            scan.range_min,scan.range_max,scan.ranges=.05,20.,ranges.tolist()
            for laser in lasers: laser.publish(scan)
            emitted = np.isfinite(ranges)
            cloud.publish(point_cloud2.create_cloud_xyz32(scan.header, np.column_stack((
                ranges[emitted]*np.cos(angles[emitted]), ranges[emitted]*np.sin(angles[emitted]),
                np.full(emitted.sum(),.115)))))
        tick += 1
        rate.sleep()


def wait(check, seconds, what):
    end=time.monotonic()+seconds
    while not rospy.is_shutdown() and time.monotonic()<end:
        if check(): return
        time.sleep(.03)
    raise RuntimeError('timed out: '+what)


def exercise(folder, bridge_pid):
    base = rospy.wait_for_message('/ugv/internal/driver_status', UgvStatus, timeout=10)
    if not base.reason.startswith('simulated') or not rospy.get_param('/slicer_base_driver/mock',False):
        raise RuntimeError('fake exercise requires the mock C30D')
    robot, body, positions = {}, [], []
    rospy.Subscriber('/ugv/internal/base_status', UgvStatus, lambda m: robot.update(base=m),queue_size=1)
    rospy.Subscriber('/ugv/internal/body_velocity', TwistStamped, lambda m: body.append(
        (time.monotonic(),m.twist.linear.x,m.twist.angular.z)),queue_size=20)
    rospy.Subscriber('/odometry/global',Odometry,lambda m: positions.append(
        (m.pose.pose.position.x,m.pose.pose.position.y)),queue_size=5)
    manual=rospy.Publisher('/ugv/internal/manual_override', Bool, queue_size=1)
    estop=rospy.Publisher('/cup_nav/emergency_stop', Bool, queue_size=1)
    client=actionlib.SimpleActionClient('/ugv/navigate',NavigateToPointAction)
    if not client.wait_for_server(rospy.Duration(55)): raise RuntimeError('no /ugv/navigate')
    from supervise import wait_for_goal_recorder
    wait_for_goal_recorder(client)
    wait(lambda:'base' in robot and robot['base'].hold and robot['base'].stopped and positions,8,'initial Hold and measured stop')
    hold=rospy.ServiceProxy('/ugv/control/hold',Control)
    release=rospy.ServiceProxy('/ugv/control/release',Control)
    report={}
    def send(distance):
        g=NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE,xy_tolerance_m=.08,timeout=rospy.Duration(40))
        g.local_target.header.frame_id='map'; g.local_target.pose.orientation.w=1.
        g.local_target.pose.position.x=positions[-1][0]+distance
        g.local_target.pose.position.y=positions[-1][1]
        client.send_goal(g)
    def result(label):
        if not client.wait_for_result(rospy.Duration(44)): raise RuntimeError('no action result for '+label)
        r=client.get_result()
        report[label]=dict(code=r.code,reason=r.reason,stop_valid=r.stop_valid,stopped=r.stopped,
                           pose=list(positions[-1]),body_samples=len(body))
        (folder/'fake_result.json').write_text(json.dumps(report,indent=2))
        return r
    def wait_moving():
        start=time.monotonic()
        wait(lambda:any(t>start and v>.02 for t,v,w in body[-10:]),25,'fresh authorized forward motion')
    def release_ready():
        assert release().accepted
        wait(lambda:not robot['base'].hold and not robot['base'].manual_override,3,'released Mux status')
        time.sleep(.10)
    release_ready()
    send(.65)
    assert result('arrive').code==0 and report['arrive']['stopped'],report
    # Suspend only the private test bridge while the mock wheels are moving.
    # Mux must age out its input even when the action owner cannot send a stop.
    send(.90)
    wait_moving()
    suspended=time.monotonic()
    os.kill(bridge_pid,signal.SIGSTOP)
    try:
        wait(lambda:any(t>suspended and abs(v)+abs(w)<1e-8 for t,v,w in body),.6,'Mux command timeout')
        wait(lambda:robot['base'].stop_valid and robot['base'].stopped,3.,'mock feedback standstill on timeout')
        report['timeout']={'first_zero_s':next(t-suspended for t,v,w in body
                if t>suspended and abs(v)+abs(w)<1e-8),'stopped':True}
        assert hold().accepted
    finally:
        resumed=time.monotonic()
        os.kill(bridge_pid,signal.SIGCONT)
    r=result('resume_while_held')
    # SIGSTOP suspends the ROS1 feedback subscribers as well as the command
    # owner. Any of these independent gates can be the first terminal condition.
    stale_feedback = ((r.code==7 and 'stale' in r.reason)
                      or (r.code==10 and r.reason=='Base feedback unavailable')
                      or (r.code==4 and r.reason=='Fresh localization, lidar scan and costmap are required'))
    assert r.stop_valid and r.stopped and (r.code==14 or stale_feedback),report
    wait(lambda:robot['base'].hold and not robot['base'].nav_goal_id,3,'old authority revoked')
    time.sleep(.25)
    assert all(v==w==0. for t,v,w in body if t>=resumed),report
    release_ready()
    for label,interrupt in [('cancel',client.cancel_goal),('hold',hold),
                            ('manual',lambda:manual.publish(True)),('estop',lambda:estop.publish(True))]:
        send(.9)
        wait_moving()
        interrupted=time.monotonic()
        interrupt()
        r=result(label)
        assert r.code=={'cancel':1,'hold':14,'manual':8,'estop':9}[label],report
        wait(lambda:robot['base'].stop_valid and robot['base'].stopped,4,'measured stopped after '+label)
        end=time.monotonic()
        report[label]['measured_stop_after_interrupt_s']=end-interrupted
        report[label]['measured_stopped_after_interrupt']=True
        time.sleep(.35)
        assert all(abs(v)+abs(w)<1e-8 for t,v,w in body if t>end)
        report[label]['first_zero_s']=next(t-interrupted for t,v,w in body
                                          if t>=interrupted and abs(v)+abs(w)<1e-8)
        if label in ('hold','manual'): release_ready()
    report['max_v']=max(abs(v) for _,v,w in body)
    report['max_w']=max(abs(w) for _,v,w in body)
    assert 0.02 < report['max_v'] <= .1201 and report['max_w']<=.3501
    (folder/'fake_result.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':
    if os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:11479' or Path('/dev/c30d').exists():
        raise SystemExit('mock-only program refuses the field ROS master')
    mode=sys.argv[1]
    rospy.init_node('slicer_indoor_fake_'+mode)
    if mode=='plant': plant()
    else: exercise(Path(sys.argv[2]),int(sys.argv[3]))
