"""Observe the original TEB round trip on the isolated mock only, keeping all assertions."""
import csv
import os
from pathlib import Path

import rospy
from slicer_interfaces.msg import NavigationVelocity, NavigateToPointActionFeedback, UgvStatus
import check_teb_ros as test

assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:12130' and not Path('/dev/c30d').exists()
rows = []
def log(key, stamp, v, w, detail):
    rows.append((rospy.Time.now().to_sec(),stamp.to_sec(),key,v,w,detail))

class Measured(test.MotionPlant):
    def __init__(self):
        super().__init__()
        self.listeners = [
            rospy.Subscriber('/ugv/internal/base_status',UgvStatus, self.status,queue_size=10),
            rospy.Subscriber('/ugv/internal/nav_velocity',NavigationVelocity, self.nav,queue_size=10),
            rospy.Subscriber('/ugv/navigate/feedback',NavigateToPointActionFeedback,
                             lambda m:log('phase', m.header.stamp,m.feedback.phase,0,m.feedback.reason))]

    def status(self,m):
        log('stop',m.header.stamp,int(m.stop_valid),int(m.stopped),m.reason)

    def nav(self,m):
        log('nav',m.header.stamp,m.twist.linear.x,m.twist.angular.z,m.goal_id)

    def on_velocity(self,m):
        super().on_velocity(m)
        log('body',m.header.stamp,m.twist.linear.x,m.twist.angular.z,self.yaw)

test.MotionPlant=Measured
try:
    test.main()
finally:
    with (Path(os.environ['ST_RESULT'])/'trace.csv').open('w') as f:
        csv.writer(f).writerows(rows)
