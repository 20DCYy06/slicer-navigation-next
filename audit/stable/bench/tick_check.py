"""Exercise Plant time integration with real ROS messages, without a Master."""
import math, time
from threading import Lock
from unittest.mock import Mock, patch
import numpy as np
from check_local_ros import Plant
from geometry_msgs.msg import TwistStamped
import rospy

def sample(t, v=0., w=0.):
    m = TwistStamped()
    m.header.stamp = rospy.Time.from_sec(t)
    m.twist.linear.x, m.twist.angular.z = v, w
    return m

p = Plant.__new__(Plant)
p.lock, p.lio, p.gyro_pub, p.publish_scan = Lock(), Mock(), None, False
p.base_to_imu = np.eye(4)
p.x = p.y = p.yaw = 0.
p.last_command, p.last_tick, p.motion_count = None, 10., 0
def tick(t):
    with patch("check_local_ros.time.monotonic", return_value=t), \
         patch("check_local_ros.rospy.Time.now", return_value=rospy.Time.from_sec(t)):
        p.tick(None)
p.on_velocity(sample(10.,w=.6))
tick(10.19)
print('190ms', p.yaw, 'expected', .114)
assert abs(p.yaw-.114)<1e-8
p.on_velocity(sample(10.2,w=.3))
p.on_velocity(sample(10.26))
tick(10.36)
print('two updates',p.yaw,'expected',.138)
assert abs(p.yaw-.138)<1e-8
p.on_velocity(sample(10.4,v=.4))
tick(10.78)
tick(11.)
print('stale',math.hypot(p.x,p.y),'expected',.10)
assert abs(math.hypot(p.x,p.y)-.1)<1e-8
