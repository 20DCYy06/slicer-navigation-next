#!/usr/bin/env python3
"""Drive the real Mux and Guard with synthetic costmap/odometry and a mock driver."""
import os
import time
from urllib.parse import urlsplit

from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rospy
from slicer_interfaces.msg import UgvStatus
import tf2_ros

from check_local_ros import wait_for


def main():
    uri = urlsplit(os.environ.get("ROS_MASTER_URI", ""))
    if uri.hostname != "127.0.0.1" or uri.port in (11311, None):
        raise SystemExit("Use a dedicated loopback ROS Master")
    rospy.init_node("isolated_guard_check")
    assert rospy.get_param("/slicer_base_driver/mock") is True
    grid_pub = rospy.Publisher("/ugv/internal/move_base/local_costmap/costmap", OccupancyGrid, queue_size=1)
    odom_pub = rospy.Publisher("/lio/odom", Odometry, queue_size=1)
    cmd_pub = rospy.Publisher("/ugv/cmd_vel/mission", TwistStamped, queue_size=1)
    tf_pub = tf2_ros.TransformBroadcaster()
    speeds, statuses = [], []
    subscriptions = [
        rospy.Subscriber("/ugv/internal/body_velocity", TwistStamped,
                         lambda m: speeds.append(m.twist.linear.x), queue_size=20),
        rospy.Subscriber("/ugv/internal/base_status", UgvStatus, statuses.append, queue_size=10),
    ]
    wait_for(lambda: statuses and statuses[-1].base_online and all(s.get_num_connections() for s in subscriptions))
    grid = OccupancyGrid()
    grid.header.frame_id = "odom"
    grid.info.width, grid.info.height, grid.info.resolution = 120, 100, .05
    grid.info.origin.position.x, grid.info.origin.position.y = -2., -2.5
    grid.info.origin.orientation.w = 1.
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = "odom", "base_link"
    odom.pose.pose.orientation.w = 1.
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = "odom", "base_link"
    transform.transform.rotation.w = 1.
    command = TwistStamped()
    command.header.frame_id = "base_link"

    def drive(duration, speed, obstacle=None):
        until = time.monotonic() + duration
        next_grid = 0.
        data = [0] * (grid.info.width * grid.info.height)
        if obstacle is not None:
            col = int(round((obstacle + 2.) / .05))
            for row in range(44, 56):
                data[row * grid.info.width + col] = 100
        while time.monotonic() < until:
            stamp = rospy.Time.now()
            odom.header.stamp = transform.header.stamp = command.header.stamp = stamp
            tf_pub.sendTransform(transform)
            odom_pub.publish(odom)
            if time.monotonic() >= next_grid:
                grid.header.stamp, grid.data = stamp, data
                grid_pub.publish(grid)
                next_grid = time.monotonic() + .25
            command.twist.linear.x = speed
            cmd_pub.publish(command)
            time.sleep(.025)

    drive(3., .8)
    assert speeds and speeds[-1] > .78, statuses[-1].reason
    at = len(speeds)
    drive(.55, .20)
    normal = speeds[at:]
    assert .37 < normal[-1] < .49, normal
    assert max(a-b for a,b in zip([.8] + normal, normal)) <= .03501, normal
    drive(1.9, .8)
    assert speeds[-1] > .78, statuses[-1].reason
    at = len(speeds)
    drive(1.1, .8, obstacle=1.2)
    clear = speeds[at:]
    assert min(clear) >= .78, clear
    start = len(statuses)
    at = len(speeds)
    drive(.35, .8, obstacle=.9)
    limited = speeds[at:]
    assert .72 < limited[-1] < .75, limited
    assert any("physical braking budget" in msg.reason for msg in statuses[start:]), statuses[-1].reason
    at = len(speeds)
    start = len(statuses)
    drive(.18, .8, obstacle=.20)
    hard = speeds[at:]
    assert any("HARD_STOP" in m.reason for m in statuses[start:]), [m.reason for m in statuses[start:]]
    assert 0. in hard[:3] and hard[-1] == 0., hard
    print(f"normal down-ramp max {max(a-b for a,b in zip([.8] + normal, normal)):.3f} m/s/tick, "
          f"no repeated-frame approach cap, physical cap {limited[-1]:.3f} m/s, "
          "first occupied hard-stop frame zeroed output")
    drive(.6, 0.)


if __name__ == "__main__":
    main()
