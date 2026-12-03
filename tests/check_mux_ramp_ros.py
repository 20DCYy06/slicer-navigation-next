#!/usr/bin/env python3
"""Drive the real Mux and Guard with synthetic costmap/odometry and a mock driver."""
import os
import time
from urllib.parse import urlsplit

from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rospy
from sensor_msgs.msg import LaserScan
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
    scan_pub = rospy.Publisher("/scan", LaserScan, queue_size=1)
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
    scan = LaserScan(ranges=[float("nan")])
    scan.header.frame_id = "base_link"
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = "odom", "base_link"
    odom.pose.pose.orientation.w = 1.
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = "odom", "base_link"
    transform.transform.rotation.w = 1.
    command = TwistStamped()
    command.header.frame_id = "base_link"

    def drive(duration, speed, obstacle=None, *, publish_lio=True, advance_scan=True):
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
            if publish_lio:
                odom_pub.publish(odom)
            if advance_scan:
                scan.header.stamp = stamp
            scan_pub.publish(scan)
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
    # Mux clamps each tick duration. Scheduling delays can slow the ramp.
    assert .36 < normal[-1] < .63, normal
    assert max(a-b for a,b in zip([.8] + normal, normal)) <= .03501, normal
    drive(1.9, .8)
    assert speeds[-1] > .78, statuses[-1].reason

    motion = rospy.get_param("/ugv/motion")
    front = max(point[0] for point in motion["footprint"])
    braking_distance = .8 * motion["guard_reaction_sec"] + .8 ** 2 / (2 * motion["linear_braking_mps2"])
    at = len(speeds)
    drive(1.1, .8, obstacle=front + braking_distance + 4 * grid.info.resolution)
    clear = speeds[at:]
    assert min(clear) >= .78, clear

    # Only one map frame arrives during each obstacle step. The first one
    # must affect the output on its own, without frame confirmation.
    start = len(statuses)
    at = len(speeds)
    drive(.22, .8, obstacle=front + braking_distance * .65)
    limited = speeds[at:]
    assert limited and min(limited) == 0., limited
    assert any(m.reason.startswith("HARD_STOP") and "SENSOR_STALE" not in m.reason
               for m in statuses[start:]), statuses[-1].reason

    at = len(speeds)
    start = len(statuses)
    drive(.22, .8, obstacle=front - grid.info.resolution)
    hard = speeds[at:]
    assert any(m.reason.startswith("HARD_STOP") and "SENSOR_STALE" not in m.reason
               for m in statuses[start:]), statuses[-1].reason
    assert hard and hard[-1] == 0., hard

    drive(2.5, .8)
    assert speeds[-1] > .78, statuses[-1].reason
    # Continue publishing the map, odometry and a duplicate scan while the
    # perception timestamp stops advancing. Nothing else should become stale.
    drive(.85, .8, advance_scan=False)
    assert "fresh advancing perception scan" in statuses[-1].reason, statuses[-1].reason
    assert speeds[-1] == 0., speeds[-5:]
    drive(2.5, .8)
    assert speeds[-1] > .78, statuses[-1].reason
    drive(.85, .8, publish_lio=False)
    assert statuses[-1].reason.startswith("HARD_STOP SENSOR_STALE"), statuses[-1].reason
    assert speeds[-1] == 0., speeds[-5:]

    print(f"normal down-ramp max {max(a-b for a,b in zip([.8] + normal, normal)):.3f} m/s/tick, "
          f"first-frame minimum braking output {min(limited):.3f} m/s, "
          "footprint collision, stale perception, and stale LIO each zeroed output")
    drive(.6, 0.)


if __name__ == "__main__":
    main()
