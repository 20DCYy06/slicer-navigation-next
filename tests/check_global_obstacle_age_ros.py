#!/usr/bin/env python3
"""Use navigation.launch alone with /ugv/motion loaded on a dedicated loopback master."""
from collections import deque
import math
import time
from urllib.parse import urlsplit

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan
import rosgraph
import rospy
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

from slicer_navigation.observed_space import grid_cell


MOVE_BASE = "/ugv/internal/move_base"
FAR = (10.05, .05)
INFLATED = (10.05, .15)
LIVE = (.05, -10.05)
NEAR = (-3.05, -.05)


def pose(x, y):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.w = 1.
    return p


def main():
    uri = urlsplit(rosgraph.get_master_uri())
    if uri.hostname not in ("127.0.0.1", "localhost") or uri.port in (11311, None):
        raise SystemExit("Use a dedicated loopback ROS master, never the field master")
    rospy.init_node("check_global_obstacle_age")
    tf = StaticTransformBroadcaster()
    transforms = []
    for parent, child in (("map", "odom"), ("odom", "base_link")):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = rospy.Time.now(), parent, child
        t.transform.rotation.w = 1.
        transforms.append(t)
    tf.sendTransform(transforms)

    grids = deque(maxlen=1)
    sub = rospy.Subscriber(MOVE_BASE + "/global_costmap/costmap", OccupancyGrid,
                           grids.append, queue_size=1, buff_size=4 * 1024 * 1024)
    scan = rospy.Publisher("/scan", LaserScan, queue_size=1)
    front = rospy.Publisher("/scan_front", LaserScan, queue_size=1)
    initial_hits = True
    paused = False

    def publish(_event):
        if paused:
            return
        msg = LaserScan(angle_min=-math.pi, angle_max=math.pi - math.tau / 720,
                        angle_increment=math.tau / 720, range_min=.05, range_max=20.)
        msg.header.frame_id, msg.header.stamp = "base_link", rospy.Time.now()
        msg.ranges = [math.inf] * 720
        msg.ranges[181] = 10.05  # Continually observed far obstacle.
        if initial_hits:
            msg.ranges[361] = 10.05  # Beyond the 5 m front clearing rays.
            msg.ranges[2] = 3.05  # Behind the robot, outside the front sector.
        scan.publish(msg)
        msg.ranges = [r if abs(i - 360) <= 160 else math.nan for i, r in enumerate(msg.ranges)]
        front.publish(msg)

    def wait_grid(expected, timeout):
        deadline = time.monotonic() + timeout
        actual = None
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if grids:
                grid = grids[-1]
                actual = tuple(grid.data[grid_cell(grid, *p)] for p in (FAR, INFLATED, LIVE, NEAR))
                if actual == expected:
                    return grid.header.stamp
            time.sleep(.05)
        raise AssertionError(f"Expected far, inflation, live and near {expected}, got {actual}")

    timer = rospy.Timer(rospy.Duration(.1), publish)
    try:
        rospy.wait_for_service(MOVE_BASE + "/make_plan", timeout=25.)
        plan = rospy.ServiceProxy(MOVE_BASE + "/make_plan", GetPlan)
        keep_s = rospy.get_param(MOVE_BASE + "/global_costmap/obstacle_layer/far_obstacle_keep_s")
        assert rospy.get_param(MOVE_BASE + "/global_costmap/obstacle_layer/far_obstacle_min_range_m") == 25.
        assert keep_s == 2.5
        wait_grid((100, 99, 100, 100), 12.)
        assert not plan(pose(0., 0.), pose(*FAR), 0.).plan.poses, "Planned into an active obstacle"
        initial_hits = False
        # The scanner only marks to 16 m. Move the simulated base so that
        # the same world cell is first 24.85 m away, then 25.25 m away.
        transforms[0].transform.translation.x = -14.8
        tf.sendTransform(transforms)
        rospy.sleep(keep_s + 1.)
        wait_grid((100, 99, 100, 100), .5)
        paused = True
        rospy.sleep(1.)
        transforms[0].transform.translation.x = -15.2
        tf.sendTransform(transforms)
        rospy.sleep(1.)
        wait_grid((100, 99, 100, 100), .5)
        paused = False
        wait_grid((-1, -1, 100, 100), 3.)
        start = pose(-15.2, 0.)
        assert plan(start, pose(*FAR), 0.).plan.poses, "Expired goal still unreachable"
        assert not plan(start, pose(*LIVE), 0.).plan.poses, "Retained obstacle lost"
        print("Stale global hit and inflation expired to unknown. Exact goal recovered. "
              "Hits inside 25 m stayed blocked. No expiry during scan outage.")
    finally:
        timer.shutdown()
        sub.unregister()


if __name__ == "__main__":
    main()
