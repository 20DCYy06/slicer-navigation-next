#!/usr/bin/env python3
"""Check WGS84 fallback with ugv.launch driver_mock:=true on a private master."""
from collections import deque
import math
from urllib.parse import urlsplit

import actionlib
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import rosgraph
import rospy
from sensor_msgs.msg import Imu, LaserScan
from slicer_interfaces.msg import NavigateToPointAction, UgvStatus
from slicer_interfaces.srv import Control
from slicer_navigation.observed_space import grid_cell

from check_dual_antenna_nav_ros import DualPlant, geographic_goal, wait_for


def main():
    uri = urlsplit(rosgraph.get_master_uri())
    if uri.hostname not in ("127.0.0.1", "localhost") or uri.port in (11311, None):
        raise SystemExit("Requires an isolated loopback master")
    rospy.init_node("check_wgs84_approach")
    wait_for(lambda: rospy.has_param("/slicer_lio_projector/fast_lio/mapping"), timeout=15.)
    if not rospy.get_param("/slicer_base_driver/mock", False):
        raise SystemExit("Requires the simulated chassis")
    plant = DualPlant()
    plant.publish_scan = False
    grids, statuses, destinations, feedback = deque(maxlen=1), deque(maxlen=1), [], []
    prefix = "/ugv/internal/move_base"
    rospy.Subscriber(prefix + "/global_costmap/costmap", OccupancyGrid, grids.append,
                     queue_size=1, buff_size=4 * 1024 * 1024)
    rospy.Subscriber(prefix + "/current_goal", PoseStamped, destinations.append)
    rospy.Subscriber("/ugv/status", UgvStatus, statuses.append)
    blocked = True
    gyro = rospy.Publisher("/livox/imu", Imu, queue_size=1)

    def gyro_tick(_):
        with plant.lock:
            command = plant.last_command
        yaw_rate = command.twist.angular.z if command is not None else 0.
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = rospy.Time.now(), "livox_frame"
        rate = imu.angular_velocity
        rate.x, rate.y, rate.z = plant.base_to_imu[2, :3] * yaw_rate
        imu.angular_velocity_covariance = [.002, 0., 0., 0., .002, 0., 0., 0., .002]
        gyro.publish(imu)

    def scan_tick(_):
        scan = LaserScan(angle_min=-math.pi, angle_max=math.pi - math.tau / 720,
                         angle_increment=math.tau / 720, range_min=.05, range_max=20.)
        scan.header.frame_id = "base_link"
        scan.header.stamp = rospy.Time.now() - rospy.Duration(.10)
        scan.ranges = [12.] * 720
        # Keep the obstruction fixed in the world until a measured stop.
        if blocked:
            with plant.lock:
                dx, dy = 2.65 - plant.x, .025 - plant.y
                bearing = math.atan2(dy, dx) - plant.yaw
            ray = round((bearing - scan.angle_min) / scan.angle_increment) % 720
            scan.ranges[ray] = math.hypot(dx, dy)
        plant.scan.publish(scan)

    timer = rospy.Timer(rospy.Duration(.08), scan_tick)
    gyro_timer = rospy.Timer(rospy.Duration(.025), gyro_tick)
    try:
        client = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
        assert client.wait_for_server(rospy.Duration(15.))
        wait_for(lambda: statuses and statuses[-1].wgs84_valid and statuses[-1].stopped
                 and grids and grids[-1].data[grid_cell(grids[-1], 2.54, 0.)] == 99, timeout=20.)
        assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
        wait_for(lambda: not statuses[-1].hold)
        goal = geographic_goal(2.54)
        goal.require_geographic_verification = False  # max_g DynamicNavigation default
        handle = client.send_goal(goal, feedback_cb=lambda _, msg: feedback.append(msg))
        wait_for(handle.get_result, timeout=45.)
        result = handle.get_result()
        assert result.code == result.SUCCESS and result.stop_valid and result.stopped, result
        original = next(f.projected_target.pose.position for f in feedback if f.projected_target_valid)
        actual = destinations[0].pose.position
        offset = math.hypot(original.x - actual.x, original.y - actual.y)
        assert .44 <= offset <= .47 and abs(original.x - 2.54) < .02, (original, actual)
        assert all(f.projected_target.pose.position == original for f in feedback if f.projected_target_valid)
        assert result.position_error_valid and result.position_error_m <= .50, result
        print(f"WGS84 fallback offset {offset:.3f} m. Stopped {result.position_error_m:.3f} m from original.")
        # Repeat the same request from inside the acceptance radius with the obstacle gone.
        blocked = False
        wait_for(lambda: grids[-1].data[grid_cell(grids[-1], 2.54, 0.)] < 99, timeout=5.)
        count = len(destinations)
        handle = client.send_goal(geographic_goal(2.54))
        wait_for(handle.get_result, timeout=45.)
        result = handle.get_result()
        assert result.code == result.SUCCESS and result.stop_valid and result.stopped, result
        assert len(destinations) > count, "Clear goal accepted early without driving"
        exact = destinations[count].pose.position
        assert math.hypot(exact.x - original.x, exact.y - original.y) < .02, exact
        assert result.position_error_valid and result.position_error_m <= .10, result
        print(f"Clear WGS84 goal. Stopped {result.position_error_m:.3f} m from original.")
    finally:
        for t in (timer, gyro_timer, plant.heading_timer, plant.fix_timer):
            t.shutdown()
        plant.stop()


if __name__ == "__main__":
    main()
