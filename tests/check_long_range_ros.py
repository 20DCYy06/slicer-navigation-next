#!/usr/bin/env python3
"""Exercise a LOCAL_POSE target 60 m away using the real ROS navigation stack and a mock plant."""
import math
import os
import time
from urllib.parse import urlsplit

import actionlib
from nav_msgs.msg import OccupancyGrid, Path
import rospy
from move_base_msgs.msg import MoveBaseActionGoal
from slicer_interfaces.msg import NavigateToPointAction, UgvStatus
from slicer_interfaces.srv import Control

from check_bt_motion_ros import MotionPlant
from check_local_ros import goal, wait_for


def main():
    uri = urlsplit(os.environ.get("ROS_MASTER_URI", ""))
    if uri.hostname != "127.0.0.1" or uri.port in (11311, None):
        raise SystemExit("Use a dedicated loopback ROS Master")
    rospy.init_node("long_range_ros_check")
    wait_for(lambda: rospy.get_param("/slicer_base_driver/mock", False) is True)
    # Supply the gyro for departure alignment and no-return rays for the local prefix.
    plant = MotionPlant()
    plant.scanning = False
    plant.scan_range = 20.0
    plant.publish_scan = True
    try:
        check_targets(plant)
    finally:
        plant.scan_timer.shutdown()
        plant.scan_timer.join(timeout=1.)
        plant.stop()


def check_targets(plant):
    grids, plans, tracking, dispatches, status = [], [], [], [], []
    prefix = "/ugv/internal/move_base/"
    subscriptions = [
        rospy.Subscriber(prefix + "global_costmap/costmap", OccupancyGrid, lambda m: grids.append(m), queue_size=1),
        rospy.Subscriber(prefix + "GlobalPlanner/plan", Path,
                         lambda m: plans.append((time.monotonic(), m)), queue_size=1),
        rospy.Subscriber(prefix + "DWAPlannerROS/global_plan", Path,
                         lambda m: tracking.append(m) if m.poses else None, queue_size=1),
        rospy.Subscriber(prefix + "goal", MoveBaseActionGoal,
                         lambda m: dispatches.append((time.monotonic(), m)), queue_size=5),
        rospy.Subscriber("/ugv/status", UgvStatus, lambda m: status.append(m), queue_size=1),
    ]
    client = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    assert client.wait_for_server(rospy.Duration(12))
    wait_for(lambda: grids and status and status[-1].pose_valid and status[-1].stop_valid and status[-1].stopped, 10)
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    wait_for(lambda: not status[-1].hold)
    wait_for(lambda: all(s.get_num_connections() for s in subscriptions))
    rospy.wait_for_service(prefix + "DWAPlannerROS/set_parameters", timeout=8.)
    time.sleep(1.)
    dwa = prefix + "DWAPlannerROS/"
    lookahead = 2. * rospy.get_param(dwa + "max_vel_x") * rospy.get_param(dwa + "sim_time")
    for angle in (0., math.pi / 4):
        with plant.lock:
            x, y = plant.x + 60 * math.cos(angle), plant.y + 60 * math.sin(angle)
        grid = grids[-1].info
        origin = grid.origin.position
        assert origin.x <= x < origin.x + grid.width * grid.resolution
        assert origin.y <= y < origin.y + grid.height * grid.resolution
        plan_count, dispatch_count, tracking_count = len(plans), len(dispatches), len(tracking)
        started = time.monotonic()
        feedback = []
        handle = client.send_goal(goal(x, y), feedback_cb=lambda _, value: feedback.append(value))
        try:
            try:
                wait_for(lambda: len(dispatches) > dispatch_count or handle.get_result(), 12.)
            except AssertionError as exc:
                history = [(f.phase, f.reason) for f in feedback[-8:]]
                raise AssertionError(f"Dispatch timeout: state={handle.get_goal_status()}, feedback={history}") from exc
            assert handle.get_result() is None, handle.get_result()
            _, dispatch = dispatches[dispatch_count]
            dispatched = dispatch.goal.target_pose.header.stamp

            def action_plans():
                return [entry for entry in plans[plan_count:] if entry[1].header.stamp >= dispatched]

            wait_for(lambda: action_plans() or handle.get_result(), 8.)
            assert handle.get_result() is None, handle.get_result()
            received, path = action_plans()[0]
            assert path.poses, "Global planning returned an empty first path"
            end = path.poses[-1].pose.position
            assert len(path.poses) > 2 and math.hypot(x - end.x, y - end.y) < .05
            elapsed = (path.header.stamp - dispatched).to_sec()
            print(f"60 m at {math.degrees(angle):.0f} deg, {grid.width}x{grid.height} cells, "
                  f"{len(path.poses)} poses, first plan {elapsed * 1000:.1f} ms from move_base dispatch "
                  f"and {(received - started) * 1000:.1f} ms from public goal", flush=True)
            assert 0. <= elapsed < .200, f"first published path took {elapsed:.3f} s"

            def action_tracking():
                return [path for path in tracking[tracking_count:] if path.header.stamp >= dispatched]

            wait_for(lambda: action_tracking() or handle.get_result(), 5.)
            assert handle.get_result() is None, handle.get_result()
            local_poses = action_tracking()[0].poses
            local_start, local_end = local_poses[0].pose.position, local_poses[-1].pose.position
            distance = math.hypot(local_end.x - local_start.x, local_end.y - local_start.y)
            assert 0. < distance <= lookahead + grid.resolution, (distance, lookahead)
        finally:
            handle.cancel()
            wait_for(handle.get_result, 5.)
            wait_for(lambda: status[-1].stop_valid and status[-1].stopped, 5.)


if __name__ == "__main__":
    main()
