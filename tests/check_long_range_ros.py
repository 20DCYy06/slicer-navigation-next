#!/usr/bin/env python3
"""Exercise a LOCAL_POSE target 60 m away using the real ROS navigation stack and a mock plant."""
import math
import os
import time
from urllib.parse import urlsplit

import actionlib
from nav_msgs.msg import OccupancyGrid, Path
import rospy
from slicer_interfaces.msg import NavigateToPointAction, UgvStatus
from move_base_msgs.msg import MoveBaseActionGoal

from slicer_interfaces.srv import Control
from check_local_ros import Plant, goal, wait_for


def main():
    uri = urlsplit(os.environ.get("ROS_MASTER_URI", ""))
    if uri.hostname != "127.0.0.1" or uri.port in (11311, None):
        raise SystemExit("Use a dedicated loopback ROS Master")
    rospy.init_node("long_range_ros_check")
    wait_for(lambda: rospy.get_param("/slicer_base_driver/mock", False) is True)
    # At 20 m an infinity ray can clear without marking a false ring at its endpoint.
    plant = Plant(scan_range=20., publish_gyro=True)
    grids, plans, tracking, dispatches, status = [], [], [], [], []
    prefix = "/ugv/internal/move_base/"
    subscriptions = [
        rospy.Subscriber(prefix + "global_costmap/costmap", OccupancyGrid, lambda m: grids.append(m), queue_size=1),
        rospy.Subscriber(prefix + "GlobalPlanner/plan", Path,
                         lambda m: plans.append((time.monotonic(), m)), queue_size=1),
        rospy.Subscriber(prefix + "TebLocalPlannerROS/global_plan", Path,
                         lambda m: tracking.append(m) if m.poses else None, queue_size=1),
        rospy.Subscriber(prefix + "goal", MoveBaseActionGoal,
                         lambda m: dispatches.append((time.monotonic(), m)), queue_size=5),
        rospy.Subscriber("/ugv/status", UgvStatus, lambda m: status.append(m), queue_size=1),
    ]
    client = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    assert client.wait_for_server(rospy.Duration(12))
    wait_for(lambda: grids and status and status[-1].pose_valid and status[-1].stop_valid and status[-1].stopped, 10)
    wait_for(lambda: all(s.get_num_connections() for s in subscriptions))
    rospy.wait_for_service(prefix + "TebLocalPlannerROS/set_parameters", timeout=8.)
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    wait_for(lambda: not status[-1].hold)
    time.sleep(1.)
    lookahead = rospy.get_param(prefix + "TebLocalPlannerROS/max_global_plan_lookahead_dist")
    latencies = []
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
                wait_for(lambda: len(plans) > plan_count or handle.get_result(), 8.)
            except AssertionError as exc:
                history = [(f.phase, f.reason) for f in feedback[-8:]]
                raise AssertionError(f"Plan timeout: dispatches={len(dispatches) - dispatch_count}, "
                                     f"state={handle.get_goal_status()}, feedback={history}") from exc
            assert handle.get_result() is None, handle.get_result()
            wait_for(lambda: len(dispatches) > dispatch_count, timeout=12.)
            # The departure-tangent make_plan service also publishes a path,
            # before the pre-turn and before move_base receives this action.
            dispatched, action = dispatches[dispatch_count]
            stamp = action.goal.target_pose.header.stamp
            wait_for(lambda: any(path.header.stamp >= stamp for _, path in plans[plan_count:]))
            received, path = next(pair for pair in plans[plan_count:] if pair[1].header.stamp >= stamp)
            assert path.poses, "Global planning returned an empty first path"
            end = path.poses[-1].pose.position
            assert len(path.poses) > 2 and math.hypot(x - end.x, y - end.y) < .05
            elapsed = received - dispatched
            print(f"60 m at {math.degrees(angle):.0f} deg, {grid.width}x{grid.height} cells, "
                  f"{len(path.poses)} poses, first plan {elapsed * 1000:.1f} ms from move_base dispatch "
                  f"and {(received - started) * 1000:.1f} ms from public goal", flush=True)
            latencies.append(elapsed)
            wait_for(lambda: len(tracking) > tracking_count or handle.get_result(), 5.)
            assert handle.get_result() is None, handle.get_result()
            local_poses = tracking[tracking_count].poses
            local_start, local_end = local_poses[0].pose.position, local_poses[-1].pose.position
            distance = math.hypot(local_end.x - local_start.x, local_end.y - local_start.y)
            assert 0. < distance <= lookahead + grid.resolution, (distance, lookahead)
        finally:
            handle.cancel()
            wait_for(handle.get_result, 5.)
            wait_for(lambda: status[-1].stop_valid and status[-1].stopped, 5.)

    assert all(0. <= t < .200 for t in latencies), f"first path dispatch latencies (s): {latencies}"


if __name__ == "__main__":
    main()
