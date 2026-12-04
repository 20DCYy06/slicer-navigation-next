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

from check_local_ros import Plant, goal, wait_for


def main():
    uri = urlsplit(os.environ.get("ROS_MASTER_URI", ""))
    if uri.hostname != "127.0.0.1" or uri.port in (11311, None):
        raise SystemExit("Use a dedicated loopback ROS Master")
    rospy.init_node("long_range_ros_check")
    wait_for(lambda: rospy.get_param("/slicer_base_driver/mock", False) is True)
    # At 20 m an infinity ray can clear without marking a false ring at its endpoint.
    plant = Plant(scan_range=20.0)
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
                wait_for(lambda: len(plans) > plan_count or handle.get_result(), 8.)
            except AssertionError as exc:
                history = [(f.phase, f.reason) for f in feedback[-8:]]
                raise AssertionError(f"Plan timeout: dispatches={len(dispatches) - dispatch_count}, "
                                     f"state={handle.get_goal_status()}, feedback={history}") from exc
            assert handle.get_result() is None, handle.get_result()
            wait_for(lambda: len(dispatches) > dispatch_count)
            received, path = plans[plan_count]
            dispatched, _ = dispatches[dispatch_count]
            assert path.poses, "Global planning returned an empty first path"
            end = path.poses[-1].pose.position
            assert len(path.poses) > 2 and math.hypot(x - end.x, y - end.y) < .05
            elapsed = received - dispatched
            print(f"60 m at {math.degrees(angle):.0f} deg, {grid.width}x{grid.height} cells, "
                  f"{len(path.poses)} poses, first plan {elapsed * 1000:.1f} ms from move_base dispatch "
                  f"and {(received - started) * 1000:.1f} ms from public goal", flush=True)
            assert 0. <= elapsed < .200, f"first published path took {elapsed:.3f} s"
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


if __name__ == "__main__":
    main()
