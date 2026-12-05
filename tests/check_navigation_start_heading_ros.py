#!/usr/bin/env python3
"""Check the pre-turn with the real planner, Guard and a simulated chassis."""

from collections import deque
import math
from urllib.parse import urlparse

import actionlib
from geometry_msgs.msg import PoseStamped
import rosgraph
import rospy
from slicer_interfaces.msg import (NavigationVelocity, NavigateToPointAction,
                                   NavigateToPointFeedback, UgvStatus)
from slicer_interfaces.srv import Control

from check_bt_motion_ros import MotionPlant
from check_local_ros import goal, wait_for


def check_start_heading(plant):
    status, measured, private_goals, commands, feedback = deque(maxlen=1), [], [], [], []

    def private_goal(message):
        with plant.lock:
            private_goals.append((message, plant.yaw))

    subs = [
        rospy.Subscriber("/ugv/status", UgvStatus, status.append, queue_size=1),
        rospy.Subscriber("/ugv/internal/base_status", UgvStatus, measured.append, queue_size=10),
        rospy.Subscriber("/ugv/internal/move_base/current_goal", PoseStamped, private_goal, queue_size=1),
        rospy.Subscriber("/ugv/internal/nav_velocity", NavigationVelocity, commands.append, queue_size=20),
    ]
    client = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    assert client.wait_for_server(rospy.Duration(10.))
    wait_for(lambda: status and status[-1].pose_valid and status[-1].base_online and status[-1].stopped)
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    wait_for(lambda: not status[-1].hold)
    handle = client.send_goal(goal(0., 3.), feedback_cb=lambda _, msg: feedback.append(msg))

    wait_for(lambda: any(abs(cmd.twist.angular.z) > .1 for cmd in commands), timeout=10.)
    assert not private_goals, "DWA was given the goal before turning"
    wait_for(lambda: private_goals, timeout=16.)
    msg, yaw = private_goals[0]
    wait_for(lambda: measured and measured[-1].header.stamp >= msg.header.stamp)
    pre_goal_feedback = [sample for sample in measured if sample.header.stamp <= msg.header.stamp]
    assert pre_goal_feedback and pre_goal_feedback[-1].stop_valid and pre_goal_feedback[-1].stopped, (
        "DWA was given the goal before measured stop")
    assert abs(math.remainder(yaw - math.pi / 2, math.tau)) < math.radians(8.), yaw
    preturn = [item.twist for item in commands if item.header.stamp < msg.header.stamp]
    assert preturn and all(abs(twist.linear.x) < 1e-6 for twist in preturn)
    peak = max(abs(twist.angular.z) for twist in preturn)
    assert math.isclose(peak, .60, abs_tol=1e-6), peak
    assert any(item.phase == NavigateToPointFeedback.PREPARING for item in feedback)
    wait_for(lambda: any(cmd.header.stamp > msg.header.stamp and cmd.twist.linear.x > .02 for cmd in commands))
    handle.cancel()
    wait_for(handle.get_result, timeout=8.)
    assert handle.get_result().stopped
    for sub in subs:
        sub.unregister()
    print(f"Initial turn requested {peak:.2f} rad/s and stopped at {math.degrees(yaw):.1f}° before DWA")


def main():
    master = urlparse(rosgraph.get_master_uri())
    assert master.hostname in ("localhost", "127.0.0.1") and master.port not in (None, 11311)
    rospy.init_node("navigation_start_heading_check")
    assert rospy.get_param("/slicer_base_driver/mock", False), "Requires a simulated chassis"
    plant = MotionPlant()
    try:
        check_start_heading(plant)
    finally:
        plant.scan_timer.shutdown()
        plant.scan_timer.join(timeout=1.)
        plant.stop()


if __name__ == "__main__":
    main()
