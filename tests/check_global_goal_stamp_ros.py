#!/usr/bin/env python3
"""Check consecutive global replans and goal replacement on the mock navigation stack."""
import math

import actionlib
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import rospy
from sensor_msgs.msg import LaserScan
from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointResult, UgvStatus
from slicer_interfaces.srv import Control
from slicer_navigation.msg import PlannerVelocity

from check_local_ros import Plant, goal, wait_for


MOVE_BASE = "/ugv/internal/move_base"


def main():
    rospy.init_node("slicer_global_goal_stamp_check")
    rospy.wait_for_service("/ugv/control/release", timeout=10)
    assert rospy.get_param("/slicer_base_driver/mock", False), "requires an isolated mock base"

    plant = Plant()
    plant.publish_scan = False

    def publish_scan(_event):
        # Give the global costmap finite rays with which to clear the open area.
        scan = LaserScan(angle_min=-math.pi, angle_max=math.pi - math.tau / 720,
                         angle_increment=math.tau / 720, range_min=.05, range_max=20.)
        scan.header.frame_id = "base_link"
        scan.header.stamp = rospy.Time.now() - rospy.Duration(.10)
        scan.ranges = [7.] * 720
        plant.scan.publish(scan)

    timer = rospy.Timer(rospy.Duration(.10), publish_scan)
    goals, plans, commands, statuses = [], [], [], []
    rospy.Subscriber(MOVE_BASE + "/current_goal", PoseStamped, goals.append)
    rospy.Subscriber(MOVE_BASE + "/GlobalPlanner/plan", Path, plans.append)
    rospy.Subscriber(MOVE_BASE + "/TebLocalPlannerROS/command", PlannerVelocity, commands.append)
    rospy.Subscriber("/ugv/status", UgvStatus, statuses.append)
    client = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    assert client.wait_for_server(rospy.Duration(12)), "navigation action unavailable"
    wait_for(lambda: statuses and statuses[-1].pose_valid and statuses[-1].base_online)
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    wait_for(lambda: not statuses[-1].hold)

    def check_replans(x):
        wait_for(lambda: any(msg.pose.position.x == x for msg in goals))
        stamp = next(msg.header.stamp for msg in goals if msg.pose.position.x == x)

        def matching_paths():
            return [path for path in plans if path.poses and path.header.stamp > stamp
                    and path.poses[-1].pose.position.x == x]

        wait_for(lambda: len(matching_paths()) >= 2, timeout=8.)
        second_plan = matching_paths()[1]
        wait_for(lambda: any(cmd.header.stamp > second_plan.header.stamp for cmd in commands))
        after_replan = [cmd for cmd in commands if cmd.header.stamp > second_plan.header.stamp]
        assert after_replan[0].header.frame_id == "base_link"
        assert after_replan[0].target_stamp == stamp, (
            f"replan sent target stamp {after_replan[0].target_stamp}, expected {stamp}")
        wait_for(lambda: any(cmd.header.stamp > second_plan.header.stamp
                             and cmd.target_stamp == stamp and cmd.twist.linear.x > 0.
                             for cmd in commands), timeout=5.)
        return stamp

    first = client.send_goal(goal(3.))
    first_stamp = check_replans(3.)
    wait_for(lambda: plant.motion_count > 0)

    second = client.send_goal(goal(4.))
    wait_for(first.get_result)
    assert first.get_result().code == NavigateToPointResult.REPLACED, first.get_result()
    assert check_replans(4.) != first_stamp
    second.cancel()
    wait_for(second.get_result)
    result = second.get_result()
    assert result.code == NavigateToPointResult.CANCELED and result.stopped, result
    timer.shutdown()
    print("Repeated replans retained each goal stamp and drove the mock base. Replacement and cancel passed.")


if __name__ == "__main__":
    main()
