#!/usr/bin/env python3
"""TEB public goals through the mock V1.10 field stack, including start turns."""
import math
from urllib.parse import urlsplit

import actionlib
import rosgraph
import rospy
from slicer_interfaces.msg import NavigateToPointAction, UgvStatus
from slicer_interfaces.srv import Control
from slicer_navigation.msg import PlannerVelocity

from check_bt_motion_ros import MotionPlant
from check_local_ros import goal, wait_for


def main():
    uri = urlsplit(rosgraph.get_master_uri())
    if uri.hostname != "127.0.0.1" or uri.port in (11311, None):
        raise SystemExit("Use a dedicated loopback master")
    rospy.init_node("check_teb_field")
    if rospy.get_param("/slicer_base_driver/mock", False) is not True:
        raise SystemExit("Use a mock chassis")
    plant = MotionPlant()
    statuses, commands = [], []
    prefix = "/ugv/internal/move_base/"
    rospy.Subscriber("/ugv/status", UgvStatus, statuses.append, queue_size=1)
    rospy.Subscriber(prefix + "TebLocalPlannerROS/command", PlannerVelocity, commands.append)
    client = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    try:
        assert client.wait_for_server(rospy.Duration(15))
        wait_for(lambda: statuses and statuses[-1].pose_valid and statuses[-1].stopped, 10)
        assert rospy.get_param(prefix + "base_local_planner") == "slicer_navigation/TebLocalPlannerROS"
        assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
        wait_for(lambda: not statuses[-1].hold)
        for y in (1.6, 0.):
            request = goal(0., y)
            request.timeout = rospy.Duration(35)
            start = len(commands)
            handle = client.send_goal(request)
            wait_for(handle.get_result, 40)
            result = handle.get_result()
            assert result.code == result.SUCCESS and result.stop_valid and result.stopped, result
            assert result.position_error_valid and result.position_error_m <= .20, result
            assert not result.yaw_error_valid
            samples = commands[start:]
            assert any(cmd.twist.linear.x > .1 for cmd in samples)
            for cmd in samples:
                v, w = cmd.twist.linear.x, cmd.twist.angular.z
                assert v >= 0. and abs(w) <= 1. and v + .16*abs(w) + .32*w*w <= .55 + 1e-8
                assert cmd.header.frame_id == "base_link" and not cmd.target_stamp.is_zero()
            print(f"Reached y={y:.2f} m, stopped, residual {result.position_error_m:.3f} m, "
                  f"peak {max(cmd.twist.linear.x for cmd in samples):.3f} m/s", flush=True)
        # A subsequent request can opt back into explicit orientation.
        request = goal(0., -1.2)
        request.has_yaw = True
        request.local_target.pose.orientation.z = math.sin(-math.pi/4)
        request.local_target.pose.orientation.w = math.cos(-math.pi/4)
        request.yaw_tolerance_rad = .20
        handle = client.send_goal(request)
        wait_for(handle.get_result, 23)
        result = handle.get_result()
        assert result.code == result.SUCCESS and result.stop_valid and result.stopped, result
        assert result.yaw_error_valid and abs(result.yaw_error_rad) <= .20, result
        print(f"Explicit heading accepted, residual {result.yaw_error_rad:.3f} rad", flush=True)
    finally:
        plant.scan_timer.shutdown()
        plant.stop()


if __name__ == "__main__":
    main()
