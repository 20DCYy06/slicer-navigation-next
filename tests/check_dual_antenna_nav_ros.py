#!/usr/bin/env python3
"""Automatic UM982 initialization and WGS84 navigation on a mock ROS Master."""

from collections import deque
import math

import actionlib
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
import rospy
from slicer_gnss.msg import Heading
from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointGoal, NavigateToPointResult, UgvStatus
from slicer_interfaces.srv import Control

from check_geographic_ros import GeographicPlant, geographic_goal, wait_for


class DualPlant(GeographicPlant):
    def __init__(self):
        super().__init__()
        self.heading_enabled = True
        self.heading = rospy.Publisher("/gnss/heading", Heading, queue_size=2)
        self.heading_timer = rospy.Timer(rospy.Duration(.1), self.publish_heading)
        rospy.on_shutdown(self.heading_timer.shutdown)

    def publish_heading(self, _event):
        stamp = rospy.Time.now()
        with self.lock:
            yaw, usable = self.yaw, self.heading_enabled
        message = Heading(
            source_session="isolated-synthetic", usable=usable, baseline_m=.40,
            heading_deg=(180 - math.degrees(yaw)) % 360, heading_std_deg=.5,
            solution_status="SOL_COMPUTED" if usable else "INSUFFICIENT_OBS",
            heading_type="L1_INT" if usable else "NONE",
            week=2400, milliseconds_of_week=stamp.to_nsec() // 1_000_000 % 604800000,
            time_system="GPS", time_status="FINE",
        )
        message.header.stamp, message.header.frame_id = stamp, "gnss_link"
        self.heading.publish(message)


def check_deprecated(calibration):
    handle = calibration.send_goal(NavigateToPointGoal(timeout=rospy.Duration(8)))
    wait_for(handle.get_result, timeout=5)
    result = handle.get_result()
    assert handle.get_goal_status() == GoalStatus.REJECTED and result.code == result.INVALID_GOAL, result
    assert "deprecated" in result.reason.lower() and not result.stop_commanded, result


def main():
    rospy.init_node("slicer_dual_antenna_nav_check")
    wait_for(lambda: rospy.has_param("/slicer_lio_projector/fast_lio/mapping"))
    if rospy.get_param("/slicer_base_driver/mock", False) is not True:
        raise RuntimeError("The test requires the simulated driver on an isolated ROS Master")
    config = rospy.get_param("/slicer_geographic_localization/geographic")
    assert config["heading_baseline_yaw_deg"] == -90 and config["antenna_center_above_laser_m"] == .25
    plant = DualPlant()
    try:
        check(plant)
    finally:
        for timer in (plant.heading_timer, plant.fix_timer):
            timer.shutdown()
            timer.join(timeout=1.0)
        plant.stop()


def check(plant):
    plant.publish_scan = False
    status = deque(maxlen=30)
    fused_headings = deque(maxlen=40)
    rospy.Subscriber("/ugv/status", UgvStatus, status.append, queue_size=5)
    rospy.Subscriber("/ugv/localization/gnss_yaw", PoseWithCovarianceStamped,
                     fused_headings.append, queue_size=5)
    calibration = actionlib.ActionClient("/ugv/calibrate_rtk", NavigateToPointAction)
    navigation = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    assert calibration.wait_for_server(rospy.Duration(12))
    assert navigation.wait_for_server(rospy.Duration(12))
    wait_for(lambda: status and status[-1].alignment_state == UgvStatus.ALIGNMENT_READY
             and status[-1].wgs84_valid and status[-1].stopped and fused_headings, timeout=14)
    version = status[-1].transform_version
    assert version > 0 and plant.motion_count == 0
    check_deprecated(calibration)
    assert plant.motion_count == 0
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    wait_for(lambda: not status[-1].hold)

    with plant.lock:
        plant.heading_enabled = False
    rospy.sleep(.6)
    during_loss = fused_headings[-1].header.stamp
    assert status[-1].transform_version == version and status[-1].yaw_enu_valid

    plant.publish_scan = True
    feedback = deque(maxlen=600)
    goal = geographic_goal(2.65)
    handle = navigation.send_goal(goal, feedback_cb=lambda _, value: feedback.append(value))
    wait_for(lambda: plant.motion_count or handle.get_result(), timeout=15)
    assert handle.get_result() is None, handle.get_result()
    assert fused_headings[-1].header.stamp == during_loss
    check_deprecated(calibration)
    assert handle.get_result() is None, handle.get_result()

    with plant.lock:
        plant.rtk_fixed = False
    wait_for(lambda: status[-1].alignment_state == UgvStatus.ALIGNMENT_DEGRADED)
    assert status[-1].transform_version == version and handle.get_result() is None
    with plant.lock:
        plant.rtk_fixed = True
        plant.heading_enabled = True
    wait_for(lambda: fused_headings[-1].header.stamp > during_loss, timeout=5)
    wait_for(handle.get_result, timeout=45)
    result = handle.get_result()
    assert result.code == NavigateToPointResult.SUCCESS and result.stop_valid and result.stopped, result
    assert result.error_source == "gnss_xy" and abs(result.longitude_deg - goal.longitude_deg) < 1e-12
    poses = [(value.projected_target.pose.position.x, value.projected_target.pose.position.y)
             for value in feedback if value.projected_target_valid]
    assert poses and len(set(poses)) == 1, poses
    assert all(value.transform_version == version for value in feedback if value.projected_target_valid)
    assert plant.reverse_count == 0
    print("Stationary initialization, deprecated CalibrateRTK, and WGS84 across heading and RTK loss passed.")


if __name__ == "__main__":
    main()
