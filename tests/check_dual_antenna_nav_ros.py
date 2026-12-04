#!/usr/bin/env python3
"""Stationary CalibrateRTK and WGS84 navigation on a private mock ROS Master."""

from collections import deque
import math

import actionlib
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
        self.heading_timer = rospy.Timer(rospy.Duration(.2), self.publish_heading)
        rospy.on_shutdown(self.heading_timer.shutdown)

    def publish_heading(self, _event):
        stamp = rospy.Time.now()
        with self.lock:
            yaw, usable = self.yaw, self.heading_enabled
        message = Heading(
            source_session="isolated-synthetic", usable=usable, baseline_m=.42,
            heading_deg=(-math.degrees(yaw)) % 360, heading_std_deg=.5,
            solution_status="SOL_COMPUTED" if usable else "INSUFFICIENT_OBS",
            heading_type="L1_INT" if usable else "NONE",
            week=2400, milliseconds_of_week=stamp.to_nsec() // 1_000_000 % 604800000,
            time_system="GPS", time_status="FINE",
        )
        message.header.stamp, message.header.frame_id = stamp, "gnss_link"
        self.heading.publish(message)


def main():
    rospy.init_node("slicer_dual_antenna_nav_check")
    wait_for(lambda: rospy.has_param("/slicer_lio_projector/fast_lio/mapping"))
    if rospy.get_param("/slicer_base_driver/mock", False) is not True:
        raise RuntimeError("The test requires the simulated driver on an isolated ROS Master")
    config = rospy.get_param("/ugv/internal/slicer_navigate/geographic")
    assert config["heading_baseline_yaw_deg"] == 90 and config["antenna_offset_xy_m"] == [.065, 0]
    plant = DualPlant()
    plant.publish_scan = False
    raw_headings = deque(maxlen=5)
    status = deque(maxlen=30)
    fused_headings = deque(maxlen=40)
    rospy.Subscriber("/ugv/status", UgvStatus, status.append, queue_size=5)
    rospy.Subscriber("/gnss/heading", Heading, raw_headings.append, queue_size=5)
    rospy.Subscriber("/ugv/localization/gnss_yaw", PoseWithCovarianceStamped,
                     fused_headings.append, queue_size=5)
    calibration = actionlib.ActionClient("/ugv/calibrate_rtk", NavigateToPointAction)
    navigation = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    assert calibration.wait_for_server(rospy.Duration(12))
    assert navigation.wait_for_server(rospy.Duration(12))
    wait_for(lambda: status and status[-1].gnss_valid and status[-1].pose_valid and status[-1].stopped)
    assert status[-1].transform_version == 0 and plant.motion_count == 0
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    wait_for(lambda: not status[-1].hold and len(raw_headings) >= 3 and all(sample.usable for sample in raw_headings))

    for attempt in range(2):
        if attempt == 1:
            with plant.lock:
                plant.heading_enabled = False
            rospy.sleep(.6)
        handle = calibration.send_goal(NavigateToPointGoal(timeout=rospy.Duration(8)))
        wait_for(handle.get_result, timeout=10)
        result = handle.get_result()
        assert result.code == NavigateToPointResult.SUCCESS and result.stop_valid and result.stopped, result
        expected = "Dual-antenna" if attempt == 0 else "retained"
        assert expected in result.reason, result.reason
        assert plant.motion_count == 0, "Stationary CalibrateRTK issued a motion command"
        wait_for(lambda: status[-1].alignment_state == UgvStatus.ALIGNMENT_READY
                 and status[-1].transform_version == 1 and status[-1].yaw_enu_valid)
    assert fused_headings, "No accepted heading reached the global EKF"
    during_loss = fused_headings[-1].header.stamp

    plant.publish_scan = True
    feedback = deque(maxlen=600)
    goal = geographic_goal(2.65)
    handle = navigation.send_goal(goal, feedback_cb=lambda _, value: feedback.append(value))
    wait_for(lambda: plant.motion_count or handle.get_result(), timeout=15)
    assert handle.get_result() is None, handle.get_result()
    assert fused_headings[-1].header.stamp == during_loss
    with plant.lock:
        plant.heading_enabled = True
    wait_for(lambda: fused_headings[-1].header.stamp > during_loss, timeout=5)
    wait_for(handle.get_result, timeout=45)
    result = handle.get_result()
    assert result.code == NavigateToPointResult.SUCCESS and result.stop_valid and result.stopped, result
    assert result.error_source == "gnss_xy" and abs(result.longitude_deg - goal.longitude_deg) < 1e-12
    poses = [(value.projected_target.pose.position.x, value.projected_target.pose.position.y)
             for value in feedback if value.projected_target_valid]
    assert poses and len(set(poses)) == 1, poses
    assert all(value.transform_version == 1 for value in feedback if value.projected_target_valid)
    assert plant.reverse_count == 0, "The test unexpectedly used a reverse preparation path"
    print("Stationary calibration and reuse issued zero motion; WGS84 target and alignment stayed fixed across heading loss and recovery.")


if __name__ == "__main__":
    main()
