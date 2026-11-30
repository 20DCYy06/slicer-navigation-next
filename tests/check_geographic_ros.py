#!/usr/bin/env python3
"""Exercise preparation, cancellation, aligned WGS84, and stopped GNSS verification."""

from collections import deque
import math
import sys

import actionlib
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointGoal, NavigateToPointResult, UgvStatus
from slicer_interfaces.srv import Control
from slicer_navigation.observed_space import preparation_candidate

from check_local_ros import Plant, wait_for


HEIGHT_M = 30.0
EARTH_EAST_M = 6378137.0 + HEIGHT_M
EARTH_NORTH_M = 6378137.0 * (1.0 - 0.0066943799901413165) + HEIGHT_M


class GeographicPlant(Plant):
    def __init__(self):
        self.reverse_count = 0
        self.rtk_fixed = True
        super().__init__()
        self.fix = rospy.Publisher("/gnss/fix", NavSatFix, queue_size=2)
        self.quality = rospy.Publisher("/gnss/fix_quality", DiagnosticArray, queue_size=2)
        self.source_stamps = deque(maxlen=512)
        self.fix_count = 0
        self.fix_timer = rospy.Timer(rospy.Duration(0.05), self.publish_fix)

    def on_velocity(self, message):
        super().on_velocity(message)
        if message.twist.linear.x < -.02:
            self.reverse_count += 1

    def publish_fix(self, _event):
        stamp = rospy.Time.now()
        with self.lock:
            east = self.x + 0.065 * math.cos(self.yaw)
            north = self.y + 0.065 * math.sin(self.yaw)
        fixed = self.rtk_fixed
        message = NavSatFix(latitude=math.degrees(north / EARTH_NORTH_M),
                            longitude=math.degrees(east / EARTH_EAST_M), altitude=HEIGHT_M,
                            status=NavSatStatus(status=NavSatStatus.STATUS_GBAS_FIX if fixed
                                                else NavSatStatus.STATUS_FIX))
        message.header.stamp, message.header.frame_id = stamp, "gnss_link"
        epoch = f"010000.{stamp.nsecs:09d}"
        self.fix_count += 1
        values = {"session": "isolated-synthetic", "gga_quality": "4" if fixed else "1", "fix_valid": "true",
                  "fresh_rtk_usable": "true" if fixed else "false", "gga_utc_time": epoch,
                  "receiver_gst_gga_match": "false"}
        if self.fix_count % 20 == 0:
            values.update(receiver_gst_utc_time=epoch, receiver_gst_gga_match="true",
                          receiver_gst_lat_std_m="0.03", receiver_gst_lon_std_m="0.03")
        diagnostic = DiagnosticStatus(name="cup_gnss/receiver",
                                      values=[KeyValue(key, value) for key, value in values.items()])
        quality = DiagnosticArray(status=[diagnostic])
        quality.header.stamp = stamp
        self.source_stamps.append(stamp)
        self.fix.publish(message)
        self.quality.publish(quality)


def geographic_goal(east_m):
    return NavigateToPointGoal(mode=NavigateToPointGoal.WGS84,
                               latitude_deg=0.0, longitude_deg=math.degrees(east_m / EARTH_EAST_M),
                               has_yaw=True, yaw_enu_rad=math.pi,
                               timeout=rospy.Duration(40), require_geographic_verification=True)


def check(plant, standalone=False):
    snapshots = []
    grids = deque(maxlen=1)
    local_poses = deque(maxlen=1)
    fused_inputs = deque(maxlen=8)
    rospy.Subscriber("/ugv/status", UgvStatus, lambda value: snapshots.append(value), queue_size=1)
    rospy.Subscriber("/ugv/internal/move_base/local_costmap/costmap", OccupancyGrid,
                     lambda grid: grids.append(grid), queue_size=1)
    rospy.Subscriber("/odom", Odometry, lambda pose: local_poses.append(pose), queue_size=1)
    rospy.Subscriber("/ugv/localization/gnss_xy", PoseWithCovarianceStamped,
                     lambda pose: fused_inputs.append(pose), queue_size=5)
    action = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    assert action.wait_for_server(rospy.Duration(12)), "public action not online"
    preparation = action
    if standalone:
        preparation = actionlib.ActionClient("/ugv/calibrate_rtk", NavigateToPointAction)
        assert preparation.wait_for_server(rospy.Duration(5)), "standalone RTK calibration action not online"
    wait_for(lambda: snapshots and snapshots[-1].gnss_valid and snapshots[-1].pose_valid
             and snapshots[-1].base_online and snapshots[-1].stopped, timeout=12)
    assert not snapshots[-1].wgs84_valid and not snapshots[-1].yaw_enu_valid, snapshots[-1]
    assert plant.motion_count == 0, "startup moved before a goal"
    release = rospy.ServiceProxy("/ugv/control/release", Control)
    assert release().accepted, "simulated release rejected"
    wait_for(lambda: not snapshots[-1].hold)
    footprint = rospy.get_param("/ugv/motion/footprint")
    def preparation_observed():
        return grids and local_poses and preparation_candidate(
            grids[-1], local_poses[-1].pose.pose, footprint, 2.0
        )

    wait_for(preparation_observed, timeout=12)

    feedback = []
    preparation_goal = NavigateToPointGoal() if standalone else geographic_goal(2.65)
    canceled = preparation.send_goal(preparation_goal,
                                feedback_cb=lambda _handle, value: feedback.append(value))
    wait_for(lambda: (any(value.phase == value.PREPARING for value in feedback)
                      and plant.motion_count > 0) or canceled.get_result(), timeout=18)
    assert canceled.get_result() is None, canceled.get_result()
    canceled.cancel()
    wait_for(canceled.get_result)
    result = canceled.get_result()
    assert result.code == NavigateToPointResult.CANCELED and result.stop_valid and result.stopped, result
    wait_for(lambda: snapshots[-1].transform_version == 0)
    wait_for(preparation_observed, timeout=12)

    start = plant.x, plant.y
    reverse_before = plant.reverse_count
    if standalone:
        feedback.clear()
        calibration = preparation.send_goal(NavigateToPointGoal(),
                                            feedback_cb=lambda _handle, value: feedback.append(value))
        wait_for(calibration.get_result, timeout=43)
        result = calibration.get_result()
        assert result.code == NavigateToPointResult.SUCCESS and result.stop_valid and result.stopped, result
        assert any(value.phase == value.PREPARING for value in feedback), feedback
        wait_for(lambda: snapshots[-1].alignment_state == UgvStatus.ALIGNMENT_READY
                 and snapshots[-1].transform_version == 1 and snapshots[-1].stopped)
        assert plant.reverse_count > reverse_before, "No guarded reverse motion during calibration return"
        assert math.dist((plant.x, plant.y), start) <= .10, (start, plant.x, plant.y)
        assert snapshots[-1].active_velocity_source == "zero", snapshots[-1]
        print(f"Standalone RTK calibration returned within {math.dist((plant.x, plant.y), start):.3f} m of start")
    feedback.clear()
    projection_started_at = []
    def on_navigation_feedback(_handle, value):
        feedback.append(value)
        if value.projected_target_valid and not projection_started_at:
            projection_started_at.append((plant.x, plant.y, plant.reverse_count))

    final = action.send_goal(geographic_goal(2.65), feedback_cb=on_navigation_feedback)
    wait_for(final.get_result, timeout=43)
    result = final.get_result()
    assert result.code == NavigateToPointResult.SUCCESS, result
    assert result.stop_valid and result.stopped and result.position_error_valid, result
    assert result.error_source == "gnss_xy", result
    assert not result.yaw_error_valid, result
    assert any(value.projected_target_valid and value.transform_version == 1 for value in feedback)
    assert any(value.phase == value.PREPARING for value in feedback) is not standalone, feedback
    if not standalone:
        assert projection_started_at[0][2] > reverse_before, "WGS84 navigation skipped the calibration return"
        assert math.dist(projection_started_at[0][:2], start) <= .15, (start, projection_started_at[0])
    assert math.hypot(plant.x - 2.65, plant.y) < 0.30, (plant.x, plant.y)
    assert abs(plant.yaw) < 0.30, plant.yaw
    wait_for(lambda: snapshots[-1].wgs84_valid and snapshots[-1].yaw_enu_valid)
    geographic = snapshots[-1]
    assert geographic.wgs84_stamp in tuple(plant.source_stamps), geographic
    assert 0.0 <= (geographic.header.stamp - geographic.yaw_enu_stamp).to_sec() < 0.5, geographic
    east = math.radians(geographic.wgs84_longitude_deg) * EARTH_EAST_M
    north = math.radians(geographic.wgs84_latitude_deg) * EARTH_NORTH_M
    assert math.hypot(east - plant.x, north - plant.y) < 0.04, geographic
    assert abs(geographic.yaw_enu_rad - plant.yaw) < 0.08, geographic
    if rospy.get_param("/ugv/internal/slicer_navigate/enable_gnss_fusion", False):
        wait_for(lambda: fused_inputs)
        observation = fused_inputs[-1]
        assert observation.header.frame_id == "map"
        assert observation.header.stamp in tuple(plant.source_stamps), observation.header
        assert observation.pose.covariance[0] > 0 and observation.pose.covariance[7] > 0
    else:
        assert not fused_inputs
    timing = "reused standalone alignment" if standalone else "automatic alignment fallback"
    print(f"Simulated WGS84 {timing} and verified arrival passed ({plant.x:.3f} m final)")


def main():
    rospy.init_node("slicer_geographic_loop_check")
    wait_for(lambda: rospy.has_param("/slicer_lio_projector/base_to_laser")
             and rospy.has_param("/slicer_lio_projector/fast_lio/mapping"))
    if rospy.get_param("/slicer_base_driver/mock", False) is not True:
        raise RuntimeError("The test requires the simulated driver on an isolated ROS Master")
    plant = GeographicPlant()
    try:
        args = rospy.myargv(argv=sys.argv)
        if "--return-rtk-loss" in args:
            check_return_rtk_loss(plant)
        else:
            check(plant, standalone="--standalone" in args)
    finally:
        timers = (plant.fix_timer, plant.timer)
        for timer in timers:
            timer.shutdown()
        for timer in timers:
            timer.join(timeout=1.0)


def check_return_rtk_loss(plant):
    status, grids, odom = (deque(maxlen=1) for _ in range(3))
    rospy.Subscriber("/ugv/status", UgvStatus, status.append, queue_size=1)
    rospy.Subscriber("/ugv/internal/move_base/local_costmap/costmap", OccupancyGrid, grids.append, queue_size=1)
    rospy.Subscriber("/odom", Odometry, odom.append, queue_size=1)
    calibration = actionlib.ActionClient("/ugv/calibrate_rtk", NavigateToPointAction)
    assert calibration.wait_for_server(rospy.Duration(12))
    wait_for(lambda: status and status[-1].gnss_valid and status[-1].pose_valid and status[-1].stopped,
             timeout=12)
    assert status[-1].transform_version == 0
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    footprint = rospy.get_param("/ugv/motion/footprint")
    wait_for(lambda: grids and odom and preparation_candidate(grids[-1], odom[-1].pose.pose, footprint, 2.0),
             timeout=12)
    start = plant.x, plant.y
    action = calibration.send_goal(NavigateToPointGoal(timeout=rospy.Duration(40)))
    wait_for(lambda: plant.reverse_count or action.get_result(), timeout=30)
    assert action.get_result() is None and plant.reverse_count, action.get_result()
    plant.rtk_fixed = False
    wait_for(lambda: status[-1].alignment_state == UgvStatus.ALIGNMENT_DEGRADED)
    assert action.get_result() is None, "RTK must degrade before the return result"
    wait_for(action.get_result, timeout=20)
    result = action.get_result()
    assert result.code == NavigateToPointResult.LOCALIZATION_UNAVAILABLE, result
    assert result.stop_valid and result.stopped and status[-1].transform_version == 1, result
    assert math.dist((plant.x, plant.y), start) <= .10, (start, plant.x, plant.y)

    plant.rtk_fixed = True
    wait_for(lambda: status[-1].alignment_state == UgvStatus.ALIGNMENT_READY)
    previous = plant.motion_count
    retry = calibration.send_goal(NavigateToPointGoal(timeout=rospy.Duration(8)))
    wait_for(retry.get_result, timeout=12)
    result = retry.get_result()
    assert result.code == NavigateToPointResult.SUCCESS and result.stop_valid and result.stopped, result
    assert plant.motion_count == previous and status[-1].transform_version == 1
    print("RTK degraded during reverse return, failed at measured stop, and retained alignment for stationary retry")


if __name__ == "__main__":
    main()
