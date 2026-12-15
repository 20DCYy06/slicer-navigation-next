#!/usr/bin/env python3
"""Exercise passive single-antenna alignment and stopped WGS84 verification.

Run ugv.launch with the simulated driver, lidar/perception off, and a geographic
config overriding antenna_baseline_m to 0.40 on a private ROS Master.
"""

from collections import deque
import math

import actionlib
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointGoal, NavigateToPointResult, UgvStatus
from slicer_interfaces.srv import Control
from slicer_localization.msg import GeographicReference

from check_local_ros import Plant, goal as local_goal, wait_for


HEIGHT_M = 30.0
EARTH_EAST_M = 6378137.0 + HEIGHT_M
EARTH_NORTH_M = 6378137.0 * (1.0 - 0.0066943799901413165) + HEIGHT_M


class GeographicPlant(Plant):
    antenna_offset = (.06, .20)

    def __init__(self):
        self.reverse_count = 0
        self.rtk_fixed = True
        # A projected position goal may require an initial alignment turn.
        super().__init__(publish_gyro=True)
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
            antenna_x, antenna_y = self.antenna_offset
            cosine, sine = math.cos(self.yaw), math.sin(self.yaw)
            east = self.x + antenna_x * cosine - antenna_y * sine
            north = self.y + antenna_x * sine + antenna_y * cosine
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


def check(plant):
    status = deque(maxlen=600)
    references = deque(maxlen=600)
    grids = deque(maxlen=1)
    fused_positions = deque(maxlen=100)
    fused_headings = deque(maxlen=20)
    rospy.Subscriber("/ugv/status", UgvStatus, status.append, queue_size=5)
    rospy.Subscriber("/ugv/internal/geographic_reference", GeographicReference, references.append, queue_size=5)
    rospy.Subscriber("/ugv/internal/move_base/local_costmap/costmap", OccupancyGrid, grids.append, queue_size=1)
    rospy.Subscriber("/ugv/localization/gnss_xy", PoseWithCovarianceStamped, fused_positions.append, queue_size=5)
    rospy.Subscriber("/ugv/localization/gnss_yaw", PoseWithCovarianceStamped, fused_headings.append, queue_size=5)
    navigation = actionlib.ActionClient("/ugv/navigate", NavigateToPointAction)
    assert navigation.wait_for_server(rospy.Duration(12)), "public action not online"
    wait_for(lambda: grids and references and status and status[-1].gnss_valid and status[-1].pose_valid
             and status[-1].base_online and status[-1].stopped, timeout=15)
    assert references[-1].version == status[-1].transform_version == 0
    assert not status[-1].wgs84_valid and not status[-1].yaw_enu_valid, status[-1]
    assert plant.motion_count == 0, "startup moved before a goal"
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted, "simulated release rejected"
    wait_for(lambda: not status[-1].hold)

    # A geographic goal cannot request movement to acquire its own reference.
    unaligned = navigation.send_goal(geographic_goal(2.65))
    # The unaligned request may exhaust the normal stopped retries. Observe
    # the full action deadline and still require a localization failure.
    wait_for(unaligned.get_result, timeout=43)
    result = unaligned.get_result()
    assert result.code == NavigateToPointResult.LOCALIZATION_UNAVAILABLE, result
    assert result.stop_valid and result.stopped, result
    assert not fused_positions and not fused_headings
    assert plant.motion_count == 0 and references[-1].version == 0, "unaligned NavGeo commanded motion"

    # Ordinary local navigation supplies enough paired RTK and LIO travel for the
    # passive single-antenna fit. The short early segment must not qualify.
    local = navigation.send_goal(local_goal(1.9))
    wait_for(lambda: plant.x >= .65 or local.get_result(), timeout=16)
    assert local.get_result() is None and plant.motion_count > 0, local.get_result()
    assert references[-1].version == 0, "alignment qualified with less than its configured travel"
    wait_for(local.get_result, timeout=25)
    result = local.get_result()
    assert result.code == NavigateToPointResult.SUCCESS and result.stop_valid and result.stopped, result
    wait_for(lambda: references[-1].ready and status[-1].alignment_state == UgvStatus.ALIGNMENT_READY
             and status[-1].transform_version > 0 and status[-1].wgs84_valid, timeout=8)
    reference = references[-1]
    version = reference.version
    assert version > 0 and plant.x > 1.2 and plant.reverse_count == 0
    frozen = (reference.origin_latitude_deg, reference.origin_longitude_deg,
              reference.origin_ellipsoid_height_m, reference.map_from_enu)
    print(f"Passive fallback aligned during ordinary local travel ({plant.x:.3f} m), with zero prior motion.")

    feedback = deque(maxlen=600)
    target = geographic_goal(2.65)
    final = navigation.send_goal(target, feedback_cb=lambda _, value: feedback.append(value))
    wait_for(final.get_result, timeout=43)
    result = final.get_result()
    assert result.code == NavigateToPointResult.SUCCESS, result
    assert result.stop_valid and result.stopped and result.position_error_valid, result
    assert result.error_source == "gnss_xy" and not result.yaw_error_valid, result
    assert result.longitude_deg == target.longitude_deg and result.latitude_deg == target.latitude_deg, result
    projected = [value for value in feedback if value.projected_target_valid]
    assert projected and all(value.transform_version == version for value in projected), projected
    coordinates = {(value.projected_target.pose.position.x, value.projected_target.pose.position.y)
                   for value in projected}
    assert len(coordinates) == 1, coordinates
    assert all((sample.origin_latitude_deg, sample.origin_longitude_deg,
                sample.origin_ellipsoid_height_m, sample.map_from_enu) == frozen
               and sample.version == version for sample in references if sample.version), references
    assert math.hypot(plant.x - 2.65, plant.y) < .30, (plant.x, plant.y)
    assert plant.reverse_count == 0 and not fused_headings, "single-antenna route used heading or reverse"
    wait_for(lambda: status[-1].wgs84_valid and status[-1].yaw_enu_valid and fused_positions)
    geographic = status[-1]
    assert geographic.wgs84_stamp in tuple(plant.source_stamps), geographic
    east = math.radians(geographic.wgs84_longitude_deg) * EARTH_EAST_M
    north = math.radians(geographic.wgs84_latitude_deg) * EARTH_NORTH_M
    assert math.hypot(east - plant.x, north - plant.y) < .05, geographic
    observation = fused_positions[-1]
    assert observation.header.frame_id == "map" and observation.header.stamp in tuple(plant.source_stamps)
    assert observation.pose.covariance[0] > 0 and observation.pose.covariance[7] > 0
    print(f"WGS84 reused reference {version} and verified stopped GNSS arrival ({plant.x:.3f} m final).")


def main():
    rospy.init_node("slicer_geographic_loop_check")
    wait_for(lambda: rospy.has_param("/slicer_lio_projector/fast_lio/mapping"))
    if rospy.get_param("/slicer_base_driver/mock", False) is not True:
        raise RuntimeError("The test requires the simulated driver on an isolated ROS Master")
    mount = rospy.get_param("/slicer_geographic_localization/geographic")
    assert mount["antenna_baseline_m"] == .40 and mount["heading_baseline_yaw_deg"] == -90., mount
    plant = GeographicPlant()
    try:
        check(plant)
    finally:
        plant.fix_timer.shutdown()
        plant.fix_timer.join(timeout=1.0)
        plant.stop()


if __name__ == "__main__":
    main()
