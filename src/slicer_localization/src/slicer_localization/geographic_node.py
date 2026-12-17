"""Resident ROS adapter for geographic localization and GNSS observations."""

import math
from threading import RLock
from time import monotonic_ns

import rospy
import tf2_ros
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, QuaternionStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from slicer_interfaces.msg import UgvStatus
from slicer_interfaces.srv import MapToWgs84, MapToWgs84Response
from tf.transformations import euler_from_quaternion

from .alignment import AlignmentLimits, PlanarPose
from .antenna_geometry import AntennaMount, Tilt
from .geographic_client import REFERENCE_TOPIC
from .geographic_session import GeographicSession
from .geographic_transform import GeoPoint, finite
from .gnss_adapter import Fix, FixAdapter, FixQuality
from .heading import HeadingObservation, antenna_heading_to_enu


def _time(stamp_ns):
    return rospy.Time(*divmod(stamp_ns, 1_000_000_000))


def _pose(message):
    value = message.pose.pose
    q = value.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or abs(norm - 1.0) > 0.02:
        raise ValueError("odometry quaternion is not unit length")
    sine = 2.0 * (q.w * q.z + q.x * q.y) / norm ** 2
    cosine = 1.0 - 2.0 * (q.y ** 2 + q.z ** 2) / norm ** 2
    return PlanarPose(message.header.stamp.to_nsec(), value.position.x, value.position.y,
                      math.atan2(sine, cosine))


class RosGeographicSession:
    def __init__(self):
        from slicer_gnss.msg import Heading
        from slicer_localization.msg import GeographicReference

        self._lock = RLock()
        config = rospy.get_param("~geographic", {})
        origin = config.get("origin")
        self._mount = AntennaMount(rospy.get_param("~base_to_laser")["translation"],
                                   config["antenna_center_above_laser_m"],
                                   config["heading_baseline_yaw_deg"])
        self._lio_frame = config.get("lio_frame", "odom")
        self._lio_child_frame = config.get("lio_child_frame", "base_link")
        self._map_frame = "map"
        fix_age_ns = int(config.get("max_fix_age_s", 2.5) * 1e9)
        self._fix_adapter = FixAdapter(frame=config.get("antenna_frame", "gnss_link"),
                                       max_age_ns=fix_age_ns,
                                       assumed_std_m=config.get("fallback_position_std_m", 0.5))
        self._session = GeographicSession(
            None, GeoPoint(**origin) if origin else None,
            antenna_mount=self._mount, baseline_m=config.get("antenna_baseline_m"),
            max_fix_age_ns=fix_age_ns, max_pose_gap_ns=int(config.get("max_pose_gap_s", 0.5) * 1e9),
            max_site_radius_m=config.get("max_site_radius_m", 1000.0),
            limits=AlignmentLimits(**config.get("alignment", {})),
            version_seed=monotonic_ns() // 1_000_000,
        )
        self._last_tick_ns = 0
        self._last_heading_published_ns = 0
        self._status_pub = rospy.Publisher("/ugv/internal/geographic_status", UgvStatus, queue_size=1)
        self._xy_pub = rospy.Publisher("/ugv/localization/gnss_xy", PoseWithCovarianceStamped, queue_size=10)
        self._yaw_pub = rospy.Publisher("/ugv/localization/gnss_yaw", PoseWithCovarianceStamped, queue_size=10)
        self._reference_type = GeographicReference
        self._reference_pub = rospy.Publisher(REFERENCE_TOPIC, GeographicReference, queue_size=1, latch=True)
        self._static_frames = tf2_ros.StaticTransformBroadcaster()
        self._antenna_frames_published = False
        self._subscribers = [
            rospy.Subscriber(config.get("fix_topic", "/gnss/fix"), NavSatFix, self._fix, queue_size=40),
            rospy.Subscriber(config.get("quality_topic", "/gnss/fix_quality"), DiagnosticArray,
                             self._quality, queue_size=40),
            rospy.Subscriber(config.get("map_pose_topic", "/odometry/global"), Odometry,
                             self._map_pose, queue_size=50),
            rospy.Subscriber(config.get("lio_pose_topic", "/lio/odom"), Odometry,
                             self._lio_pose, queue_size=50),
            rospy.Subscriber("/gnss/heading", Heading, self._heading, queue_size=40),
            rospy.Subscriber("/lio/base_attitude", QuaternionStamped, self._attitude, queue_size=50),
        ]
        self._timer = rospy.Timer(rospy.Duration(0.1), self._tick, reset=True)
        self._map_to_wgs84_service = rospy.Service("/ugv/map_to_wgs84", MapToWgs84, self._map_to_wgs84)

    def _fix(self, message):
        received = rospy.Time.now().to_nsec()
        try:
            altitude = message.altitude if math.isfinite(message.altitude) else None
            point = GeoPoint(message.latitude, message.longitude, altitude)
        except ValueError:
            point = None
        with self._lock:
            self._fix_adapter.add_fix(Fix(message.header.stamp.to_nsec(), received, point,
                                          message.status.status, message.header.frame_id,
                                          tuple(message.position_covariance), message.position_covariance_type))

    def _quality(self, message):
        received = rospy.Time.now().to_nsec()
        for status in message.status:
            if status.name != "cup_gnss/receiver":
                continue
            quality = FixQuality(message.header.stamp.to_nsec(), received,
                                 {pair.key: pair.value for pair in status.values})
            with self._lock:
                self._fix_adapter.add_quality(quality)
            return

    def _heading(self, message):
        stamp_ns = message.header.stamp.to_nsec()
        if (message.header.frame_id != self._fix_adapter.frame or not message.source_session
                or not 0 < stamp_ns <= rospy.Time.now().to_nsec()):
            return
        usable = (message.usable and finite(message.heading_deg)
                  and finite(message.heading_std_deg) and message.heading_std_deg > 0
                  and finite(message.baseline_m) and message.baseline_m > 0)
        yaw = antenna_heading_to_enu(message.heading_deg, self._mount.baseline_yaw_deg) if usable else None
        variance = math.radians(message.heading_std_deg) ** 2 if usable else 0.0
        with self._lock:
            self._session.add_heading(HeadingObservation(stamp_ns, message.source_session, yaw, variance,
                                                         message.baseline_m))

    def _attitude(self, message):
        if message.header.frame_id != "odom":
            return
        q = message.quaternion
        values = q.x, q.y, q.z, q.w
        if not abs(math.hypot(*values) - 1.0) <= .02:
            return
        roll, pitch, _ = euler_from_quaternion(values)
        try:
            tilt = Tilt(message.header.stamp.to_nsec(), roll, pitch)
        except ValueError:
            return
        with self._lock:
            self._session.add_attitude(tilt)

    def _map_pose(self, message):
        self._append_pose(message, self._map_frame, "base_link", self._session.add_map_pose)

    def _lio_pose(self, message):
        self._append_pose(message, self._lio_frame, self._lio_child_frame, self._session.add_lio_pose)

    def _append_pose(self, message, frame, child, append):
        if (message.header.frame_id, message.child_frame_id) != (frame, child):
            return
        try:
            pose = _pose(message)
        except ValueError:
            return
        with self._lock:
            append(pose)

    def _healthy(self, now_ns):
        return self._session.version != 0 and self._session.can_prepare(now_ns)

    def _map_to_wgs84(self, request):
        point = request.map_point
        if point.header.frame_id != self._map_frame:
            return MapToWgs84Response(reason="Point must be in the map frame")
        with self._lock:
            now = rospy.Time.now()
            if point.header.stamp.is_zero() or not 0 <= (now - point.header.stamp).to_sec() <= 1.0:
                return MapToWgs84Response(reason="Map point has expired")
            status = self._status(now)
            if status.alignment_state != status.ALIGNMENT_READY or not status.wgs84_valid:
                return MapToWgs84Response(
                    reason=status.geographic_reason or "Waiting for a fresh map-synchronized RTK position"
                )
            try:
                target = self._session.unproject(point.pose.position.x, point.pose.position.y)
            except ValueError as error:
                return MapToWgs84Response(reason=str(error))
            return MapToWgs84Response(success=True, latitude_deg=target.latitude, longitude_deg=target.longitude,
                                     transform_version=status.transform_version)

    def _publish_reference(self, now, ready):
        session = self._session
        message = self._reference_type()
        message.header.stamp = now
        message.header.frame_id = self._map_frame
        message.version = session.version
        message.ready = ready
        if session.version:
            origin = session.frame.origin
            message.origin_latitude_deg = origin.latitude
            message.origin_longitude_deg = origin.longitude
            message.origin_ellipsoid_height_m = origin.altitude_ellipsoid_m
            message.map_from_enu.x, message.map_from_enu.y = session.transform.translation
            message.map_from_enu.theta = session.transform.yaw
            message.max_site_radius_m = session.max_site_radius_m
            message.max_fix_age = rospy.Duration(*divmod(session.max_fix_age_ns, 1_000_000_000))
            sample = session.latest_measured_map_observation
            if sample is not None and ready:
                message.verification_stamp = _time(sample.stamp_ns)
                message.verification_x, message.verification_y = sample.x, sample.y
                message.verification_variance_m2 = sample.largest_variance
        self._reference_pub.publish(message)

    def _publish_antenna_frames(self, now):
        centers = self._session.phase_centers
        if self._antenna_frames_published or centers is None:
            return
        frames = []
        for frame, xyz in zip((self._fix_adapter.frame, "gnss_secondary_link"), centers):
            message = TransformStamped()
            message.header.stamp = now
            message.header.frame_id = "base_link"
            message.child_frame_id = frame
            message.transform.translation.x, message.transform.translation.y, message.transform.translation.z = xyz
            message.transform.rotation.w = 1.0
            frames.append(message)
        self._static_frames.sendTransform(frames)
        self._antenna_frames_published = True

    def _publish_observations(self, observations):
        for observation in observations:
            message = PoseWithCovarianceStamped()
            message.header.stamp = _time(observation.stamp_ns)
            message.header.frame_id = self._map_frame
            message.pose.pose.position.x, message.pose.pose.position.y = observation.x, observation.y
            message.pose.pose.orientation.w = 1.0
            for index, value in zip((0, 1, 6, 7), observation.covariance):
                message.pose.covariance[index] = value
            for index in (14, 21, 28, 35):
                message.pose.covariance[index] = 1e6
            self._xy_pub.publish(message)

    def _publish_heading(self, now_ns):
        heading = self._session.heading_for_fusion(now_ns)
        if heading is None or heading.stamp_ns <= self._last_heading_published_ns:
            return
        self._last_heading_published_ns = heading.stamp_ns
        message = PoseWithCovarianceStamped()
        message.header.stamp = _time(heading.stamp_ns)
        message.header.frame_id = self._map_frame
        message.pose.pose.orientation.z = math.sin(heading.yaw_map_rad / 2.0)
        message.pose.pose.orientation.w = math.cos(heading.yaw_map_rad / 2.0)
        message.pose.covariance[35] = heading.variance
        for index in (0, 7, 14, 21, 28):
            message.pose.covariance[index] = 1e6
        self._yaw_pub.publish(message)

    def _status(self, now):
        now_ns = now.to_nsec()
        session = self._session
        message = UgvStatus()
        message.header.stamp = now
        message.transform_version = session.version
        fix = session.latest_fix
        if fix:
            message.gnss_fix_type = fix.fix_type
            message.gnss_valid = fix.valid and fix.fresh(now_ns, session.max_fix_age_ns)
            message.gnss_stamp = _time(fix.fix.stamp_ns)
            message.gnss_received_stamp = _time(fix.fix.received_ns)
        message.alignment_state = message.ALIGNMENT_UNAVAILABLE
        message.geographic_reason = session.reason
        # A recovered fix can still be waiting for the first measured lever arm.
        if (not session.version and session.antenna_mount is not None
                and session.phase_centers is None and session.fix_fresh(now_ns)):
            message.geographic_reason = "RTK Fixed, waiting for UM982 dual-antenna baseline"
        if session.version:
            position = session.base_geographic_position(now_ns)
            if position is not None:
                point, stamp_ns = position
                message.wgs84_latitude_deg, message.wgs84_longitude_deg = point.latitude, point.longitude
                message.wgs84_stamp = _time(stamp_ns)
                message.wgs84_valid = True
            heading = session.heading_enu(now_ns)
            if heading is not None:
                message.yaw_enu_rad, stamp_ns = heading
                message.yaw_enu_stamp = _time(stamp_ns)
                message.yaw_enu_valid = True
            message.alignment_state = message.ALIGNMENT_DEGRADED
            if not session.fix_fresh(now_ns):
                message.geographic_reason = "No fresh RTK Fixed position"
            elif not self._healthy(now_ns):
                message.geographic_reason = "Synchronized positioning unavailable"
            else:
                message.alignment_state = message.ALIGNMENT_READY
                message.geographic_reason = ("" if fix.covariance_measured else
                                             "RTK using conservative assumed horizontal uncertainty")
        return message

    def _tick(self, _event):
        with self._lock:
            now = rospy.Time.now()
            stamp_ns = now.to_nsec()
            if stamp_ns < self._last_tick_ns:
                self._fix_adapter.reset()
                self._session.invalidate("ROS clock moved backwards")
                self._last_heading_published_ns = 0
            self._last_tick_ns = stamp_ns
            observations = []
            for fix in self._fix_adapter.poll(stamp_ns):
                observations.extend(self._session.observe(fix, stamp_ns))
                if not fix.usable:
                    observations.clear()
            observations.extend(self._session.process_pending(stamp_ns))
            self._session.initialize(stamp_ns)
            self._publish_heading(stamp_ns)
            self._publish_observations(observations)
            self._publish_antenna_frames(now)
            status = self._status(now)
            self._status_pub.publish(status)
            self._publish_reference(now, status.alignment_state == UgvStatus.ALIGNMENT_READY)
