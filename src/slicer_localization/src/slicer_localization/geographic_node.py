"""ROS adapter for the geographic session owned by the navigation process."""

import math
from threading import RLock

import rospy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from slicer_interfaces.msg import UgvStatus
from slicer_interfaces.srv import MapToWgs84, MapToWgs84Response
from std_msgs.msg import Bool

from .alignment import AlignmentLimits, PlanarPose
from .geographic_session import GeographicSession, GeographicUnavailable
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
    def __init__(self, preparation_timeout_s=60.0):
        self._lock = RLock()
        self.operational = bool(rospy.get_param("~enable_geographic_navigation", False))
        self._fusion_enabled = self.operational and bool(rospy.get_param("~enable_gnss_fusion", False))
        config = rospy.get_param("~geographic", {})
        origin = config.get("origin")
        self._baseline_yaw_deg = config.get("heading_baseline_yaw_deg")
        if self._baseline_yaw_deg is not None:
            if not finite(self._baseline_yaw_deg) or "antenna_offset_xy_m" not in config:
                raise ValueError("Dual-antenna heading requires a finite baseline angle and measured ANT1 offset")
        self._lio_frame = config.get("lio_frame", "odom")
        self._lio_child_frame = config.get("lio_child_frame", "base_link")
        self._map_frame = "map"
        fix_age_ns = int(config.get("max_fix_age_s", 2.5) * 1e9)
        self._fix_adapter = FixAdapter(frame=config.get("antenna_frame", "gnss_link"),
                                       max_age_ns=fix_age_ns,
                                       assumed_std_m=config.get("fallback_position_std_m", 0.5))
        self._session = GeographicSession(
            config.get("antenna_offset_xy_m", (0.065, 0.0)), GeoPoint(**origin) if origin else None,
            max_fix_age_ns=fix_age_ns, max_pose_gap_ns=int(config.get("max_pose_gap_s", 0.5) * 1e9),
            max_innovation_m=config.get("max_innovation_m", 3.0),
            max_site_radius_m=config.get("max_site_radius_m", 1000.0),
            preparation_timeout_ns=int(preparation_timeout_s * 1e9),
            limits=AlignmentLimits(**config.get("alignment", {})),
        )
        self._last_tick_ns = 0
        self._last_heading_published_ns = 0
        self._status_pub = rospy.Publisher("/ugv/internal/geographic_status", UgvStatus, queue_size=1)
        self._xy_pub = rospy.Publisher("/ugv/localization/gnss_xy", PoseWithCovarianceStamped, queue_size=10)
        self._yaw_pub = rospy.Publisher("/ugv/localization/gnss_yaw", PoseWithCovarianceStamped, queue_size=10)
        self._heading_active_pub = rospy.Publisher("/ugv/localization/absolute_heading_active",
                                                   Bool, queue_size=1, latch=True)
        self._heading_active_pub.publish(False)
        self._subscribers = [
            rospy.Subscriber(config.get("fix_topic", "/gnss/fix"), NavSatFix, self._fix, queue_size=40),
            rospy.Subscriber(config.get("quality_topic", "/gnss/fix_quality"), DiagnosticArray,
                             self._quality, queue_size=40),
            rospy.Subscriber(config.get("map_pose_topic", "/odometry/global"), Odometry,
                             self._map_pose, queue_size=50),
            rospy.Subscriber(config.get("lio_pose_topic", "/lio/odom"), Odometry,
                             self._lio_pose, queue_size=50),
        ]
        if self.operational and self._baseline_yaw_deg is not None:
            from slicer_gnss.msg import Heading

            self._subscribers.append(rospy.Subscriber("/gnss/heading", Heading, self._heading, queue_size=40))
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
                  and finite(message.heading_std_deg) and message.heading_std_deg > 0)
        yaw = antenna_heading_to_enu(message.heading_deg, self._baseline_yaw_deg) if usable else None
        variance = math.radians(message.heading_std_deg) ** 2 if usable else 0.0
        with self._lock:
            self._session.add_heading(HeadingObservation(stamp_ns, message.source_session, yaw, variance))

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
        latest = self._session.latest_map_observation
        return (self._session.version != 0 and self._session.can_prepare(now_ns)
                and (latest is None or latest.innovation_m <= self._session.max_innovation_m))

    @property
    def healthy(self):
        with self._lock:
            return self._healthy(rospy.Time.now().to_nsec())

    @property
    def ready(self):
        return self.operational and self.healthy

    @property
    def can_prepare(self):
        with self._lock:
            return self.operational and self._session.can_prepare(rospy.Time.now().to_nsec())

    @property
    def version(self):
        with self._lock:
            return self._session.version

    def begin_preparation(self):
        with self._lock:
            if self.operational:
                self._session.begin_preparation(rospy.Time.now().to_nsec())

    def candidate_ready(self):
        with self._lock:
            return self.operational and self._session.candidate_ready(rospy.Time.now().to_nsec())

    def commit(self, stopped):
        with self._lock:
            return self.operational and self._session.commit(stopped, rospy.Time.now().to_nsec())

    def stationary_candidate_ready(self):
        if not self.operational or self._baseline_yaw_deg is None:
            return False
        with self._lock:
            return self._session.stationary_candidate_ready(rospy.Time.now().to_nsec())

    def commit_stationary(self, stopped_stamp):
        with self._lock:
            return self.operational and self._session.commit_stationary(
                True, rospy.Time.now().to_nsec(), stopped_stamp.to_nsec())

    def cancel_preparation(self):
        with self._lock:
            self._session.cancel_preparation()

    def validate_site(self, latitude, longitude, altitude_ellipsoid_m=None):
        with self._lock:
            self._session.validate_site(latitude, longitude, altitude_ellipsoid_m)

    def project(self, latitude, longitude, altitude_ellipsoid_m=None, yaw_enu_rad=None):
        with self._lock:
            if not self.operational:
                raise GeographicUnavailable("Geographic navigation requires an explicitly enabled replay or field profile")
            return self._session.project(latitude, longitude, altitude_ellipsoid_m, yaw_enu_rad)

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

    def verify(self, projected, after_stamp_ns, tolerance_m):
        with self._lock:
            return self._session.verify(projected, after_stamp_ns, rospy.Time.now().to_nsec(), tolerance_m)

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
        if not self._session.heading_active:
            self._session.heading_active = True
            self._heading_active_pub.publish(True)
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
        if not self.operational:
            message.geographic_reason = "Geographic navigation is disabled pending localization replay or validation"
        elif session.version:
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
                message.geographic_reason = "Synchronized positioning unavailable or GNSS innovation too large"
            else:
                message.alignment_state = message.ALIGNMENT_READY
                message.geographic_reason = ("" if fix.covariance_measured else
                                             "RTK using conservative assumed horizontal uncertainty")
        return message

    def _tick(self, _event):
        now = rospy.Time.now()
        stamp_ns = now.to_nsec()
        with self._lock:
            if stamp_ns < self._last_tick_ns:
                self._fix_adapter.reset()
                self._session.invalidate("ROS clock moved backwards")
            self._last_tick_ns = stamp_ns
            if not self._session.heading_active and self._last_heading_published_ns:
                self._last_heading_published_ns = 0
                self._heading_active_pub.publish(False)
            if self._fusion_enabled:
                self._publish_heading(stamp_ns)
            observations = []
            for fix in self._fix_adapter.poll(stamp_ns):
                observations.extend(self._session.observe(fix, stamp_ns))
                if not fix.usable:
                    observations.clear()
            observations.extend(self._session.process_pending(stamp_ns))
            if self._fusion_enabled and self._healthy(stamp_ns):
                self._publish_observations(observations)
            self._status_pub.publish(self._status(now))
