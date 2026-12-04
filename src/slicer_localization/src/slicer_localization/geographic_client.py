"""Read navigation's fixed geographic reference without owning localization."""

import rospy

from .geographic_session import ArrivalCheck, GeographicUnavailable, project_goal, validate_site, verify_arrival
from .geographic_transform import EnuFrame, GeoPoint, MapFromEnu


REFERENCE_TOPIC = "/ugv/internal/geographic_reference"


class RosGeographicClient:
    def __init__(self):
        from slicer_localization.msg import GeographicReference

        self._message = None
        self._subscriber = rospy.Subscriber(REFERENCE_TOPIC, GeographicReference, self._receive, queue_size=1)

    def _receive(self, message):
        self._message = message

    def _current(self):
        message = self._message
        if message is None or not 0 <= (rospy.Time.now() - message.header.stamp).to_sec() <= 1.0:
            return None
        return message

    @property
    def version(self):
        reference = self._current()
        return reference.version if reference is not None else 0

    @property
    def ready(self):
        reference = self._current()
        return bool(reference is not None and reference.version and reference.ready)

    @staticmethod
    def _frame(reference):
        return EnuFrame(GeoPoint(reference.origin_latitude_deg, reference.origin_longitude_deg,
                                 reference.origin_ellipsoid_height_m))

    def validate_site(self, latitude, longitude, altitude=None):
        reference = self._current()
        if reference is None or not reference.version:
            return GeoPoint(latitude, longitude, altitude)
        return validate_site(self._frame(reference), reference.max_site_radius_m, latitude, longitude, altitude)

    def project(self, latitude, longitude, altitude=None, yaw_enu_rad=None):
        reference = self._current()
        if reference is None or not reference.version or not reference.ready:
            raise GeographicUnavailable("Waiting for an initialized geographic reference and fresh RTK position")
        frame = self._frame(reference)
        point = validate_site(frame, reference.max_site_radius_m, latitude, longitude, altitude)
        pose = reference.map_from_enu
        transform = MapFromEnu(pose.theta, (pose.x, pose.y), 0.0, 0.0)
        return project_goal(frame, transform, reference.version, point, yaw_enu_rad)

    def verify(self, projected, after_stamp_ns, tolerance_m):
        reference = self._current()
        if reference is None or reference.version != projected.transform_version:
            return ArrivalCheck(reason="Geographic transform changed or became unavailable")
        if not reference.ready:
            return ArrivalCheck(reason="No fresh, aligned RTK position for geographic verification")
        return verify_arrival(projected, after_stamp_ns, rospy.Time.now().to_nsec(), tolerance_m,
                              reference.verification_stamp.to_nsec(), reference.verification_x,
                              reference.verification_y, reference.verification_variance_m2,
                              reference.max_fix_age.to_nsec())
