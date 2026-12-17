import unittest
from pathlib import Path
from threading import RLock
from types import SimpleNamespace
from unittest.mock import patch

import rospy
from geometry_msgs.msg import PoseStamped
from slicer_interfaces.msg import UgvStatus
from slicer_interfaces.srv import MapToWgs84Request

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_localization/src"))

from slicer_localization.geographic_node import RosGeographicSession


class GeographicStatusTest(unittest.TestCase):
    def setUp(self):
        self.now = rospy.Time(10)
        self.fix_fresh = self.synchronized = self.covariance_measured = True
        self.node = RosGeographicSession.__new__(RosGeographicSession)
        self.node._lock = RLock()
        self.node._map_frame = "map"
        self.session = SimpleNamespace(
            version=1, reason="", latest_fix=SimpleNamespace(
                valid=True, fix_type=3, fix=SimpleNamespace(stamp_ns=9_950_000_000,
                                                            received_ns=9_960_000_000),
                fresh=lambda *_: self.fix_fresh),
            max_fix_age_ns=2_500_000_000,
            fix_fresh=lambda _: self.fix_fresh,
            can_prepare=lambda _: self.fix_fresh and self.synchronized,
            base_geographic_position=lambda _: (
                (SimpleNamespace(latitude=31.0, longitude=118.0), 9_950_000_000)
                if self.fix_fresh and self.synchronized else None),
            heading_enu=lambda _: None,
            unproject=lambda x, y: SimpleNamespace(latitude=31.0 + x, longitude=118.0 + y),
        )
        self.node._session = self.session
        self.point = PoseStamped()
        self.point.header.frame_id = "map"
        self.point.header.stamp = self.now

    def status_and_projection(self):
        self.session.latest_fix.covariance_measured = self.covariance_measured
        with patch.object(rospy.Time, "now", return_value=self.now):
            status = self.node._status(self.now)
            projection = self.node._map_to_wgs84(MapToWgs84Request(self.point))
        return status, projection

    def test_recovered_fix_reports_missing_geometry_without_unlocking_projection(self):
        self.session.version = 0
        self.session.reason = "Receiver reports an invalid GNSS fix"
        self.session.antenna_mount = object()
        self.session.phase_centers = None
        for fresh in (False, True, False):
            self.fix_fresh = fresh
            status, projection = self.status_and_projection()
            self.assertEqual(status.alignment_state, UgvStatus.ALIGNMENT_UNAVAILABLE)
            self.assertFalse(projection.success)
            self.assertEqual(projection.reason, status.geographic_reason)
            if fresh:
                self.assertIn("baseline", status.geographic_reason)
            else:
                self.assertEqual(status.geographic_reason, self.session.reason)
        self.fix_fresh = True
        self.session.phase_centers = ((.06, .162, .365), (.06, -.162, .365))
        self.session.reason = "alignment needs more distinct positions"
        self.assertEqual(self.status_and_projection()[0].geographic_reason, self.session.reason)

    def test_position_and_waypoint_stay_ready_between_receiver_uncertainty_updates(self):
        for measured in (True, False, True):
            self.covariance_measured = measured
            status, projection = self.status_and_projection()
            self.assertEqual(status.alignment_state, UgvStatus.ALIGNMENT_READY)
            self.assertEqual(status.transform_version, 1)
            self.assertTrue(status.wgs84_valid)
            self.assertEqual(bool(status.geographic_reason), not measured)
            self.assertTrue(projection.success, projection.reason)
            self.assertEqual((projection.latitude_deg, projection.longitude_deg), (31.0, 118.0))

    def test_stale_fix_and_unsynchronized_pose_keep_waypoint_blocked(self):
        for fresh, synchronized in ((False, True), (True, False)):
            self.fix_fresh, self.synchronized = fresh, synchronized
            status, projection = self.status_and_projection()
            self.assertEqual(status.alignment_state, UgvStatus.ALIGNMENT_DEGRADED)
            self.assertEqual(status.transform_version, 1)
            self.assertFalse(projection.success)
