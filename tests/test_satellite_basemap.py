from pathlib import Path
import sys
from queue import SimpleQueue
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
from slicer_interfaces.msg import UgvStatus

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_operator_ui/src"))
from slicer_operator_ui.satellite_basemap import SatelliteBasemap, alignment_version, project_samples


class SatelliteAlignmentTest(unittest.TestCase):
    @patch.object(rospy.Time, "now", return_value=rospy.Time(10))
    def test_use_only_current_ready_alignment(self, _now):
        status = UgvStatus(alignment_state=UgvStatus.ALIGNMENT_READY, transform_version=4, wgs84_valid=True)
        status.header.stamp = rospy.Time(10)
        self.assertEqual(alignment_version(status), 4)
        status.alignment_state = UgvStatus.ALIGNMENT_DEGRADED
        self.assertIsNone(alignment_version(status))
        status.alignment_state = UgvStatus.ALIGNMENT_READY
        status.header.stamp = rospy.Time(8)
        self.assertIsNone(alignment_version(status))

    @patch.object(rospy.Time, "now", return_value=rospy.Time(10))
    def test_degraded_alignment_keeps_the_displayed_tiles_until_version_changes(self, _now):
        basemap = SatelliteBasemap.__new__(SatelliteBasemap)
        basemap.version = 4
        basemap.visible = True
        basemap.reset = Mock()
        basemap.action = Mock()
        basemap.action.isChecked.return_value = True
        basemap.projected = SimpleQueue()
        basemap.completed = None
        status = UgvStatus(alignment_state=UgvStatus.ALIGNMENT_DEGRADED, transform_version=4)
        status.header.stamp = rospy.Time(10)
        basemap.update(status, None)
        basemap.reset.assert_not_called()
        self.assertEqual(basemap.version, 4)
        status.transform_version = 5
        basemap.update(status, None)
        basemap.reset.assert_called_once()
        self.assertIsNone(basemap.version)

    @patch.object(rospy.Time, "now", return_value=rospy.Time(10))
    def test_sample_map_axes_with_fresh_versioned_requests(self, _now):
        points = []

        def convert(pose):
            self.assertEqual(pose.header.frame_id, "map")
            self.assertEqual(pose.header.stamp, rospy.Time(10))
            xy = pose.pose.position.x, pose.pose.position.y
            points.append(xy)
            return SimpleNamespace(success=True, transform_version=5, latitude_deg=32, longitude_deg=116)

        samples = project_samples(convert, (3, -4), 5)
        self.assertEqual(points, [(3, -4), (23, -4), (3, 16)])
        self.assertEqual(samples[0], (3, -4, 32, 116))

    @patch.object(rospy.Time, "now", return_value=rospy.Time(10))
    def test_reject_projection_that_crossed_alignment_versions(self, _now):
        results = iter([
            SimpleNamespace(success=True, transform_version=5, latitude_deg=32, longitude_deg=116),
            SimpleNamespace(success=True, transform_version=6, latitude_deg=32, longitude_deg=116),
        ])
        with self.assertRaises(ValueError):
            project_samples(lambda _pose: next(results), (3, -4), 5)
