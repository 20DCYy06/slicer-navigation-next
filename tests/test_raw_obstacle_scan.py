import importlib.util
import io
import math
from pathlib import Path
import unittest
from xml.etree import ElementTree

from geometry_msgs.msg import TransformStamped
from livox_ros_driver2.msg import CustomMsg, CustomPoint
import numpy as np
import rospy
import yaml


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'src/slicer_perception/scripts/raw_obstacle_scan.py'
CONFIG = ROOT / 'src/slicer_perception/config/raw_scan.yaml'


def load_projector():
    spec = importlib.util.spec_from_file_location('raw_obstacle_scan', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def pose(x=0., y=0., z=0., yaw=0.):
    return np.array((x, y, z)), np.array((0., 0., math.sin(yaw / 2), math.cos(yaw / 2)))


def samples(*positions):
    return np.array([(*xyz, 0, 0, 0) for xyz in positions], dtype=float)


class RawObstacleScanTest(unittest.TestCase):
    def setUp(self):
        self.module = load_projector()
        self.projector = self.module.RawScanProjector(yaml.safe_load(CONFIG.read_text()))
        self.mount = pose(x=.06, z=.115)

    def test_near_hit_uses_lidar_origin_and_empty_sectors_are_nan(self):
        ranges = self.projector.project(samples((.20, 0., 0.)), self.mount, pose(), pose(), 0)
        np.testing.assert_array_equal(np.flatnonzero(np.isfinite(ranges)), [360])
        self.assertAlmostEqual(ranges[360], .20)
        self.assertFalse(np.isinf(ranges).any())

    def test_body_and_bad_quality_block_farther_returns_in_the_same_ray(self):
        records = samples((-.12, 0., .02), (-.50, 0., 0.), (.18, 0., 0.), (.55, 0., 0.),
                          (0., .50, 0.))
        records[2, 4] = 0x20
        ranges = self.projector.project(records, self.mount, pose(), pose(), 0)
        self.assertTrue(np.isnan(ranges[0]))
        self.assertTrue(np.isnan(ranges[360]))
        self.assertAlmostEqual(ranges[540], .50)

    def test_ground_echo_does_not_block_an_in_band_endpoint(self):
        # Same azimuth, but this floor echo falls below the obstacle height band.
        ranges = self.projector.project(samples((.17, 0., -.11), (.55, 0., 0.)),
                                        self.mount, pose(), pose(), 0)
        self.assertAlmostEqual(ranges[360], .55)

    def test_deskew_matches_early_and_late_observations_of_a_fixed_point(self):
        first, last = pose(), pose(x=.06, y=.04, yaw=.18)
        world = np.array((.55, -.12, 0.))
        to_last = last[1] * np.array((-1, -1, -1, 1))
        final = self.module.rotate(world - last[0], to_last)
        records = samples(world, final)
        records[1, 3] = 100_000_000
        ranges = self.projector.project(records, self.mount, first, last, 100_000_000)
        only_last = self.projector.project(records[1:], self.mount, last, last, 100_000_000)
        np.testing.assert_allclose(ranges, only_last, equal_nan=True)
        np.testing.assert_allclose(ranges[np.isfinite(ranges)], [np.linalg.norm(final[:2])])

    def test_deskewed_rays_are_checked_for_blockers_from_the_end_origin(self):
        first, last = pose(y=-.10), pose()
        # Acquisition-frame rays differ. In the final frame the crop hit
        # moves in front of the retained endpoint on the same azimuth.
        records = samples((-.12, .095, .02), (-.55, 0., 0.))
        records[0, 3] = 40_000_000
        records[1, 3] = 100_000_000
        records[1, 1] = .035 * .55 / .12
        ranges = self.projector.project(records, self.mount, first, last, 100_000_000)
        self.assertFalse(np.isfinite(ranges).any())

    def test_packet_stamp_is_at_sweep_end_and_native_projection_does_not_deskew_again(self):
        message = CustomMsg()
        message.header.frame_id = 'laser_link'
        message.header.stamp = rospy.Time(10)
        message.points = [CustomPoint(x=.20), CustomPoint(offset_time=100_000_000, x=.20)]
        message.point_num = 2
        serialized = io.BytesIO()
        message.serialize(serialized)
        raw = self.module.packed_message_type(CustomMsg)().deserialize(serialized.getvalue())
        seen = []

        def lookup(target, source, stamp):
            seen.append((target, source, stamp.to_sec()))
            transform = TransformStamped()
            transform.transform.rotation.w = 1.
            if target == 'base_link':
                transform.transform.translation.x = .06
                transform.transform.translation.z = .115
            return transform

        scan = self.projector.packet(raw, lookup)
        self.assertEqual(scan.header.frame_id, 'laser_link')
        self.assertEqual(scan.header.stamp, rospy.Time(10, 100_000_000))
        self.assertIn(('odom', 'laser_link', 10.), seen)
        self.assertIn(('odom', 'laser_link', 10.1), seen)
        self.assertEqual(scan.time_increment, 0.)
        self.assertAlmostEqual(scan.angle_max, scan.angle_min + 719 * scan.angle_increment)


class ObstacleWiringTest(unittest.TestCase):
    def test_normal_navigation_keeps_the_legacy_scan_source_and_local_clearing(self):
        navigation = ROOT / 'src/slicer_navigation'
        maps = yaml.safe_load((navigation / 'config/costmaps.yaml').read_text())
        for name in ('global_costmap', 'local_costmap'):
            layer = maps[name]['obstacle_layer']
            self.assertEqual(layer['observation_sources'], 'scan')
            self.assertEqual(layer['scan']['topic'], '/scan')
        self.assertFalse(maps['global_costmap']['obstacle_layer']['scan']['inf_is_valid'])
        self.assertTrue(maps['local_costmap']['obstacle_layer']['scan']['inf_is_valid'])
        for name, prefix in [('navigation.launch', 'local_costmap'), ('guard_costmap.launch', 'costmaps/local_costmap')]:
            launch = ElementTree.parse(navigation / 'launch' / name)
            params = {entry.get('name') for entry in launch.iter('param')}
            self.assertNotIn(prefix + '/obstacle_layer/scan/topic', params)
            self.assertNotIn(prefix + '/obstacle_layer/scan/inf_is_valid', params)
        nav = {entry.get('name'): entry.get('value')
               for entry in ElementTree.parse(navigation / 'launch/navigation.launch').iter('param')}
        self.assertEqual(nav['scan_topic'], '/scan')
        self.assertEqual(nav['scan_frame'], 'base_link')
        launch = ROOT / 'src/slicer_perception/launch/perception.launch'
        names = [node.get('type') for node in ElementTree.parse(launch).iter('node')]
        self.assertIn('self_scan_filter.py', names)
        self.assertNotIn('raw_obstacle_scan.py', names)
