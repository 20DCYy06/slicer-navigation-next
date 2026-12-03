"""Exercise one crop/projection path and its marking, clearing and compatibility outputs."""
import importlib.util
import io
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from tf.transformations import quaternion_from_euler
import yaml


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'src/slicer_perception/scripts/unified_obstacle_cloud.py'
CONFIG = ROOT / 'src/slicer_perception/config'


def pose(x=0., y=0., z=0., yaw=0.):
    return np.array([x, y, z]), quaternion_from_euler(0., 0., yaw)


def observed(x, y=0., z=.065, offset=0, tag=0x10, line=0):
    return [x, y, z, offset, tag, line]


class UnifiedPerceptionTest(unittest.TestCase):
    def setUp(self):
        self.assertTrue(SCRIPT.exists(), 'Unified perception node is missing')
        spec = importlib.util.spec_from_file_location('unified_obstacle_cloud', SCRIPT)
        self.node = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.node)
        self.scan = yaml.safe_load((CONFIG / 'scan.yaml').read_text())
        self.cfg = {'crop_boxes': [
            dict(name='chassis_fixture', min=[-.125, -.113, 0.], max=[.110, .113, .115]),
            dict(name='arm_fixture', min=[-.10, -.11, .23], max=[.17, .11, .50]),
        ]}
        self.project = self.node.UnifiedProjector(self.scan, self.cfg, 4)
        self.mount = pose(.060, 0., .115)
        self.origin = pose(.060, 0., .115)

    def points(self, *samples, last=None, duration=0):
        return self.project.project(np.asarray(samples), self.mount, self.origin,
                                    self.origin if last is None else last, duration)

    def test_self_cropped_near_return_never_opens_far_ray(self):
        p = self.points(observed(.03, z=-.035), observed(.50))
        self.assertEqual(len(p.removed), 1)
        self.assertEqual(len(p.marking), 1)
        self.assertEqual(len(p.clearing), 0)
        self.assertTrue(np.isnan(p.scan).all())

    def test_out_of_height_returns_do_not_block_an_in_height_clearing_ray(self):
        frame = self.points(observed(.20, z=-.09), observed(.55, z=.065))
        self.assertEqual(len(frame.removed), 0)
        self.assertEqual(len(frame.marking), 1)
        np.testing.assert_allclose(frame.clearing, frame.marking)
        self.assertTrue(np.isnan(frame.scan).all())

    def test_same_azimuth_only_first_finite_return_clears(self):
        p = self.points(observed(.21), observed(.55, z=.20), observed(.42, y=.11))
        self.assertEqual(len(p.marking), 3)
        self.assertEqual(len(p.clearing), 2)
        self.assertAlmostEqual(p.clearing[0, 0], .21)
        np.testing.assert_allclose(sorted(p.scan[np.isfinite(p.scan)]),
                                   sorted([.27, math.hypot(.48, .11)]))

    def test_unknown_tag_finite_near_return_cannot_clear_behind_it(self):
        p = self.points(observed(.22, tag=0x20), observed(.50), observed(0., z=0.), observed(float('nan')))
        self.assertEqual(len(p.raw), 2)
        self.assertEqual(len(p.marking), 1)
        self.assertEqual(len(p.clearing), 0)
        self.assertTrue(np.isnan(p.scan).all())

    def test_crop_boxes_are_bounded_in_three_dimensions(self):
        p = self.points(observed(.03, z=-.035), observed(.03, z=.035), observed(.08, z=.18),
                        observed(.08, z=.47), observed(.18, z=.05))
        # Chassis z=.08 and arm z=.295 are cropped. Exterior x=.24 and the
        # lower z=.15 point above the provisional chassis box survive.
        self.assertEqual(len(p.removed), 2)
        self.assertEqual(len(p.marking), 2)
        np.testing.assert_allclose(p.marking[:, 0], [.03, .18])

    def test_translation_keeps_both_physical_ray_origins(self):
        p = self.points(observed(.30), observed(.42, y=.12, offset=100_000_000),
                        last=pose(.080, 0., .115), duration=100_000_000)
        np.testing.assert_allclose(p.marking[0], [.28, 0., .065], atol=1e-10)
        np.testing.assert_allclose(p.clearing, [[.28, 0., .065], [.42, .12, .065]], atol=1e-10)
        np.testing.assert_allclose(p.clearing_origins, [[-.02, 0., 0.], [0., 0., 0.]], atol=1e-10)
        self.assertEqual(np.isfinite(p.scan).sum(), 2)

    def test_translation_preserves_self_occlusion_along_the_acquired_ray(self):
        frame = self.points(observed(.03, .04, -.003), observed(.30, .40, -.03),
                            observed(-.6, .03, .10, offset=100_000_000),
                            last=pose(.080, 0., .115), duration=100_000_000)
        np.testing.assert_allclose(frame.removed, [[.01, .04, -.003]])
        np.testing.assert_allclose(frame.marking, [[.28, .40, -.03], [-.6, .03, .10]])
        np.testing.assert_allclose(frame.clearing, [[-.6, .03, .10]])

    def test_rotation_aligns_endpoints_and_origins_in_one_stamped_frame(self):
        p = self.points(observed(.30), observed(.42, offset=100_000_000),
                        last=pose(0., .06, .115, math.pi / 2), duration=100_000_000)
        np.testing.assert_allclose(p.clearing, [[-.06, -.36, .065], [.42, 0., .065]], atol=1e-10)
        np.testing.assert_allclose(p.clearing_origins, [[-.06, -.06, 0.], [0., 0., 0.]], atol=1e-10)
        np.testing.assert_allclose(p.clearing - p.clearing_origins,
                                   [[0., -.30, .065], [.42, 0., .065]], atol=1e-10)

    def test_stock_livox_message_round_trips_through_packed_subscriber(self):
        from livox_ros_driver2.msg import CustomMsg, CustomPoint

        message = CustomMsg(
            header=Header(seq=42, stamp=rospy.Time(123, 4), frame_id='laser_link'),
            timebase=123000000004, point_num=2, lidar_id=7,
            points=[CustomPoint(0, .25, -.5, .125, 10, 0x10, 2),
                    CustomPoint(99_000_001, -1.5, .25, -.125, 20, 0x20, 1)])
        stream = io.BytesIO()
        message.serialize(stream)
        packet_type = self.node.packed_message_type(CustomMsg)
        packet = packet_type().deserialize(stream.getvalue())
        self.assertEqual(packet_type._md5sum, CustomMsg._md5sum)
        self.assertEqual((packet.header, packet.timebase, packet.point_num, packet.lidar_id),
                         (message.header, message.timebase, message.point_num, message.lidar_id))
        np.testing.assert_array_equal(packet.records, [[.25, -.5, .125, 0, 0x10, 2],
                                                        [-1.5, .25, -.125, 99_000_001, 0x20, 1]])
        with self.assertRaises(self.node.genpy.DeserializationError):
            packet_type().deserialize(stream.getvalue()[:-1])

    def test_frame_end_stamps_physical_clouds_and_compatibility_scans(self):
        start = rospy.Time(123, 400_000_000)
        end = start + rospy.Duration(0, 98_000_000)
        packet = SimpleNamespace(
            header=Header(stamp=start, frame_id='laser_link'),
            records=np.array([observed(.25), observed(-.40, offset=98_000_000)]))

        def lookup(target, source, stamp):
            self.assertEqual(source, 'laser_link')
            self.assertIn(stamp, (start, end))
            xyz, q = self.mount if target == 'base_link' else self.origin
            t = TransformStamped()
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            return t

        stamp, data = self.project.packet(packet, lookup)
        self.assertEqual(stamp, end)
        cloud = self.node.make_cloud(stamp, data.marking)
        clearing = self.node.make_clearing_cloud(stamp, data)
        scan = self.project.make_scan(stamp, data.scan, .098)
        front = self.project.make_scan(stamp, data.scan, .098, front=True)
        self.assertEqual((cloud.header.frame_id, cloud.header.stamp), ('laser_link', end))
        self.assertEqual((scan.header.frame_id, scan.header.stamp), ('base_link', end))
        self.assertEqual((front.header.frame_id, front.header.stamp), ('base_link', end))
        self.assertEqual(np.isfinite(scan.ranges).sum(), 2)
        self.assertEqual(np.isfinite(front.ranges).sum(), 1)
        self.assertEqual(len(list(point_cloud2.read_points(cloud))), 2)
        self.assertEqual(clearing.header, cloud.header)
        self.assertEqual(clearing.point_step, 24)
        self.assertEqual([field.name for field in clearing.fields],
                         ['x', 'y', 'z', 'origin_x', 'origin_y', 'origin_z'])
        np.testing.assert_allclose(list(point_cloud2.read_points(clearing)),
                                   np.column_stack((data.clearing, np.zeros_like(data.clearing))))

    def test_voxel_indices_use_floor_in_base_frame_and_visualize_same_cell(self):
        from visualization_msgs.msg import Marker

        config = dict(voxel_mask=dict(resolution=.02, cells=[[-3, 3, 8]]))
        p = self.node.UnifiedProjector(self.scan, config, 4)
        points = np.asarray([observed(-.101, y=.070, z=.055), observed(-.099, y=.070, z=.055)])
        frame = p.project(points, self.mount, self.origin, self.origin, 0)
        self.assertEqual(len(frame.removed), 1)
        self.assertEqual(len(frame.marking), 1)
        np.testing.assert_allclose(frame.removed[0], [-.101, .070, .055])
        marker = p.markers(rospy.Time(123)).markers[0]
        self.assertEqual(marker.type, Marker.CUBE_LIST)
        self.assertEqual(marker.header.frame_id, 'base_link')
        self.assertEqual(marker.scale.x, .02)
        xyz = marker.points[0]
        np.testing.assert_allclose([xyz.x, xyz.y, xyz.z], [-.05, .07, .17])

    def test_crop_box_max_is_open_at_the_next_cell_boundary(self):
        config = dict(crop_boxes=[dict(name='calibrated', min=[-.01, .06, .10], max=[0., .08, .20])])
        p = self.node.UnifiedProjector(self.scan, config, 4)
        points = np.asarray([observed(-.061, y=.070), observed(-.06, y=.070)])
        frame = p.project(points, self.mount, self.origin, self.origin, 0)
        self.assertEqual(len(frame.removed), 1)
        np.testing.assert_allclose(frame.marking[0], [-.06, .070, .065])

    def test_field_boxes_mask_the_measured_left_returns_and_preserve_near_obstacles(self):
        profile = yaml.safe_load((CONFIG / 'self-body.yaml').read_text())
        p = self.node.UnifiedProjector(self.scan, profile, 4)
        self.assertEqual(len(p.boxes), 3)
        self.assertFalse(p.voxels)
        # XYZ probes use laser_link so that the production +0.060 m / +0.115 m
        # mount translates this incident into the recorded patch in base_link.
        near = observed(-.063, y=.139, z=.055)
        lower_echo = observed(-.012, y=.136, z=-.001)
        same_ray = observed(-.126, y=.278, z=.110)
        outside = [observed(-.06, y=.160, z=.055), observed(-.23, z=.055),
                   observed(.058, z=.055)]
        frame = p.project(np.asarray([near, lower_echo, same_ray, *outside]),
                          self.mount, self.origin, self.origin, 0)
        np.testing.assert_allclose(frame.removed, [near[:3], lower_echo[:3]])
        np.testing.assert_allclose(frame.marking, [same_ray[:3], *(pt[:3] for pt in outside)])
        self.assertFalse(np.any(np.isclose(frame.clearing, same_ray[:3]).all(axis=1)))

    def test_debug_disabled_keeps_marking_clearing_and_scan(self):
        records = np.asarray([observed(.03, z=-.035), observed(.50), observed(.45, y=.12)])
        debug = self.project.project(records, self.mount, self.origin, self.origin, 0)
        regular = self.project.project(records, self.mount, self.origin, self.origin, 0, diagnostic=False)
        self.assertIsNone(regular.raw)
        self.assertIsNone(regular.removed)
        for key in ('marking', 'clearing', 'scan'):
            np.testing.assert_array_equal(getattr(regular, key), getattr(debug, key))

    def test_xyz32_matches_stock_pointcloud_wire_layout(self):
        stamp = rospy.Time(123)
        for pts in (np.asarray([[.123456789, -.08, 3.5], [3.0, 2.4, -.11]]), np.empty((0, 3))):
            with self.subTest(pts=pts.tolist()):
                old = point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id='laser_link'), pts)
                new = self.node.make_cloud(stamp, pts)
                for field in ('header', 'height', 'width', 'fields', 'is_bigendian', 'point_step',
                              'row_step', 'is_dense', 'data'):
                    self.assertEqual(getattr(new, field), getattr(old, field), field)

    def test_vector_voxel_matching_agrees_with_floor_tuple_reference(self):
        cells = [[-4, -2, 7], [-2, 0, 8], [0, 3, 9], [5, -1, 7]]
        p = self.node.UnifiedProjector(self.scan, dict(voxel_mask=dict(resolution=.02, cells=cells)), 4)
        rng = np.random.default_rng(105)
        positions = rng.uniform([-.14,-.12,.12], [.18,.12,.22], (1000,3))
        positions = np.vstack((positions, (np.asarray(cells)+.5)*.02))
        old = [tuple(i) in p.voxels for i in np.floor(positions/.02).astype(int)]
        np.testing.assert_array_equal(p.mask_voxels(positions), old)

    def test_invalid_crop_box_cannot_start(self):
        self.cfg['crop_boxes'][0]['max'][2] = -1
        with self.assertRaisesRegex(ValueError, 'crop box'):
            self.node.UnifiedProjector(self.scan, self.cfg, 4)


if __name__ == '__main__':
    unittest.main()
