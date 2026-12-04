"""Exercise fixed-map alignment and GNSS heading independently of ROS transport."""

import math
import unittest

from test_geographic_session import ORIGIN, SECOND, observation, track
from slicer_localization.alignment import PlanarPose
from slicer_localization.geographic_session import GeographicSession
from slicer_localization.geographic_transform import EnuFrame, GeoPoint, rotate_xy, wrap_yaw
from slicer_localization.heading import HeadingObservation, antenna_heading_to_enu


class DualAntennaAlignmentTest(unittest.TestCase):
    def test_mount_directions_and_north_wrap(self):
        for mounting, raw in ((0, 90), (90, 0), (180, 270), (-90, 180)):
            with self.subTest(mounting=mounting):
                self.assertAlmostEqual(antenna_heading_to_enu(raw, mounting), 0.0)
        before = antenna_heading_to_enu(359.9, 0)
        after = antenna_heading_to_enu(0.1, 0)
        self.assertAlmostEqual(wrap_yaw(after - before), math.radians(-0.2))

    def setUp(self):
        self.lever = (0.28, -0.12)
        self.session = GeographicSession(self.lever, ORIGIN)
        self.stamp = SECOND

    def put_pose(self, stamp, xy=(4.0, -3.0), yaw=0.3):
        pose = PlanarPose(stamp, *xy, yaw)
        self.session.add_map_pose(pose)
        self.session.add_lio_pose(PlanarPose(stamp, 0.0, 0.0, yaw))

    def put_heading(self, stamp, yaw, receiver="rx-1"):
        self.session.add_heading(HeadingObservation(stamp, receiver, yaw, 0.0025))

    def sample_at_stop(self, yaw=1.0):
        self.put_pose(self.stamp)
        self.put_pose(self.stamp + SECOND // 10)
        self.put_heading(self.stamp, yaw)
        self.session.observe(observation(self.stamp), self.stamp + SECOND // 10)
        return self.stamp + SECOND // 10

    def test_stationary_alignment_uses_measured_stop_and_main_antenna_lever(self):
        now = self.sample_at_stop()
        self.assertTrue(self.session.stationary_candidate_ready(now))
        self.assertFalse(self.session.commit_stationary(False, now, self.stamp))
        self.assertFalse(self.session.commit_stationary(True, now, self.stamp + 1))
        self.assertTrue(self.session.commit_stationary(True, now, self.stamp))
        self.assertEqual(self.session.version, 1)
        self.assertAlmostEqual(self.session.transform.yaw, 0.3 - 1.0)
        antenna_map = self.session.transform.project_xy((0, 0))
        expected_lever = rotate_xy(self.lever, 0.3)
        self.assertAlmostEqual(antenna_map[0] - expected_lever[0], 4.0)
        self.assertAlmostEqual(antenna_map[1] - expected_lever[1], -3.0)
        self.assertFalse(self.session.commit_stationary(True, now, self.stamp))

    def test_stationary_alignment_pairs_fix_with_its_heading_at_mixed_rates(self):
        self.sample_at_stop()
        for index in range(1, 8):
            stamp = self.stamp + index * SECOND // 10
            self.put_pose(stamp)
            if index % 2 == 0:
                self.put_heading(stamp, 1.0)
        now = self.stamp + 7 * SECOND // 10
        self.assertTrue(self.session.stationary_candidate_ready(now))
        self.assertTrue(self.session.commit_stationary(True, now, self.stamp))
        self.assertAlmostEqual(self.session.transform.yaw, 0.3 - 1.0)

    def test_stationary_alignment_uses_latest_bracketed_fix_while_new_fix_is_pending(self):
        self.sample_at_stop()
        new_stamp = self.stamp + SECOND // 10 + 1
        now = new_stamp + 30
        self.session.observe(observation(new_stamp), now)
        self.assertTrue(self.session.stationary_candidate_ready(now))
        self.assertTrue(self.session.commit_stationary(True, now, self.stamp))

    def test_stationary_alignment_requires_matching_fresh_heading(self):
        now = self.sample_at_stop()
        self.put_heading(self.stamp + 1, None)
        self.assertFalse(self.session.stationary_candidate_ready(now))
        self.put_heading(self.stamp + 2, 1.0, receiver="different")
        self.assertFalse(self.session.stationary_candidate_ready(now))

    def test_in_motion_correction_loss_and_recovery_preserve_projected_target(self):
        now = self.sample_at_stop()
        self.assertTrue(self.session.commit_stationary(True, now, self.stamp))
        fixed_transform = self.session.transform
        goal = GeoPoint(0.00001, 0.00002)
        projected = self.session.project(goal.latitude, goal.longitude)
        self.assertIsNotNone(self.session.heading_for_fusion(now))
        self.session.heading_active = True

        moving_stamp = self.stamp + SECOND // 4
        self.put_heading(moving_stamp, 1.9)
        self.put_pose(moving_stamp, (4.25, -3.0), 0.4)
        self.put_pose(moving_stamp + 1, (4.25, -3.0), 0.4)
        corrected = self.session.heading_for_fusion(moving_stamp + 30)
        self.assertAlmostEqual(corrected.yaw_map_rad, 1.2)
        incoming_enu = (0.25, 0.0)
        incoming_fix = EnuFrame(ORIGIN).unproject_xy(*incoming_enu)
        incoming_fix = GeoPoint(incoming_fix.latitude, incoming_fix.longitude, ORIGIN.altitude_ellipsoid_m)
        samples = self.session.observe(observation(moving_stamp, incoming_fix), moving_stamp + 30)
        self.assertEqual(len(samples), 1)
        expected = fixed_transform.base_xy(incoming_enu, corrected.yaw_map_rad, self.lever)
        self.assertAlmostEqual(samples[0].x, expected[0], places=5)
        self.assertAlmostEqual(samples[0].y, expected[1], places=5)

        # The global EKF may apply a correction larger than the old reset check.
        lost_stamp = moving_stamp + SECOND // 10
        self.session.add_map_pose(PlanarPose(lost_stamp, 4.25, -3.0, 1.2))
        self.session.add_lio_pose(PlanarPose(lost_stamp, 0.0, 0.0, 0.4))
        self.put_heading(lost_stamp, None)
        self.assertIsNone(self.session.heading_for_fusion(lost_stamp + 30))
        samples = self.session.observe(observation(lost_stamp, incoming_fix), lost_stamp + 30)
        self.assertAlmostEqual(samples[0].x, expected[0], places=5)
        self.assertAlmostEqual(samples[0].y, expected[1], places=5)
        self.assertAlmostEqual(self.session.heading_enu(lost_stamp + 30)[0], 1.9)

        recovered_stamp = lost_stamp + SECOND // 5
        self.session.add_map_pose(PlanarPose(recovered_stamp, 4.25, -3.0, 1.2))
        self.session.add_lio_pose(PlanarPose(recovered_stamp, 0.0, 0.0, 0.4))
        self.put_heading(recovered_stamp, 1.91)
        self.assertAlmostEqual(self.session.heading_for_fusion(recovered_stamp + 30).yaw_map_rad, 1.21)
        self.assertIsNone(self.session.heading_for_fusion(recovered_stamp + SECOND))
        self.assertIs(self.session.transform, fixed_transform)
        self.assertEqual(self.session.project(goal.latitude, goal.longitude), projected)

    def test_trajectory_alignment_can_accept_heading_later(self):
        self.session = GeographicSession((0.065, 0.0), ORIGIN)
        self.session.begin_preparation()
        for pair in track():
            pose = pair.map_pose
            self.session.add_map_pose(pose)
            self.session.add_lio_pose(pose)
            point = self.session.frame.unproject_xy(*pair.antenna_en)
            point = GeoPoint(point.latitude, point.longitude, ORIGIN.altitude_ellipsoid_m)
            now = pose.stamp_ns + 30
            self.session.observe(observation(pose.stamp_ns, point), now)
        self.assertTrue(self.session.commit(True, now))
        self.assertIsNone(self.session.heading_for_fusion(now))
        self.put_heading(now + 1, 0.2)
        self.assertIsNotNone(self.session.heading_for_fusion(now + 2))
        self.assertEqual(self.session.version, 1)


if __name__ == "__main__":
    unittest.main()
