"""UM982 phase-center offsets and fixed map inference through chassis tilt."""

import math
import unittest

from test_geographic_session import ORIGIN, SECOND, observation
from slicer_localization.alignment import PlanarPose
from slicer_localization.antenna_geometry import AntennaMount, Tilt, level_vector
from slicer_localization.geographic_session import GeographicSession
from slicer_localization.geographic_transform import GeoPoint, rotate_xy
from slicer_localization.heading import HeadingObservation, antenna_heading_to_enu


class AntennaGeometryTest(unittest.TestCase):
    def test_lateral_mount_distinguishes_master_and_slave(self):
        mount = AntennaMount((.06, 0., .115), .25, -90)
        for actual, expected in zip(mount.phase_centers(.40), ((.06, .20, .365), (.06, -.20, .365))):
            for value, target in zip(actual, expected):
                self.assertAlmostEqual(value, target)

    def test_no_false_translation_while_turning_with_pitch_and_roll(self):
        mount = AntennaMount((.06, 0., .115), .25, -90)
        master, slave = mount.phase_centers(.40)
        baseline = tuple(b - a for a, b in zip(master, slave))
        session = GeographicSession(None, ORIGIN, antenna_mount=mount)

        for index, (yaw, roll, pitch) in enumerate(((0., .12, -.23), (.69, -.20, .18), (1.14, .23, .33))):
            stamp = SECOND + index * SECOND // 5
            # Independent physical ENU model, including roll/pitch and ANT1 height.
            lever = level_vector(master, roll, pitch)
            east, north = rotate_xy(lever[:2], yaw)
            point = session.frame.horizontal_geodetic((east, north, lever[2]))
            fix = GeoPoint(point.latitude, point.longitude, ORIGIN.altitude_ellipsoid_m + lever[2])
            flat_baseline = level_vector(baseline, roll, pitch)
            antenna_yaw = yaw + math.atan2(flat_baseline[1], flat_baseline[0])
            raw = (90. - math.degrees(antenna_yaw)) % 360.
            flat_yaw = antenna_heading_to_enu(raw, -90.)
            session.add_lio_pose(PlanarPose(stamp, 0., 0., yaw))
            session.add_map_pose(PlanarPose(stamp, 0., 0., yaw))
            session.add_attitude(Tilt(stamp, roll, pitch))
            session.add_heading(HeadingObservation(stamp, 'rx-1', flat_yaw, .0001, .40))
            corrected = session.observe(observation(stamp, fix), stamp + 30)
            if index == 0:
                self.assertTrue(session.initialize(stamp + 30))
                self.assertEqual(session.version, 1)
                continue
            self.assertEqual(len(corrected), 1)
            self.assertAlmostEqual(corrected[0].x, 0.0, places=5)
            self.assertAlmostEqual(corrected[0].y, 0.0, places=5)
            self.assertAlmostEqual(session.heading_for_fusion(stamp + 30).yaw_map_rad, yaw, places=7)
            self.assertEqual(session.version, 1)


if __name__ == '__main__':
    unittest.main()
