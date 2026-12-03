import math
import unittest

import rospy

from slicer_base.motion_guard import MotionLimits
from slicer_navigation.rtk_return import AlignmentReturn, OdomTrace, return_min_clearance_m


FOOTPRINT = ((-.145, -.14), (.2, -.14), (.2, .14), (-.145, .14))
LIMITS = MotionLimits(dict(max_linear_mps=.8, max_angular_rps=.45, linear_acceleration_mps2=.45,
                           angular_acceleration_rps2=1., linear_braking_mps2=.45, footprint=FOOTPRINT))


def occupancy(cell=lambda _x, _y: 0):
    size, origin, resolution = 100, -2.5, .05
    return dict(origin=(origin, origin, 0.), resolution=resolution, width=size, height=size,
                data=[cell(origin + (x + .5) * resolution, origin + (y + .5) * resolution)
                      for y in range(size) for x in range(size)])


class CalibrationReturnTest(unittest.TestCase):
    def route(self, y=lambda _x: 0., initial_yaw=0., motion=None):
        trace = OdomTrace(rospy.Time.from_sec(1.0), (0.0, y(0.0), initial_yaw))
        for sample in range(1, 16):
            x = sample * .1
            trace.record(rospy.Time.from_sec(1 + sample * .2), (x, y(x), 0.))
        return AlignmentReturn(trace, return_min_clearance_m(motion or {}))

    def test_straight_return_is_reverse_and_brakes_before_start(self):
        route, grid = self.route(), occupancy()
        self.assertEqual(route.command((1.5, 0., 0.), 0., grid, LIMITS, .5), (-.5, 0.))
        for sample in range(14, 2, -1):
            route.command((sample * .1, 0., 0.), .3, grid, LIMITS, .5)
        linear, angular = route.command((.10, 0., 0.), .1, grid, LIMITS, .5)
        self.assertLess(-.19, linear)
        self.assertLess(linear, 0.)
        self.assertEqual(angular, 0.)
        self.assertTrue(route.arrived((.03, 0., 0.)))

    def test_reversing_steers_toward_the_recorded_curve(self):
        route = self.route(y=lambda x: x * x / 6.)
        linear, angular = route.command((1.5, .375, math.atan(.5)), 0., occupancy(), LIMITS, .5)
        self.assertLess(linear, 0.)
        self.assertLess(angular, 0.)

    def test_return_drives_inside_the_final_stop_tolerance(self):
        route, grid = self.route(), occupancy()
        for sample in range(15, 0, -1):
            route.command((sample * .1, 0., 0.), 0., grid, LIMITS, .5)
        pose = (.075, 0., 0.)
        self.assertTrue(route.arrived(pose))
        self.assertLess(route.command(pose, 0., grid, LIMITS, .5)[0], 0.)
        self.assertEqual(route.command((.06, 0., 0.), 0., grid, LIMITS, .5), (0., 0.))

    def test_stopped_pose_retraction_does_not_create_a_reversed_tail(self):
        trace = OdomTrace(rospy.Time.from_sec(1.), (0., 0., 0.))
        for sample in range(1, 16):
            trace.record(rospy.Time.from_sec(1. + sample * .2), (sample * .1, 0., 0.))
        stop = (1.49, 0., 0.)
        trace.record(rospy.Time.from_sec(4.1), stop)
        route = AlignmentReturn(trace)
        self.assertEqual(route.points[0], stop[:2])
        target = route.target((1.32, 0., 0.))
        self.assertAlmostEqual(target[0], .97)
        self.assertEqual(target[1], 0.)

    def test_rear_obstacle_or_unobserved_space_blocks_a_reverse_command(self):
        for state in (100, -1):
            with self.subTest(state=state), self.assertRaisesRegex(ValueError, "local costmap blocks"):
                blocked = occupancy(lambda x, y: state if 1.07 < x < 1.20 and abs(y) < .15 else 0)
                self.route().command((1.5, 0., 0.), 0., blocked, LIMITS, .5)

    def test_reverse_clearance_reads_new_config_and_legacy_override(self):
        self.assertEqual(return_min_clearance_m({}), .40)
        self.assertEqual(return_min_clearance_m({"guard_hard_stop_m": .15}), .15)
        self.assertEqual(return_min_clearance_m({"rtk_return": {"min_clearance_m": .15}}), .15)
        self.assertEqual(return_min_clearance_m({
            "guard_hard_stop_m": .40, "rtk_return": {"min_clearance_m": .15}}), .15)
        for invalid in (0., -.15, float("nan"), float("inf")):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "min_clearance_m"):
                return_min_clearance_m({"rtk_return": {"min_clearance_m": invalid}})

    def test_return_sweep_uses_configured_clearance_and_physical_braking(self):
        pose = (1.5, 0., 0.)
        blocked = occupancy(lambda x, y: 100 if 1.07 < x < 1.18 and abs(y) < .15 else 0.)
        with self.assertRaisesRegex(ValueError, "local costmap blocks"):
            self.route().command(pose, 0., blocked, LIMITS, .05)
        for motion in ({"rtk_return": {"min_clearance_m": .15}}, {"guard_hard_stop_m": .15}):
            with self.subTest(motion=motion):
                self.assertEqual(self.route(motion=motion).command(pose, 0., blocked, LIMITS, .05), (-.05, 0.))
                with self.assertRaisesRegex(ValueError, "local costmap blocks"):
                    self.route(motion=motion).command(pose, .45, blocked, LIMITS, .05)

    def test_outside_recorded_track_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "recorded preparation path"):
            self.route().command((1.50, .4, 0.), 0., occupancy(), LIMITS, .5)

    def test_unobserved_trace_gap_cannot_be_replayed(self):
        trace = OdomTrace(rospy.Time.from_sec(1.0), (0.0, 0.0, 0.0))
        with self.assertRaisesRegex(ValueError, "gap"):
            trace.record(rospy.Time.from_sec(1.7), (.3, 0.0, 0.0))

    def test_initial_heading_is_restored_only_after_linear_stop(self):
        route = self.route(initial_yaw=.7)
        self.assertFalse(route.arrived((.04, 0., 0.)))
        grid = occupancy()
        self.assertEqual(route.command((.04, 0., 0.), .1, grid, LIMITS, .5), (0., 0.))
        linear, angular = route.command((.04, 0., 0.), 0., grid, LIMITS, .5)
        self.assertEqual(linear, 0.)
        self.assertGreater(angular, 0.)
        self.assertTrue(route.arrived((.04, 0., .65)))


if __name__ == "__main__":
    unittest.main()
