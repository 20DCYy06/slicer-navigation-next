import math
import unittest

from slicer_base.motion_guard import MotionLimits
from slicer_navigation.relative_motion import BaseGo, BaseTurn, MotionPathError


LIMITS = MotionLimits(dict(max_linear_mps=.50, max_angular_rps=1., linear_acceleration_mps2=.45,
                           angular_acceleration_rps2=1., linear_braking_mps2=.45,
                           footprint=((-1, -1), (1, -1), (1, 1), (-1, 1))))


class BaseGoTest(unittest.TestCase):
    def test_forward_and_reverse_use_signed_projection_and_speed(self):
        for sign in (1, -1):
            with self.subTest(sign=sign):
                go = BaseGo(1., (2., 3., math.pi / 2), sign * .3, .1, LIMITS)
                self.assertAlmostEqual(go.command()[0], sign * .1)
                go.observe(1.2, (2., 3. + sign * .01, math.pi / 2))
                self.assertAlmostEqual(go.progress, sign * .01)
                self.assertAlmostEqual(go.remaining, sign * .29)
                self.assertAlmostEqual(go.speed, sign * .05)

    def test_movement_while_waiting_for_authority_does_not_rebase(self):
        go = BaseGo(1., (2., 3., 0.), .3, .1, LIMITS)
        go.observe(1.2, (2.04, 3., 0.))
        self.assertAlmostEqual(go.remaining, .26)
        go.observe(1.4, (2.14, 3., 0.))
        go.observe(1.6, (2.25, 3., 0.))
        go.observe(1.8, (2.29, 3., 0.))
        self.assertTrue(go.arrived())
        self.assertEqual(go.command(), (0., 0.))

    def test_matching_projection_with_lateral_error_is_outside_path(self):
        go = BaseGo(1., (0., 0., 0.), .3, .3, LIMITS)
        go.observe(1.25, (.10, .02, 0.))
        go.observe(1.50, (.20, .04, 0.))
        go.observe(1.75, (.30, .07, 0.))
        self.assertAlmostEqual(go.remaining, 0.)
        self.assertFalse(go.arrived())
        with self.assertRaises(MotionPathError):
            go.command()

    def test_reverse_steering_counters_lateral_error_without_reversing_goal_sign(self):
        go = BaseGo(1., (0., 0., 0.), -.3, .3, LIMITS)
        go.observe(1.2, (-.05, .03, 0.))
        linear, angular = go.command()
        self.assertLess(linear, 0.)
        self.assertGreater(angular, 0.)

    def test_position_without_heading_match_does_not_count_as_arrival(self):
        go = BaseGo(1., (0., 0., 0.), .08, .1, LIMITS)
        go.observe(1.2, (.08, 0., .15))
        self.assertFalse(go.arrived())
        linear, angular = go.command()
        self.assertEqual(linear, 0.)
        self.assertLess(angular, 0.)


class BaseTurnTest(unittest.TestCase):
    def test_signed_multi_revolution_turn_unwraps_with_each_odom_frame(self):
        for angle, steps in ((360., 72), (-450., 90)):
            with self.subTest(angle=angle):
                initial_yaw = 3.12
                turn = BaseTurn(1., (0., 0., initial_yaw), angle, LIMITS)
                self.assertFalse(turn.arrived())
                for n in range(1, steps + 1):
                    yaw = math.remainder(initial_yaw - math.radians(angle * n / steps), math.tau)
                    turn.observe(1. + n * .2, (0., 0., yaw))
                    if n < steps:
                        self.assertFalse(turn.arrived())
                    if n == 1:
                        self.assertLess(angle * turn.command()[1], 0.)
                        self.assertAlmostEqual(turn.speed, math.copysign(25., angle))
                self.assertAlmostEqual(turn.progress, angle)
                self.assertTrue(turn.arrived())

    def test_wrong_direction_motion_reduces_clockwise_progress(self):
        turn = BaseTurn(1., (0., 0., 0.), 90., LIMITS)
        turn.observe(1.2, (0., 0., math.radians(-10.)))
        turn.observe(1.4, (0., 0., math.radians(-5.)))
        self.assertAlmostEqual(turn.progress, 5.)
        self.assertAlmostEqual(turn.remaining, 85.)
        self.assertAlmostEqual(turn.speed, -25.)

    def test_turn_acceleration_and_speed_respect_unified_caps(self):
        turn = BaseTurn(1., (0., 0., 0.), 90., LIMITS, max_speed_rps=3., acceleration_rps2=4.)
        turn.observe(1.2, (0., 0., 0.))
        self.assertLessEqual(abs(turn.command()[1]), .20 + 1e-9)
        for n in range(2, 12):
            turn.observe(1. + n * .2, (0., 0., 0.))
            self.assertLessEqual(abs(turn.command()[1]), 1.)

    def test_unusable_odom_invalidates_progress_and_stays_invalid(self):
        for stamp, pose in ((.99, (0., 0., 0.)), (1.6, (0., 0., 0.)),
                            (1.1, (.4, 0., 0.)), (1.1, (0., 0., 2.)),
                            (1., (0., 0., .2))):
            with self.subTest(stamp=stamp, pose=pose):
                turn = BaseTurn(1., (0., 0., 0.), 90., LIMITS)
                with self.assertRaises(ValueError):
                    turn.observe(stamp, pose)
                self.assertTrue(math.isnan(turn.progress))
                self.assertFalse(turn.arrived())
                with self.assertRaises(ValueError):
                    turn.observe(1.2, (0., 0., 0.))


if __name__ == "__main__":
    unittest.main()
