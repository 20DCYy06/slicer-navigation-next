import math
import unittest

from slicer_base.motion_guard import MotionLimits
from slicer_navigation.direct_motion import NavigateDirect


LIMITS = MotionLimits(dict(max_linear_mps=.5, max_angular_rps=.45, linear_acceleration_mps2=.45,
                           angular_acceleration_rps2=1., linear_braking_mps2=.45,
                           footprint=((-1, -1), (1, -1), (1, 1), (-1, 1))))


class NavigateDirectTest(unittest.TestCase):
    def test_turns_to_the_target_before_advancing_and_corrects_drift(self):
        direct = NavigateDirect(1., 0., LIMITS)
        direct.observe((0., 0., math.pi / 2))
        self.assertEqual(direct.command()[0], 0.)
        self.assertLess(direct.command()[1], 0.)
        self.assertTrue(direct.aligning)
        direct.observe((0., 0., .02))
        self.assertGreater(direct.command()[0], 0.)
        self.assertFalse(direct.aligning)
        direct.observe((.5, .1, 0.))
        linear, angular = direct.command()
        self.assertGreater(linear, 0.)
        self.assertLess(angular, 0.)

    def test_arrival_uses_fixed_map_position_and_ignores_final_heading(self):
        direct = NavigateDirect(10., 20., LIMITS)
        self.assertTrue(math.isnan(direct.remaining))
        direct.observe((8., 20., 0.))
        self.assertAlmostEqual(direct.remaining, 2.)
        direct.observe((9., 20., .1))
        self.assertAlmostEqual(direct.remaining, 1.)
        direct.observe((10., 20.05, math.pi))
        self.assertAlmostEqual(direct.remaining, .05)
        self.assertTrue(direct.arrived())
        self.assertEqual(direct.command(), (0., 0.))

    def test_speed_is_capped_and_decreases_near_target(self):
        direct = NavigateDirect(2., 0., LIMITS, max_speed_mps=1.)
        direct.observe((0., 0., 0.))
        self.assertAlmostEqual(direct.command()[0], .5)
        direct.observe((1.85, 0., 0.))
        self.assertGreater(direct.command()[0], 0.)
        self.assertLess(direct.command()[0], .5)

    def test_drive_keeps_a_margin_inside_the_final_tolerance(self):
        direct = NavigateDirect(1., 0., LIMITS)
        direct.observe((.91, 0., 0.))
        self.assertTrue(direct.arrived())
        self.assertGreater(direct.command()[0], 0.)
        direct.observe((.93, 0., 0.))
        self.assertEqual(direct.command(), (0., 0.))


if __name__ == "__main__":
    unittest.main()
