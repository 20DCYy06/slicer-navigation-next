import math
import unittest
from types import SimpleNamespace

from slicer_navigation.relative_motion import OpenLoopTurn, initial_path_yaw


class NavigationStartHeadingTest(unittest.TestCase):
    limits = SimpleNamespace(max_linear_mps=.55, max_angular_rps=1., angular_acceleration_rps2=1.)

    def test_initial_tangent_uses_the_first_nontrivial_part_of_the_path(self):
        path = [(0., 0.), (0., 0.), (.01, 0.), (.25, 0.), (.25, 2.)]
        self.assertAlmostEqual(initial_path_yaw(path), 0.)
        self.assertAlmostEqual(initial_path_yaw([(0., 0.), (0., -.08)]), -math.pi / 2)
        self.assertIsNone(initial_path_yaw([(0., 0.), (0., 0.)]))
        self.assertIsNone(initial_path_yaw([(0., 0.), (0., math.nan)]))

    def test_fixed_rate_turn_accumulates_yaw_across_pi(self):
        turn = OpenLoopTurn(1., (0., 0., math.radians(178)), math.radians(12), self.limits,
                            rate=.30, tolerance=math.radians(6))
        self.assertEqual(turn.command(), .30)
        turn.observe(1.3, (0., 0., math.radians(-177)))
        self.assertEqual(turn.command(), .30)
        turn.observe(1.6, (0., 0., math.radians(-172)))
        self.assertEqual(turn.command(), 0.)
        self.assertTrue(turn.aligned())

    def test_overshoot_stops_without_reversing(self):
        turn = OpenLoopTurn(1., (0., 0., 0.), -.30, self.limits, rate=.30, tolerance=.08)
        self.assertEqual(turn.command(), -.30)
        turn.observe(1.25, (0., 0., -.10))
        self.assertEqual(turn.command(), -.30)
        turn.observe(1.55, (0., 0., -.40))
        self.assertEqual(turn.command(), 0.)
        self.assertFalse(turn.aligned())

    def test_fast_turn_starts_braking_from_the_measured_angular_speed(self):
        turn = OpenLoopTurn(1., (0., 0., 0.), .40, self.limits, rate=.60, tolerance=.10)
        self.assertEqual(turn.command(), .60)
        turn.observe(1.25, (0., 0., .15))
        self.assertEqual(turn.command(), .60)
        turn.observe(1.40, (0., 0., .24))
        self.assertEqual(turn.command(), 0.)
        self.assertFalse(turn.aligned())
        turn.observe(1.90, (0., 0., .41))
        self.assertTrue(turn.aligned())

    def test_age_advances_braking_but_never_confirms_an_unmeasured_turn(self):
        for direction in (1., -1.):
            turn = OpenLoopTurn(1., (0., 0., 0.), .36 * direction, self.limits,
                                rate=.60, tolerance=.10)
            turn.observe(1.2, (0., 0., .12 * direction))
            self.assertEqual(turn.command(), .6 * direction)
            self.assertEqual(turn.command(sample_age=.12), 0.)
            self.assertFalse(turn.aligned())
            self.assertAlmostEqual(turn.turned, .12 * direction)

    def test_short_correction_leaves_angle_to_brake(self):
        turn = OpenLoopTurn(1., (0., 0., 0.), -.20, self.limits,
                            rate=.60, tolerance=math.radians(10))
        self.assertAlmostEqual(turn.command(), -math.sqrt(.20))
