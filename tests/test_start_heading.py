import math
import unittest
from types import SimpleNamespace

from slicer_navigation.relative_motion import OpenLoopTurn, initial_path_yaw


class NavigationStartHeadingTest(unittest.TestCase):
    def test_initial_tangent_uses_the_first_nontrivial_part_of_the_path(self):
        path = [(0., 0.), (0., 0.), (.01, 0.), (.25, 0.), (.25, 2.)]
        self.assertAlmostEqual(initial_path_yaw(path), 0.)
        self.assertAlmostEqual(initial_path_yaw([(0., 0.), (0., -.08)]), -math.pi / 2)
        self.assertIsNone(initial_path_yaw([(0., 0.), (0., 0.)]))
        self.assertIsNone(initial_path_yaw([(0., 0.), (0., math.nan)]))

    def test_fixed_rate_turn_accumulates_yaw_across_pi(self):
        limits = SimpleNamespace(max_linear_mps=.55, max_angular_rps=1.)
        turn = OpenLoopTurn(1., (0., 0., math.radians(178)), math.radians(12), limits,
                            rate=.30, tolerance=math.radians(6))
        self.assertEqual(turn.command(), .30)
        turn.observe(1.3, (0., 0., math.radians(-177)))
        self.assertEqual(turn.command(), .30)
        turn.observe(1.6, (0., 0., math.radians(-172)))
        self.assertEqual(turn.command(), 0.)
        self.assertTrue(turn.aligned())

    def test_overshoot_stops_without_reversing(self):
        limits = SimpleNamespace(max_linear_mps=.55, max_angular_rps=1.)
        turn = OpenLoopTurn(1., (0., 0., 0.), -.30, limits, rate=.30, tolerance=.08)
        self.assertEqual(turn.command(), -.30)
        turn.observe(1.25, (0., 0., -.24))
        self.assertEqual(turn.command(), -.30)
        turn.observe(1.55, (0., 0., -.40))
        self.assertEqual(turn.command(), 0.)
        self.assertFalse(turn.aligned())
