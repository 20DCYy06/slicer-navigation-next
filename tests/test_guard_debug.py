import math
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/slicer_base/src"))

from slicer_base import motion_guard


class GuardDebugTest(unittest.TestCase):
    def setUp(self):
        self.limits = motion_guard.MotionLimits(dict(
            max_linear_mps=.8, max_angular_rps=.45, linear_acceleration_mps2=.45,
            angular_acceleration_rps2=1., linear_braking_mps2=.45,
            footprint=[[-.16, -.16], [.12, -.16], [.12, .16], [-.16, .16]],
        ))

    @staticmethod
    def grid(x=.20, y=0., value=100, width=100):
        grid = dict(origin=(-1., -1., 0.), width=width, height=100, resolution=.02,
                    data=[0] * (width * 100))
        if value:
            col, row = round((1 + x) / .02), round((1 + y) / .02)
            grid["data"][row * width + col] = value
        return grid

    def check(self, grid, requested=(.15, 0.), previous=(0., 0.), observed=(0., 0., 0.)):
        guard = motion_guard.MotionGuard(self.limits)
        trace = motion_guard.GuardTrace()
        args = requested, previous, .05, (0., 0., 0.), observed, grid, 1
        expected = motion_guard.MotionGuard(self.limits).command(*args)
        self.assertEqual(guard.command(*args, trace=trace), expected)
        return trace, expected

    def test_executable_collision_distinguishes_grid_causes(self):
        for cause, report, grid in (("occupied", "CLOSE_OBSTACLE", self.grid()),
                                    ("unknown", "UNKNOWN", self.grid(value=-1)),
                                    ("out_of_bounds", "OUT_OF_BOUNDS", self.grid(value=0, width=60))):
            with self.subTest(cause=cause):
                trace, (output, reason) = self.check(grid, requested=(.45, 0.), previous=(.45, 0.))
                self.assertEqual(output, (0., 0.))
                self.assertTrue(reason.startswith("HARD_STOP "))
                self.assertIn(f"{report} output", reason)
                self.assertEqual(trace.trigger, "output")
                sweep = trace.checks["output"]
                self.assertEqual(sweep.cause, cause)
                self.assertEqual(sweep.motion_type, "straight")
                self.assertAlmostEqual(sweep.distance_m, .08, delta=.001)
                self.assertAlmostEqual(sweep.braking_distance_m, .36)

    def test_turn_clearance_reports_zero_translation_and_sampled_heading(self):
        trace, (output, _) = self.check(self.grid(x=.08, y=.18), requested=(0., .4), previous=(0., .4))
        self.assertEqual(output, (0., 0.))
        sweep = trace.checks["output"]
        self.assertEqual(sweep.motion_type, "rotation")
        self.assertEqual(sweep.distance_m, 0.)
        self.assertAlmostEqual(sweep.stop_time_s, .7)
        self.assertGreater(sweep.pose_at(sweep.end)[2], 0.)

    def test_clear_arc_reports_checked_extent_and_unchanged_motion(self):
        trace, (output, reason) = self.check(self.grid(value=0), requested=(.15, .4))
        sweep = trace.checks["output"]
        self.assertEqual(sweep.motion_type, "arc")
        self.assertEqual(trace.trigger, "")
        self.assertTrue(math.isinf(sweep.distance_m))
        self.assertGreater(sweep.pose_at(sweep.end)[1], 0.)
        self.assertEqual(reason, "")
        self.assertAlmostEqual(output[0], .0225)
