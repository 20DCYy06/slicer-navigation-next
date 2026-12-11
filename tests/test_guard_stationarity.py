from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/slicer_base/src"))
from slicer_base.stationary_motion import StationaryMotion


class GuardStationarityTest(unittest.TestCase):
    raw = (-.019, .023, -.001)

    def setUp(self):
        self.state = StationaryMotion(.01, .05, 1., .5)

    def update(self, t, xy=0., yaw=0., stopped=True):
        self.state.feedback(t, t, stopped)
        self.state.output(t, t, True)
        self.state.observe(t, "map", (0., xy, yaw))
        return self.state.estimate(self.raw, t, t)

    def test_confirmed_rest_requires_fresh_issued_command_and_mcu_window(self):
        self.state.observe(10., "map", (0., 0., 0.))
        self.state.feedback(10., 10., True)
        self.assertEqual(self.state.estimate(self.raw, 10., 10.), self.raw)
        self.state.output(10., 10., True)
        self.assertEqual(self.state.estimate(self.raw, 10., 10.), (0., 0., 0.))
        self.state.observe(10.4, "map", (0., .005, 0.))
        self.state.feedback(10., 10.6, True)  # re-published old measurement
        self.state.output(10.6, 10.6, True)
        self.assertEqual(self.state.estimate(self.raw, 10.6, 10.6), self.raw)
        self.assertEqual(self.update(10.7, stopped=False), self.raw)

    def test_nonzero_output_and_braking_restore_lio_immediately(self):
        self.update(20.)
        self.state.output(20., 20., False)  # even in the same clock tick
        self.assertEqual(self.state.estimate(self.raw, 20., 20.), self.raw)
        for n in range(1, 10):
            self.assertEqual(self.update(20.+.1*n), self.raw)
        self.assertEqual(self.update(21.01), (0., 0., 0.))
        self.state.reset()
        self.assertEqual(self.state.estimate(self.raw, 21.02, 21.02), self.raw)

    def test_accumulated_push_with_stationary_wheels_restores_lio(self):
        self.update(30.)
        self.assertEqual(self.update(30.1, xy=.006), (0., 0., 0.))
        self.assertEqual(self.update(30.2, xy=.012), self.raw)
        self.assertEqual(self.update(30.3, xy=.012), self.raw)
        self.assertEqual(self.update(30.4, xy=.012, yaw=.08), self.raw)
        self.state.observe(30.5, "different_lio_frame", (0., 0., 0.))
        self.assertEqual(self.state.estimate(self.raw, 30.5, 30.5), self.raw)
