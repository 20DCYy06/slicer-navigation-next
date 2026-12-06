import importlib.util
import math
from pathlib import Path
import unittest

from sensor_msgs.msg import LaserScan


SCRIPT = Path(__file__).resolve().parents[1] / "src/slicer_perception/scripts/self_scan_filter.py"
SPEC = importlib.util.spec_from_file_location("self_scan_filter", SCRIPT)
FILTER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(FILTER)


def scan(ranges, start_deg=0.0):
    return LaserScan(angle_min=math.radians(start_deg), angle_increment=math.radians(.5),
                     range_min=.05, range_max=20., ranges=ranges)


class FrontScanOcclusionTest(unittest.TestCase):
    def setUp(self):
        self.front_half_angle = math.radians(80)

    def test_masks_short_holes_between_hits_on_a_surface(self):
        raw = scan([.61, math.inf, .62, math.inf, math.inf, .64])
        front = FILTER.front_scan_ranges(raw, self.front_half_angle)
        self.assertEqual([front[i] for i in (0, 2, 5)], [.61, .62, .64])
        self.assertTrue(all(math.isnan(front[i]) for i in (1, 3, 4)))
        self.assertEqual(raw.ranges[1], math.inf)

    def test_keeps_open_fan_and_gaps_between_separate_surfaces(self):
        raw = scan([.61, *([math.inf] * 20), .62, math.inf, 3.2])
        self.assertEqual(FILTER.front_scan_ranges(raw, self.front_half_angle), raw.ranges)

    def test_preserves_invalid_bins_and_masks_outside_front(self):
        raw = scan([math.inf, .62, math.inf, math.nan, -.1, -math.inf, .62], start_deg=-80.5)
        front = FILTER.front_scan_ranges(raw, self.front_half_angle)
        self.assertTrue(math.isnan(front[0]))
        self.assertEqual(front[2], math.inf)
        self.assertTrue(math.isnan(front[3]))
        self.assertEqual(front[5], -math.inf)
        self.assertEqual(front[6], .62)

    def test_range_max_cannot_be_a_surface_hit(self):
        raw = scan([.61, math.inf, 20.])
        self.assertEqual(FILTER.front_scan_ranges(raw, self.front_half_angle), raw.ranges)
