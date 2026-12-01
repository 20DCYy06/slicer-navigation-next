import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_operator_ui/src"))
from slicer_operator_ui.satellite_geometry import tile_window


class SatelliteGeometryTest(unittest.TestCase):
    def test_window_respects_map_rotation_and_separate_horizontal_scales(self):
        # At zoom 4 these are XYZ coordinates (8.25, 7.25), (8.375, 7.25),
        # and (8.25, 7.5). A tile spans 200 m along map Y and 300 m along map X.
        samples = (
            (100, -40, 16.636191878397657, 5.625),
            (100, -15, 16.636191878397657, 8.4375),
            (175, -40, 11.178401873711781, 5.625),
        )
        tiles, corners = tile_window(samples, 4)

        self.assertEqual(tiles, (
            ((7, 6), (8, 6), (9, 6)),
            ((7, 7), (8, 7), (9, 7)),
            ((7, 8), (8, 8), (9, 8)),
        ))
        self.assert_corners(corners, ((-275, -290), (-275, 310), (625, 310), (625, -290)))

    def test_antimeridian_wraps_tile_indices_without_a_geometry_jump(self):
        samples = (
            (0, 0, -5.615985819155334, 178.875),
            (8, 0, -5.615985819155334, -178.3125),
            (0, -12, -8.407168163601074, 178.875),
        )
        tiles, corners = tile_window(samples, 4)

        self.assertEqual(tiles, (
            ((14, 7), (15, 7), (0, 7)),
            ((14, 8), (15, 8), (0, 8)),
            ((14, 9), (15, 9), (0, 9)),
        ))
        self.assert_corners(corners, ((-124.8, 120), (67.2, 120), (67.2, -168), (-124.8, -168)))

    def test_invalid_samples_and_polar_window_are_rejected(self):
        alignment = ((0, 0, 0, 0), (20, 0, 0, 0.001), (0, 20, 0.001, 0))
        for samples, zoom in (
            (alignment, 1),
            (alignment, 18.5),
            (alignment[:2], 18),
            (((math.nan, 0, 0, 0),) + alignment[1:], 18),
            (((0, 0, 86, 0),) + alignment[1:], 18),
            (((0, 0, 0, 181),) + alignment[1:], 18),
            (((0, 0, 85.05, 0), (20, 0, 85.05, 0.001), (0, 20, 85.0499, 0)), 4),
            ((alignment[0], (20, 0, 0.001, 0), alignment[2]), 18),
            ((alignment[0], (0, 10, 0, 0.001), alignment[2]), 18),
        ):
            with self.subTest(samples=samples, zoom=zoom), self.assertRaises(ValueError):
                tile_window(samples, zoom)

    def assert_corners(self, actual, expected):
        self.assertEqual(len(actual), len(expected))
        for point, reference in zip(actual, expected):
            self.assertAlmostEqual(point[0], reference[0], places=7)
            self.assertAlmostEqual(point[1], reference[1], places=7)
