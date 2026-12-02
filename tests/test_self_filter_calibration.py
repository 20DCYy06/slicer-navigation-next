"""Fixed self-filter models from independent static poses."""
import importlib.util
from pathlib import Path
import unittest

import numpy as np


FILE = Path(__file__).resolve().parents[1] / "tools/p2_field/calibrate_self_filter.py"


def calibration():
    spec = importlib.util.spec_from_file_location("calibrate_self_filter", FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class CalibrationTest(unittest.TestCase):
    def test_repeat_across_poses_and_physical_envelope_are_both_required(self):
        cal = calibration()
        poses = [
            (100, {(0, 0, 10): 50, (30, 0, 10): 60, (1, 0, 10): 30}),
            (100, {(0, 0, 10): 50, (30, 0, 10): 60, (1, 0, 10): 20}),
            (100, {(0, 0, 10): 50, (30, 0, 10): 60, (1, 0, 10): 30}),
        ]
        inside, review = cal.persistent_cells(poses, .01, .25)
        self.assertEqual(inside, {(0, 0, 10)})
        self.assertEqual(review, {(30, 0, 10)})

    def test_boxes_do_not_fill_gaps_in_a_hollow_structure(self):
        cal = calibration()
        cells = {(0, 0, 10), (1, 0, 10), (0, 1, 10)}
        boxes, covered = cal.fit_boxes(cells, .01, 12)
        self.assertEqual(covered, 3)
        points = np.array([[.005, .005, .105], [.015, .005, .105],
                           [.005, .015, .105], [.015, .015, .105]])
        model = {"crop_boxes": boxes}
        self.assertEqual(cal.filter_mask(points, model).tolist(), [True, True, True, False])

    def test_mask_has_closed_lower_and_open_upper_voxel_boundaries(self):
        cal = calibration()
        model = {"voxel_mask": {"resolution": .01, "cells": [[-1, 0, 10]]}}
        points = np.array([[-.01, .002, .105], [-.001, .002, .105], [0., .002, .105]])
        self.assertEqual(cal.filter_mask(points, model).tolist(), [True, True, False])


if __name__ == "__main__":
    unittest.main()
