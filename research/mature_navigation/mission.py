"""Select an observed approach to native explore_lite frontiers or the mission goal."""
import ctypes as ct
import math
from pathlib import Path

import numpy as np
from scipy import ndimage


class FrontierTargets:
    def __init__(self):
        native = ct.CDLL(str(Path(__file__).resolve().parent / 'build/libfrontiers.so'))
        self.search = native.frontier_groups
        self.search.argtypes = [
            np.ctypeslib.ndpointer(np.uint8, flags='C_CONTIGUOUS'), ct.c_int, ct.c_int,
            *([ct.c_double] * 5), np.ctypeslib.ndpointer(np.int32, flags='C_CONTIGUOUS')]
        self.search.restype = ct.c_int
        self.recent = []

    def exclude(self, target, until):
        self.recent.append((target[0], target[1], until))

    def candidates(self, observed, resolution, x0, y0, pose, goal, now):
        raw = np.where(observed < 0, 255, np.where(observed == 0, 0, 254)).astype(np.uint8)
        groups = np.zeros(raw.shape, np.int32)
        count = self.search(raw, raw.shape[1], raw.shape[0], resolution, x0, y0,
                            pose[0], pose[1], groups)
        if count == 0:
            return []
        # Frontier points are unknown, often forming a single long curved rim.
        # Select a known observation pose inset from one of the actual frontiers.
        frontier_distance, nearest = ndimage.distance_transform_edt(groups == 0, return_indices=True)
        clearance = ndimage.distance_transform_edt(observed == 0) * resolution
        fy, fx = np.nonzero((raw == 0) & (clearance >= .28)
                            & (frontier_distance * resolution >= .35)
                            & (frontier_distance * resolution <= .9))
        if not len(fx):
            return []
        x = x0 + (fx + .5) * resolution
        y = y0 + (fy + .5) * resolution
        travel = np.hypot(x - pose[0], y - pose[1])
        gain = np.bincount(groups.ravel())[groups[nearest[0, fy, fx], nearest[1, fy, fx]]]
        # Distances and the capped visible frontier length are in metres.
        score = np.hypot(x - goal[0], y - goal[1]) + .25 * travel - .08 * np.minimum(gain * resolution, 3)
        score[travel < .55] = np.inf
        self.recent = [point for point in self.recent if point[2] > now]
        for bx, by, _ in self.recent:
            score[(x-bx)**2 + (y-by)**2 < .85**2] = np.inf
        result = []
        for idx in np.argsort(score):
            if len(result) >= 8 or not np.isfinite(score[idx]):
                break
            if any(math.hypot(x[idx]-p[0], y[idx]-p[1]) < 1.0 for p in result):
                continue
            heading = math.atan2(y[idx]-pose[1], x[idx]-pose[0])
            result.append((float(x[idx]), float(y[idx]), heading))
        return result
