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
        self.potential = native.travel_potential
        self.potential.argtypes = [np.ctypeslib.ndpointer(np.uint8, flags='C_CONTIGUOUS'),
                                   ct.c_int,ct.c_int,ct.c_double,ct.c_int,ct.c_int,
                                   np.ctypeslib.ndpointer(np.float32, flags='C_CONTIGUOUS')]
        self.potential.restype = None
        self.recent = []

    def exclude(self, target, until):
        self.recent.append((target[0], target[1], until))

    def _field(self, cost, resolution, x0, y0, source):
        out = np.empty(cost.shape, np.float32)
        self.potential(cost, cost.shape[1], cost.shape[0], resolution,
                       math.floor((source[0] - x0) / resolution),
                       math.floor((source[1] - y0) / resolution), out)
        return out

    def connected(self, observed, resolution, x0, y0, pose, goal, inscribed_radius):
        """Choose when to try the goal. Smac still checks the full oriented footprint."""
        h, w = observed.shape
        x = math.floor((goal[0] - x0) / resolution)
        y = math.floor((goal[1] - y0) / resolution)
        if not (0 <= x < w and 0 <= y < h and observed[y, x] == 0):
            return False
        # A ray may reach the far side of a slit that the vehicle cannot cross.
        free = observed == 0
        if (observed == 100).any():
            free &= ndimage.distance_transform_edt(observed != 100) * resolution >= inscribed_radius
        cost = np.where(free, 0, 254).astype(np.uint8)
        return bool(np.isfinite(self._field(cost, resolution, x0, y0, pose)[y, x]))

    def candidates(self, observed, resolution, x0, y0, pose, goal, now, visible=False):
        if visible == 'route':
            # A scan can end exactly at the edge of a growing map. Expose the
            # unknown frontier there and leave one more cell for NavFn's border.
            # This copy is for scoring. No navigation or safety grid is enlarged.
            observed = np.pad(observed, 2, constant_values=-1)
            x0 -= 2 * resolution
            y0 -= 2 * resolution
        raw = np.where(observed < 0, 255, np.where(observed == 0, 0, 254)).astype(np.uint8)
        groups = np.zeros(raw.shape, np.int32)
        count = self.search(raw, raw.shape[1], raw.shape[0], resolution, x0, y0,
                            pose[0], pose[1], groups)
        if count == 0:
            return []
        if visible:
            # The inscribed radius is a necessary clearance at the frontier.
            # A frontier behind a wall cannot be observed through that wall.
            to_wall = ndimage.distance_transform_edt(observed != 100) * resolution
            groups[to_wall < .105] = 0
            if not groups.any():
                return []
        # Frontier points are unknown, often forming a single long curved rim.
        # Select a known observation pose inset from one of the actual frontiers.
        frontier_distance, nearest = ndimage.distance_transform_edt(groups == 0, return_indices=True)
        clearance = ndimage.distance_transform_edt(observed == 0) * resolution
        reaches = to_wall > frontier_distance * resolution if visible else True
        fy, fx = np.nonzero((raw == 0) & (clearance >= .28) & reaches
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
        if visible:
            rx = x0 + (nearest[1, fy, fx] + .5) * resolution
            ry = y0 + (nearest[0, fy, fx] + .5) * resolution
            score = (np.hypot(rx - goal[0], ry - goal[1]) + .25 * travel
                     + frontier_distance[fy, fx] * resolution - .08 * np.minimum(gain * resolution, 3))
        if visible in ('potential', 'route'):
            # Reuse native NavFn for distance ranking. A metre of unseen travel costs about
            # two clear metres. Unknown is still impassable for the actual approach.
            soft=np.where(to_wall<=.45,252*np.exp(-5*np.maximum(0,to_wall-.105)),0)
            cost=np.where(to_wall<.105,254,soft).astype('u1')
            here = self._field(np.where(observed < 0, 254, cost).astype('u1'), resolution, x0, y0, pose)
            h, w = observed.shape
            gx = math.floor((goal[0] - x0) / resolution)
            gy = math.floor((goal[1] - y0) / resolution)
            if visible == 'route' and not (0 < gx < w-1 and 0 < gy < h-1):
                # Outside the map NavFn cannot seed a potential. Estimate only
                # the unseen remainder from each frontier, at the same premium.
                tail = 2. * np.hypot(rx - goal[0], ry - goal[1])
            else:
                remaining = self._field(np.maximum(cost, np.where(observed < 0, 64, 0)).astype('u1'),
                                        resolution, x0, y0, goal)
                tail = remaining[nearest[0, fy, fx], nearest[1, fy, fx]]
            score=(here[fy,fx]+frontier_distance[fy,fx]*resolution+
                   tail-.08*np.minimum(gain*resolution,3))
        score[travel < (.08+resolution if visible=='potential' else .55)] = np.inf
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
