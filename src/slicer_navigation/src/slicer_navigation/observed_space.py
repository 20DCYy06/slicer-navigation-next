"""Costmap queries for navigation and spin recovery."""
import math

from slicer_navigation.arrival_check import yaw_of


def grid_cell(grid, x, y):
    origin = grid.info.origin.position
    resolution = grid.info.resolution
    if not math.isfinite(resolution) or resolution <= 0:
        return None
    mx = (x - origin.x) / resolution
    my = (y - origin.y) / resolution
    if not (0 <= mx < grid.info.width and 0 <= my < grid.info.height):
        return None
    return math.floor(my) * grid.info.width + math.floor(mx)


def grid_occupancy(grid):
    info = grid.info
    if (not .001 <= info.resolution <= 1
            or not info.width or not info.height or len(grid.data) != info.width * info.height):
        return None
    origin = info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation)
    if not all(math.isfinite(value) for value in origin):
        return None
    return dict(origin=origin, resolution=info.resolution, width=info.width,
                height=info.height, data=grid.data)
