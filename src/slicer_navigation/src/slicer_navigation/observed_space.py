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


def nearby_goal_cells(grid, target, start, arrival_xy):
    """For a blocked goal, prefer observed cells on the near side of the arrival circle."""
    if grid is None:
        return []
    index = grid_cell(grid, target.x, target.y)
    info = grid.info
    if index is None or len(grid.data) != info.width * info.height:
        return []
    if grid.data[index] < 99:
        return []
    limit = min(.50, arrival_xy)
    radius = limit - .03  # Leave at least 3 cm for stopping.
    if radius <= 0:
        return []
    cy, cx = divmod(index, info.width)
    origin, step = info.origin.position, info.resolution
    span = math.ceil(radius / step)
    # Aim just inside the near boundary with 5 cm of braking allowance.
    # Use the point itself so a 10 cm grid cannot round it outside the circle.
    dx, dy = start.x - target.x, start.y - target.y
    distance = math.hypot(dx, dy)
    scale = min(1., min(radius, .9 * limit) / distance) if distance else 0.
    aim_x, aim_y = target.x + scale * dx, target.y + scale * dy
    aim_cell = grid_cell(grid, aim_x, aim_y)
    candidates = []
    for row in range(max(0, cy - span), min(info.height, cy + span + 1)):
        for col in range(max(0, cx - span), min(info.width, cx + span + 1)):
            cell = row * info.width + col
            # OccupancyGrid encodes inscribed/lethal as 99/100, unknown as -1.
            value = grid.data[cell]
            if cell == index or value >= 99:
                continue
            if cell == aim_cell:
                x, y = aim_x, aim_y
            else:
                x, y = origin.x + (col + .5) * step, origin.y + (row + .5) * step
            offset = math.hypot(x - target.x, y - target.y)
            if offset <= radius:
                candidates.append((value < 0, math.hypot(x - aim_x, y - aim_y), offset, x, y))
    return [(x, y) for _, _, _, x, y in sorted(candidates)]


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
