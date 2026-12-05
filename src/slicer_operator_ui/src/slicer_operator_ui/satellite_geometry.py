"""Place a local WGS84 XYZ tile window using the active map registration."""

import math


WEB_MERCATOR_LAT_LIMIT = 85.0511287798066


def _tile_sample(sample, count):
    x, y, latitude, longitude = sample
    if (not all(math.isfinite(value) for value in sample)
            or abs(latitude) > WEB_MERCATOR_LAT_LIMIT or abs(longitude) > 180):
        raise ValueError("Invalid map or WGS84 coordinates")
    north = math.asinh(math.tan(math.radians(latitude)))
    return x, y, (longitude + 180) / 360 * count, (1 - north / math.pi) / 2 * count


def _cross(ax, ay, bx, by):
    return ax * by - ay * bx


def tile_window(samples, zoom):
    """Return three XYZ rows and mosaic corners (TL, TR, BR, BL) in map XY.

    Each sample is (map_x, map_y, wgs84_latitude, wgs84_longitude) from the
    same registration. The first sample anchors the window. Two nearby
    independent offsets supply the local Mercator-to-map rotation and scale.
    """
    if type(zoom) is not int or not 2 <= zoom <= 30:
        raise ValueError("Satellite zoom must be an integer from 2 to 30")
    count = 1 << zoom
    try:
        (mx, my, tx, ty), (mx1, my1, tx1, ty1), (mx2, my2, tx2, ty2) = (
            _tile_sample(sample, count) for sample in samples
        )
    except TypeError as error:
        raise ValueError("Expected three map/WGS84 samples") from error

    ax, ay = math.remainder(tx1 - tx, count), ty1 - ty
    bx, by = math.remainder(tx2 - tx, count), ty2 - ty
    ux, uy = mx1 - mx, my1 - my
    vx, vy = mx2 - mx, my2 - my
    determinant = _cross(ax, ay, bx, by)
    if (abs(determinant) <= 1e-8 * math.hypot(ax, ay) * math.hypot(bx, by)
            or abs(_cross(ux, uy, vx, vy)) <= 1e-8 * math.hypot(ux, uy) * math.hypot(vx, vy)):
        raise ValueError("Satellite registration samples are degenerate")

    left, top = math.floor(tx) - 1, math.floor(ty) - 1
    if top < 0 or top + 3 > count:
        raise ValueError("Satellite window crosses the Web Mercator latitude limit")

    def map_point(x, y):
        dx, dy = x - tx, y - ty
        a = _cross(dx, dy, bx, by) / determinant
        b = _cross(ax, ay, dx, dy) / determinant
        return mx + a * ux + b * vx, my + a * uy + b * vy

    tiles = tuple(tuple((x % count, y) for x in range(left, left + 3)) for y in range(top, top + 3))
    corners = tuple(map_point(x, y) for x, y in (
        (left, top), (left + 3, top), (left + 3, top + 3), (left, top + 3),
    ))
    return tiles, corners
