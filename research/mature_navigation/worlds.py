"""Hidden static 40 x 30 m worlds, persistent partial observation and a differential-drive test plant.

Planner inputs are the requested goal, estimated pose, dynamics and the *observed*
map. All hidden rectangles are consumed only by the simulator's ray caster and
physical-contact evaluator. Coordinates are metres, angles are radians.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

cv2.setNumThreads(1)
BODY = (-.175, .105, -.18, .18)
CORNER = math.hypot(.175, .18)
FIELD_SIZE = (40., 30.)
SENSOR_RANGE = 5.
ANGLES = np.deg2rad(np.linspace(-135., 135., 541))


@dataclass(frozen=True)
class World:
    name: str
    start: tuple
    goal: tuple
    xy_tol: float = .14
    yaw_tol: float = -1.


def make_worlds():
    # Internal rectangles use (xmin, xmax, ymin, ymax).
    scenarios = {}
    geometry = {}

    def add(name, start, goal, boxes):
        scenarios[name] = World(name, start, goal)
        geometry[name] = np.array(boxes, dtype=float).reshape(-1, 4)

    add("open_far", (3., 8., 0.), (34., 12., 0.), [])
    for name, width in [("corridor_085", .85), ("corridor_100", 1.), ("corridor_130", 1.3)]:
        add(name, (10., 15., 0.), (17., 15., 0.),
            [(9., 18., 12., 15. - width / 2), (9., 18., 15. + width / 2, 18.)])
    add("gate_occlusion", (7., 13., 0.), (20., 16., 0.),
        [(12., 12.3, 6., 14.1), (12., 12.3, 15.4, 22.), (15., 17., 15.6, 18.8)])
    add("soft_escape", (8., 15., 0.), (16., 13., 0.), [(5.5, 12., 15.25, 15.55)])
    add("u_trap", (11., 15., 0.), (19., 15., 0.),
        [(8., 14., 12.5, 12.8), (8., 14., 17.2, 17.5), (13.7, 14., 12.5, 17.5)])
    add("long_wall", (7., 14., 0.), (28., 14., 0.), [(14., 14.4, 3., 21.)])
    buildings = []
    for col, x in enumerate((9., 14.6, 20.3)):
        for row, y in enumerate((4., 10.9, 17.6)):
            offset = (.45, -.35, .3)[(col + 2 * row) % 3]
            buildings.append((x, x + 4., y + offset, y + offset + 5.1))
    add("building_rows", (4., 5., 0.), (31., 24., 0.), buildings)
    return scenarios, geometry


WORLDS, _GEOMETRY = make_worlds()

# Fixed layouts reserved for cross-checking an unchanged candidate.
WORLDS_HOLDOUT = {
    'buildings_staggered': World('buildings_staggered', (4., 8.5, 0.), (33., 21., 0.)),
    'buildings_crossways': World('buildings_crossways', (18., 26., -math.pi/2), (29., 4., 0.)),
}
_GEOMETRY['buildings_staggered'] = np.array([
    (8., 12.5, 4.2, 10.8), (14.2, 18.7, 5.8, 12.4), (21., 27., 4., 10.5),
    (6., 10.5, 13.2, 18.2), (12.3, 17.4, 14.2, 20.2), (19.4, 24., 13.9, 19.4),
    (26., 30., 14., 21.), (8., 13.3, 21.6, 26.7), (15.2, 22.5, 22.2, 27.2),
])
_GEOMETRY['buildings_crossways'] = np.array([
    (6., 14., 6.4, 9.4), (16., 21., 6.7, 10.), (23., 30., 8.1, 11.2),
    (9., 15.5, 13., 16.5), (17., 24.4, 12., 15.2), (26., 34., 13.6, 17.),
    (4., 10., 19.8, 23.), (12., 19., 18.7, 22.1), (21., 30., 19., 22.4),
])


def integrate(pose, distance, turn):
    yaw = pose[2] + turn / 2
    chord = distance if abs(turn) < 1e-9 else distance * math.sin(turn / 2) / (turn / 2)
    return pose[0] + chord * math.cos(yaw), pose[1] + chord * math.sin(yaw), pose[2] + turn


def vertices(pose, bounds=BODY):
    x, y, a = pose
    xmin, xmax, ymin, ymax = bounds
    bx = np.array([xmin, xmax, xmax, xmin])
    by = np.array([ymin, ymin, ymax, ymax])
    return np.column_stack((x + bx * math.cos(a) - by * math.sin(a),
                            y + bx * math.sin(a) + by * math.cos(a)))


def body_distance(pose, rectangles):
    """Exact Euclidean rectangle separation, zero on contact or overlap."""
    if len(rectangles) == 0:
        return math.inf
    xmin, xmax, ymin, ymax = rectangles.T
    hull = vertices(pose)
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    px = np.stack((xmin, xmax, xmax, xmin), 1) - x
    py = np.stack((ymin, ymin, ymax, ymax), 1) - y
    local_x, local_y = c * px + s * py, -s * px + c * py
    separated = ((xmax < hull[:, 0].min()) | (xmin > hull[:, 0].max()) |
                 (ymax < hull[:, 1].min()) | (ymin > hull[:, 1].max()) |
                 (local_x.max(1) < BODY[0]) | (local_x.min(1) > BODY[1]) |
                 (local_y.max(1) < BODY[2]) | (local_y.min(1) > BODY[3]))
    if not np.all(separated):
        return 0.
    dx = np.maximum(np.maximum(xmin[:, None] - hull[:, 0], hull[:, 0] - xmax[:, None]), 0.)
    dy = np.maximum(np.maximum(ymin[:, None] - hull[:, 1], hull[:, 1] - ymax[:, None]), 0.)
    dx2 = np.maximum(np.maximum(BODY[0] - local_x, local_x - BODY[1]), 0.)
    dy2 = np.maximum(np.maximum(BODY[2] - local_y, local_y - BODY[3]), 0.)
    return float(min(np.hypot(dx, dy).min(), np.hypot(dx2, dy2).min()))


class Simulator:
    def __init__(self, world, resolution=.05):
        self.world = world
        self._obstacles = _GEOMETRY[world.name]
        self.resolution = float(resolution)
        self.pose, self.velocity = world.start, (0., 0.)
        self.x0 = math.floor(min(world.start[0], world.goal[0]) - SENSOR_RANGE - 2.)
        self.y0 = math.floor(min(world.start[1], world.goal[1]) - SENSOR_RANGE - 2.)
        xmax = max(world.start[0], world.goal[0]) + SENSOR_RANGE + 2.
        ymax = max(world.start[1], world.goal[1]) + SENSOR_RANGE + 2.
        self.observed = np.full((math.ceil((ymax - self.y0) / resolution),
                                 math.ceil((xmax - self.x0) / resolution)), -1, dtype=np.int8)
        self.stop_reason = ""
        self._time = self._length = self._reverse = self._rotation = self._stationary = 0.
        self._direction = self._steering = self._stops = self._steer_changes = self._gear_changes = 0
        self._was_moving = False
        self._guard_count = self._contacts = self._outside_ticks = 0
        self._net_clearance = body_distance(self.pose, self._obstacles)
        self._last_scan_pose = None
        self.observe()
        self._initial_known = np.count_nonzero(self.observed >= 0)

    def _expand(self):
        r = self.resolution
        x, y = self.pose[:2]
        margin = SENSOR_RANGE + .5
        h, w = self.observed.shape
        extra = [max(0, math.ceil(n / r)) for n in
                 (self.x0 + margin - x, x + margin - self.x0 - w * r,
                  self.y0 + margin - y, y + margin - self.y0 - h * r)]
        left, right, bottom, top = [math.ceil(n / 64) * 64 for n in extra]
        if any(extra):
            self.observed = np.pad(self.observed, ((bottom, top), (left, right)), constant_values=-1)
            self.x0 -= left * r
            self.y0 -= bottom * r

    def raycast(self, x, y, angles):
        """Return first-hit distances from a given optical origin. Geometry stays in the plant."""
        dx, dy = np.cos(angles), np.sin(angles)
        # Actual zero ray components use a negligible denominator for slab intersections.
        sx = np.where(abs(dx) > 1e-12, dx, 1e-12)
        sy = np.where(abs(dy) > 1e-12, dy, 1e-12)
        ranges = np.full(len(dx), np.inf)
        for xmin, xmax, ymin, ymax in self._obstacles:
            tx0, tx1 = (xmin - x) / sx, (xmax - x) / sx
            ty0, ty1 = (ymin - y) / sy, (ymax - y) / sy
            entry = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
            exit_at = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
            ranges = np.minimum(ranges, np.where((entry >= 0) & (entry <= exit_at), entry, np.inf))
        return ranges, dx, dy

    def observe(self):
        """First-return ray casting with 90 degrees of rear occlusion. No-hit rays clear to 5 m."""
        if self._last_scan_pose == self.pose:
            return self.observed
        self._expand()
        self._last_scan_pose = self.pose
        x, y, yaw = self.pose
        ranges, dx, dy = self.raycast(x, y, ANGLES + yaw)
        hit = ranges <= SENSOR_RANGE
        length = np.minimum(ranges + 1.e-7, SENSOR_RANGE)
        ex = np.floor((x + length * dx - self.x0) / self.resolution).astype(int)
        ey = np.floor((y + length * dy - self.y0) / self.resolution).astype(int)
        # Trace from continuous sensor coordinates. At each vertical or
        # horizontal grid-line crossing mark the cell immediately beyond it.
        # This enumerates exactly the half-open cells traversed by the ray;
        # starting Bresenham at a rounded cell center distorts near-field FOV.
        cell_x = (x - self.x0) / self.resolution
        cell_y = (y - self.y0) / self.resolution
        ray_lengths = np.minimum(ranges, SENSOR_RANGE) / self.resolution
        offsets = np.arange(math.ceil(SENSOR_RANGE / self.resolution) + 1)[None, :]

        def crossings(axis, along, other, across):
            sign = np.where(along >= 0., 1, -1)
            edges = (math.floor(axis) + (sign > 0))[:, None] + sign[:, None] * offsets
            inverse = np.divide(1., along, out=np.zeros_like(along), where=np.abs(along) > 1e-12)
            ts = (edges - axis) * inverse[:, None]
            rows, cols = np.nonzero((abs(along)[:, None] > 1e-12) & (ts >= 0.) &
                                    (ts < ray_lengths[:, None] - 1e-8))
            axis_index = edges[rows, cols] - (sign[rows] < 0)
            other_index = np.floor(other + across[rows] * (ts[rows, cols] + 1e-8)).astype(int)
            return axis_index, other_index

        ix, iy = crossings(cell_x, dx, cell_y, dy)
        jy, jx = crossings(cell_y, dy, cell_x, dx)
        start_cols = np.floor(cell_x + dx*1e-8).astype(int)
        start_rows = np.floor(cell_y + dy*1e-8).astype(int)
        cols = np.concatenate((ix, jx, start_cols))
        rows = np.concatenate((iy, jy, start_rows))
        unknown = self.observed[rows, cols] < 0
        self.observed[rows[unknown], cols[unknown]] = 0
        self.observed[ey[hit], ex[hit]] = 100
        # Only wholly contained cells inherit clearance from the present chassis.
        # Keep every measured hit, including those in the footprint.
        hull = vertices(self.pose)
        lo = np.floor((hull.min(0) - (self.x0, self.y0)) / self.resolution).astype(int)
        hi = np.floor((hull.max(0) - (self.x0, self.y0)) / self.resolution).astype(int)
        rows, cols = np.mgrid[lo[1]:hi[1]+1, lo[0]:hi[0]+1]
        cx, cy = self.x0 + (cols + .5)*self.resolution - x, self.y0 + (rows + .5)*self.resolution - y
        c, s = math.cos(yaw), math.sin(yaw)
        local_x, local_y = c*cx+s*cy, -s*cx+c*cy
        projected_half = (abs(c)+abs(s))*self.resolution*.5
        covered = ((local_x - projected_half >= BODY[0] - 1e-10) &
                   (local_x + projected_half <= BODY[1] + 1e-10) &
                   (local_y - projected_half >= BODY[2] - 1e-10) &
                   (local_y + projected_half <= BODY[3] + 1e-10))
        raw = self.observed[lo[1]:hi[1]+1, lo[0]:hi[0]+1]
        raw[(raw < 0) & covered] = 0
        return self.observed

    def costmap(self):
        """ROS cost byte field. All known hits are raw 254. Soft weights apply once."""
        grid = self.observed
        occ = grid == 100
        out = np.where(grid < 0, 255, 0).astype(np.uint8)
        if occ.any():
            d = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2,
                                      cv2.DIST_MASK_PRECISE) * self.resolution
            mask = (grid == 0) & (d <= .50)
            out[mask] = np.minimum(253., 252. * np.exp(-5.0 * (d[mask] - .105))).astype(np.uint8)
            out[occ] = 254
        return out

    def _known_sweep(self, start, distance, turn, original_body, depth=0):
        """Bound corner arcs, then check covered cells outside the original body."""
        # For each corner on a circular arc shorter than pi, the triangle
        # bounded by the chord and both endpoint tangents contains the arc.
        # Their convex hull encloses the whole body. Keeping the exact start
        # boundary avoids fictitious rear motion on a forward arc.
        mid = integrate(start, distance/2, turn/2)
        if abs(turn) > math.pi / 2:
            return (self._known_sweep(start, distance/2, turn/2, original_body, depth + 1)
                    and self._known_sweep(mid, distance/2, turn/2, original_body, depth + 1))
        def support_polygon(bounds):
            initial = vertices(start, bounds)
            final = vertices(integrate(start, distance, turn), bounds)
            corners = initial - start[:2]
            direction = np.array([math.cos(start[2]), math.sin(start[2])])
            tangent = distance * direction + turn * np.column_stack((-corners[:, 1], corners[:, 0]))
            scale = math.tan(turn/2)/turn if abs(turn) > 1e-12 else .5
            support = np.vstack((initial, final, initial + tangent*scale)) - start[:2]
            return cv2.convexHull(support.astype(np.float32)).reshape(-1, 2)

        polygon = support_polygon(BODY)
        tiles = None
        hull = polygon.astype(float) + start[:2]
        lo = np.floor((hull.min(0) - (self.x0, self.y0)) / self.resolution).astype(int)
        hi = np.floor((hull.max(0) - (self.x0, self.y0)) / self.resolution).astype(int)
        if min(lo) < 0 or hi[0] >= self.observed.shape[1] or hi[1] >= self.observed.shape[0]:
            return False
        area = self.observed[lo[1]:hi[1]+1, lo[0]:hi[0]+1]
        rows, cols = np.nonzero(area != 0)
        if not len(rows):
            return True
        # Clip in coordinates close to zero to avoid OpenCV float precision loss.
        origin = np.array(start[:2])
        occupied_body = (original_body - origin).astype(np.float32)
        square = np.array([[0.,0.],[1.,0.],[1.,1.],[0.,1.]], dtype=np.float32) * self.resolution
        for row, col in zip(rows + lo[1], cols + lo[0]):
            xy = np.array((self.x0 + col * self.resolution, self.y0 + row * self.resolution)) - origin
            cell = square + xy.astype(np.float32)
            def conflicts(enclosure):
                overlap, clipped = cv2.intersectConvexConvex(enclosure, cell)
                if overlap <= 1e-10:
                    return False
                if self.observed[row, col] == 100:
                    return True
                return any(cv2.pointPolygonTest(occupied_body, tuple(map(float, point)), True) < -2e-6
                           for point in clipped.reshape(-1, 2))

            if not conflicts(polygon):
                continue
            if turn and self.observed[row, col] < 0:
                # A global convex hull mixes corners at different instants.
                # Split the body at its longitudinal/lateral reference axes;
                # the union of the four certified sweeps still covers it.
                if tiles is None:
                    tiles = [support_polygon((xl, xr, yl, yr))
                             for xl, xr in ((BODY[0], 0.), (0., BODY[1]))
                             for yl, yr in ((BODY[2], 0.), (0., BODY[3]))]
                if not any(conflicts(tile) for tile in tiles):
                    continue
            if turn and (abs(distance) + CORNER * abs(turn)) / 2 > .002 and depth < 8:
                return (self._known_sweep(start, distance/2, turn/2, original_body, depth + 1)
                        and self._known_sweep(mid, distance/2, turn/2, original_body, depth + 1))
            return False
        return True

    def _sweep_clearance(self, pose, dist, turn):
        travel = abs(dist) + CORNER * abs(turn)
        count = max(1, math.ceil(travel / .01))
        return min(body_distance(integrate(pose, dist*(i+.5)/count, turn*(i+.5)/count),
                                 self._obstacles) for i in range(count)) - travel/(2*count)

    def step(self, v, w, dt=.1):
        """Acceleration-limited mean twist. Reject occupied/unknown command + braking sweep."""
        self.stop_reason = ""
        v0, w0 = self.velocity
        v = float(np.clip(v, -.16, .55))
        w = float(np.clip(w, -1., 1.))
        # Preserve constant curvature while respecting a differential wheel speed ceiling.
        scale = max(1., (abs(v) + .16 * abs(w)) / .55)
        v, w = v/scale, w/scale
        bound = (.70 if abs(v) < abs(v0) else .45) * dt
        v1 = float(np.clip(v, v0-bound, v0+bound))
        w1 = float(np.clip(w, w0-dt, w0+dt))
        ds, da = .5 * (v0+v1) * dt, .5 * (w0+w1) * dt
        current = self.pose
        next_pose = integrate(current, ds, da)
        original_body = vertices(current)
        brake = .25 + .5*max(abs(v1)/.45, abs(w1)/1.)
        # The braking profile starts after the integration step; both sweeps matter.
        if ((ds or da or v1 or w1) and
            (not self._known_sweep(current, ds, da, original_body) or
             not self._known_sweep(next_pose, v1*brake, w1*brake, original_body))):
            self.stop_reason = "observed_braking_sweep_blocked"
            self._guard_count += 1
        else:
            margin = self._sweep_clearance(current, ds, da)
            if margin <= 0:
                self.stop_reason = "truth_contact_or_unresolved_sweep"
                self._contacts += 1
            else:
                self._net_clearance = min(self._net_clearance, margin)
        if self.stop_reason:
            self.velocity = (0., 0.)
            self._time += dt
            self._stationary += dt
            if self._was_moving:
                self._stops += 1
            self._was_moving = False
            return False
        translating = abs(v1) > .015
        moving = translating or abs(w1) > .05
        direction = int(math.copysign(1., v1)) if translating else 0
        steering = int(math.copysign(1., w1)) if abs(w1) > .10 else 0
        if direction:
            self._gear_changes += int(self._direction != 0 and self._direction != direction)
            self._direction = direction
        if steering:
            self._steer_changes += int(self._steering != 0 and self._steering != steering)
            self._steering = steering
        self._time += dt
        self._stops += int(self._was_moving and not moving)
        self._was_moving = moving
        self._stationary += (0. if moving else dt)
        self._outside_ticks += int(not (0 <= next_pose[0] <= FIELD_SIZE[0] and 0 <= next_pose[1] <= FIELD_SIZE[1]))
        self._length += abs(ds)
        self._reverse += max(0., -ds)
        self._rotation += abs(da)
        self.pose, self.velocity = next_pose, (v1, w1)
        return True

    def summary(self):
        known_added = (int(np.count_nonzero(self.observed >= 0)) - self._initial_known)*self.resolution**2
        return dict(sim_seconds=self._time, distance_m=self._length, reverse_m=self._reverse,
                    absolute_yaw_rad=self._rotation, stops=self._stops, stopped_seconds=self._stationary,
                    steering_reversals=self._steer_changes, gear_changes=self._gear_changes,
                    guard_rejections=self._guard_count, truth_rejections=self._contacts,
                    outside_field_ticks=self._outside_ticks, discovered_area_m2=known_added,
                    discovered_area_per_m=known_added/self._length if self._length > 0 else None,
                    min_truth_clearance_m=self._net_clearance if math.isfinite(self._net_clearance) else None,
                    goal_gap_m=math.hypot(self.pose[0]-self.world.goal[0], self.pose[1]-self.world.goal[1]))
