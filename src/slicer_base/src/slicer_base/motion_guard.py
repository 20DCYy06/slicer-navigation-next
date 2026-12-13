"""Swept-footprint geometry from ugv_slicer_control/navigation_core.py.

Source is slicer-ugv 34e599365da1f8a79b034d447649d0f43049754f.
"""

from ctypes import c_float
from dataclasses import dataclass, field
import math
from typing import Callable

from .velocity_mux import ZERO


def observation_resolution(wire_resolution):
    """Restore the indoor mapper's exact 5 cm pitch after ROS float32 transport."""
    return .05 if wire_resolution == c_float(.05).value else wire_resolution


def c30d_body_velocity(v, w):
    """Return the metric twist equivalent to the C30D 0x16 body-speed payload."""
    return round(v * 1000) / 1000., round(w * 1000) / 1000.


class MotionLimits:
    def __init__(self, settings):
        self.quantize_c30d_output = settings.get("quantize_c30d_output", False)
        self.free_memory_s = float(settings.get("free_memory_s", .25 if settings.get("use_previous_free") else 0.))
        # A profile with explicit observation memory consumes raw measurements.
        # A zero duration disables borrowing while preserving their semantics.
        self.observation_grid = "free_memory_s" in settings or self.free_memory_s > 0.
        if not math.isfinite(self.free_memory_s) or self.free_memory_s < 0:
            raise ValueError("free_memory_s must be finite and nonnegative")
        names = ("max_linear_mps", "max_angular_rps", "linear_acceleration_mps2",
                 "angular_acceleration_rps2", "linear_braking_mps2")
        for name in names:
            value = float(settings[name])
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
            setattr(self, name, value)
        for name, default in (("normal_decel_mps2", self.linear_acceleration_mps2),
                              ("guard_reaction_sec", .25),
                              ("stop_linear_mps", .01), ("stop_angular_rps", .05),
                              ("stop_window_s", 1.), ("stop_freshness_s", .5)):
            value = float(settings.get(name, default))
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
            setattr(self, name, value)
        self.wheel_speed_limit_mps = float(settings.get("wheel_speed_limit_mps", 0.))
        self.wheel_turn_arm_m = float(settings.get("wheel_turn_arm_m", .32))
        self.wheel_turn_slip_m_s = float(settings.get("wheel_turn_slip_m_s", 0.))
        if (not math.isfinite(self.wheel_speed_limit_mps) or self.wheel_speed_limit_mps < 0.
                or not math.isfinite(self.wheel_turn_arm_m) or self.wheel_turn_arm_m <= 0.
                or not math.isfinite(self.wheel_turn_slip_m_s) or self.wheel_turn_slip_m_s < 0.):
            raise ValueError("Invalid wheel speed envelope")
        vertices = settings["footprint"]
        if len(vertices) < 3 or any(len(point) != 2 for point in vertices):
            raise ValueError("footprint requires at least three planar vertices")
        self.footprint = tuple(tuple(map(float, point)) for point in vertices)
        turns = []
        for i, (x, y) in enumerate(self.footprint):
            qx, qy = self.footprint[(i + 1) % len(self.footprint)]
            rx, ry = self.footprint[(i + 2) % len(self.footprint)]
            turns.append((qx - x) * (ry - qy) - (qy - y) * (rx - qx))
        if (not all(math.isfinite(turn) for turn in turns)
                or not (all(turn > 0 for turn in turns) or all(turn < 0 for turn in turns))):
            raise ValueError("footprint must be a finite convex polygon")

    def clip(self, command):
        linear, angular = command
        return (max(-self.max_linear_mps, min(self.max_linear_mps, linear)),
                max(-self.max_angular_rps, min(self.max_angular_rps, angular)))

    def output(self, command, previous, dt):
        ramp = self._ramp(command, previous, dt)
        return c30d_body_velocity(*ramp) if self.quantize_c30d_output else ramp

    def _ramp(self, command, previous, dt):
        linear, angular = self.clip(command)
        # Ramp to zero before reversing, then apply the acceleration limit.
        if previous[0] * linear < 0.:
            linear = 0.
        linear_rate = (self.normal_decel_mps2 if abs(linear) < abs(previous[0])
                       else self.linear_acceleration_mps2)
        linear_step = linear_rate * dt
        angular_step = self.angular_acceleration_rps2 * dt
        if self.wheel_speed_limit_mps:
            peak = abs(linear) + self.wheel_turn_arm_m * abs(angular)
            quadratic = self.wheel_turn_slip_m_s * angular ** 2
            if peak + quadratic > self.wheel_speed_limit_mps:
                scale = 2 * self.wheel_speed_limit_mps / (
                    peak + math.sqrt(peak ** 2 + 4 * quadratic * self.wheel_speed_limit_mps))
                linear, angular = linear * scale, angular * scale
            independent = (max(previous[0] - linear_step, min(previous[0] + linear_step, linear)),
                           max(previous[1] - angular_step, min(previous[1] + angular_step, angular)))
            if (abs(independent[0]) + self.wheel_turn_arm_m * abs(independent[1])
                    + self.wheel_turn_slip_m_s * independent[1] ** 2 <= self.wheel_speed_limit_mps):
                return independent
            # Both endpoints satisfy a convex wheel-speed envelope. A common
            # interpolation fraction keeps every ramp step inside it, even if
            # steering can otherwise ramp faster than forward speed falls.
            fraction = 1.
            for old, target, step in zip(previous, (linear, angular), (linear_step, angular_step)):
                change = abs(target - old)
                if change > step:
                    fraction = min(fraction, step / change)
            return (previous[0] + fraction * (linear - previous[0]),
                    previous[1] + fraction * (angular - previous[1]))
        return (max(previous[0] - linear_step, min(previous[0] + linear_step, linear)),
                max(previous[1] - angular_step, min(previous[1] + angular_step, angular)))

    def braking_distance(self, speed):
        return speed ** 2 / (2 * self.linear_braking_mps2) + speed * self.guard_reaction_sec

    def braking_speed(self, distance):
        # Invert v² / (2a) + v * reaction_time.
        deceleration = self.linear_braking_mps2
        reaction = deceleration * self.guard_reaction_sec
        return math.sqrt(reaction ** 2 + 2 * deceleration * distance) - reaction


@dataclass(frozen=True)
class SweepTrace:
    motion_type: str
    twist: tuple
    distance_m: float
    braking_distance_m: float
    cause: str
    stop_time_s: float
    pose_at: Callable
    end: float


@dataclass
class GuardTrace:
    checks: dict = field(default_factory=dict)
    trigger: str = ""
    frame: str = ""
    grid_stamp: object = None
    elapsed_ms: float = math.nan
    phase: str = "skipped"
    collision_cell: tuple = ()
    prior_free: dict = None


class MotionGuard:
    def __init__(self, limits):
        self.limits = limits

    @staticmethod
    def sensor_stale(reason):
        return ZERO, f"HARD_STOP SENSOR_STALE d_free=n/a cap=0.000 m/s ({reason})"

    @staticmethod
    def _hard_stop(distance, reason):
        return ZERO, f"HARD_STOP d_free={distance:.3f} m cap=0.000 m/s ({reason})"

    def command(self, requested, previous, dt, pose, observed, grid, grid_stamp, trace=None):
        if requested == previous == ZERO:
            return ZERO, ""
        if grid is None or grid_stamp is None or pose is None or observed is None:
            return self.sensor_stale("Guard requires fresh local costmap, base TF and LIO")
        if trace is not None:
            grid = dict(grid, trace=trace)

        output = self.limits.output(requested, previous, dt)
        sent = previous[0], 0., previous[1]
        executable = output[0], 0., output[1]
        motions = [("observed", observed, observed), ("output", executable, executable),
                   ("in_flight", sent, sent)]
        if observed != executable and any(observed) and any(executable):
            motions.append(("transition", observed, executable))
        checked = set()
        for name, entry, twist in motions:
            if (entry, twist) in checked:
                continue
            checked.add((entry, twist))
            stop = _stopping_sweep(pose, entry, twist, self.limits, grid, dt)
            if trace is not None:
                trace.checks[name] = stop
            if stop.cause:
                if trace is not None:
                    trace.trigger = name
                return self._hard_stop(stop.distance_m, f"CLOSE_OBSTACLE {name} braking sweep: {stop.cause}")
        return output, ""


def intersect(a, b):
    """Convex separating axis test. Contact counts as a collision."""
    for polygon in (a, b):
        for i, p in enumerate(polygon):
            q = polygon[(i + 1) % len(polygon)]
            axis = (-(q[1] - p[1]), q[0] - p[0])
            pa = [x * axis[0] + y * axis[1] for x, y in a]
            pb = [x * axis[0] + y * axis[1] for x, y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def _grid_footprint(pose, footprint, grid):
    x, y, yaw = pose
    ox, oy, oa = grid['origin']
    ca, sa = math.cos(oa), math.sin(oa)
    scale = 1. / grid['resolution']
    gx, gy = (ca*(x-ox) + sa*(y-oy))*scale, (-sa*(x-ox) + ca*(y-oy))*scale
    c, s = math.cos(yaw-oa)*scale, math.sin(yaw-oa)*scale
    return [(gx + c*px - s*py, gy + s*px + c*py) for px, py in footprint]


def _cross(a, b, p):
    return (b[0]-a[0]) * (p[1]-a[1]) - (b[1]-a[1]) * (p[0]-a[0])


def _hull(points):
    """Counterclockwise convex hull of the corner tangent enclosures."""
    vertices = sorted(set(points))
    def half(sequence):
        chain = []
        for p in sequence:
            while len(chain) >= 2 and _cross(chain[-2], chain[-1], p) <= 0.:
                chain.pop()
            chain.append(p)
        return chain[:-1]
    return half(vertices) + half(reversed(vertices))


LOCAL_EVIDENCE_RADIUS_M = .50


class _FreeObservation:
    """Measured evidence in the mapper's half-metre near field at one scan."""
    def __init__(self, grid, stamp, received, laser_xy, base_pose, footprint, alignment, offset):
        self.offset = offset
        self.stamp, self.received, self.alignment = stamp, received, alignment
        self.sequence = grid['sequence']
        self.laser = _grid_footprint((*laser_xy, 0.), [(0., 0.)], grid)[0]
        r = LOCAL_EVIDENCE_RADIUS_M / grid['resolution']
        self.radius_sq = r*r
        self.free = set()
        self.blockers = []
        body = _grid_footprint(base_pose, footprint, grid)
        if _cross(*body[:3]) < 0:
            body.reverse()
        self.overlaps = _cell_overlap_test(body)
        # The minimum edge projection over the entire unit square is at a corner.
        halfplanes = []
        for a, b in zip(body, body[1:]+body[:1]):
            nx, ny = a[1]-b[1], b[0]-a[0]
            bound = nx*a[0]+ny*a[1]-min(0., nx)-min(0., ny)
            halfplanes.append((nx, ny, bound))
        lx, ly = self.laser
        w, h = grid['width'], grid['height']
        if not 0 <= lx < w or not 0 <= ly < h:
            self.radius_sq = -1.
            return
        for y in range(max(0, math.floor(ly-r)-1), min(h, math.ceil(ly+r)+1)):
            for x in range(max(0, math.floor(lx-r)-1), min(w, math.ceil(lx+r)+1)):
                k = y*w+x
                value = grid['data'][k]
                if value > 0:
                    self.blockers.append((x, y))
                elif value == 0 and self.near(x, y):
                    # The mapper also labels fully covered body-interior cells free.
                    # Only an external measured traversal can clear a straddling cell.
                    if any(nx*x+ny*y < bound-1e-9 for nx, ny, bound in halfplanes):
                        self.free.add(k)

    def near(self, x, y):
        dx = abs(x+.5-self.laser[0])+.5
        dy = abs(y+.5-self.laser[1])+.5
        return dx*dx + dy*dy <= self.radius_sq

    def occluded(self, x, y):
        lx, ly = self.laser
        blockers = [(i,j) for i,j in self.blockers if i <= max(lx,x+1) and i+1 >= min(lx,x)
                    and j <= max(ly,y+1) and j+1 >= min(ly,y)]
        if not blockers:
            return False
        cone = _hull([self.laser, *_cell_corners(x, y)])
        return any(intersect(cone, _cell_corners(i, j)) for i, j in blockers)


def _cell_corners(x, y):
    return ((x,y), (x+1,y), (x+1,y+1), (x,y+1))


def _alignment_shift(first, second, laser_xy):
    """Maximum change of a near-field point under two map <- odom transforms."""
    def in_odom(transform):
        x, y, a = transform
        dx, dy = laser_xy[0]-x, laser_xy[1]-y
        return math.cos(a)*dx+math.sin(a)*dy, -math.sin(a)*dx+math.cos(a)*dy
    a, b = in_odom(first), in_odom(second)
    rotation_shift = 2*LOCAL_EVIDENCE_RADIUS_M*abs(math.sin((first[2]-second[2])/2))
    return math.hypot(a[0]-b[0], a[1]-b[1]) + rotation_shift


class LocalFreeSpaceMemory:
    """Finite, continuous scan history on one lattice, including whole-cell window shifts."""
    def __init__(self, ttl_s, footprint):
        self.ttl_s, self.footprint = ttl_s, footprint
        self.clear()

    def clear(self):
        self.scans, self.geometry, self.grid = (), None, None

    def observe(self, grid, stamp_s, received_s, laser_xy, base_pose, alignment=None):
        origin, res = grid['origin'], grid['resolution']
        offset = (0, 0)
        # Only axis-aligned windows on the same integer lattice share keys.
        # Every other origin keeps the original exact-geometry reset behavior.
        if not origin[2]:
            x, y = origin[0] / res, origin[1] / res
            if abs(x-round(x)) < 1e-9 and abs(y-round(y)) < 1e-9:
                offset, origin = (round(x), round(y)), None
        geometry = (grid.get('frame'), origin, res, grid['width'], grid['height'])
        scans = self.scans
        if scans:
            old = scans[-1]
            if (self.geometry != geometry or (grid['sequence']-old.sequence) % 2**32 != 1
                    or stamp_s <= old.stamp or received_s < old.received):
                scans = ()
        # A map-frame relocalization moves the entire old near field. Expire the
        # prefix whose alignment differs by more than one physical grid cell.
        first = len(scans)
        for old in reversed(scans):
            if stamp_s-old.stamp > self.ttl_s or received_s-old.received > self.ttl_s:
                break
            if (alignment is None) != (old.alignment is None) or (alignment is not None and
                    _alignment_shift(old.alignment, alignment, laser_xy) > grid['resolution']):
                break
            first -= 1
        current = _FreeObservation(grid, stamp_s, received_s, laser_xy, base_pose, self.footprint, alignment, offset)
        self.scans, self.geometry, self.grid = scans[first:]+(current,), geometry, grid

    def view(self, grid, now_stamp_s, now_received_s):
        scans = self.scans if self.grid is grid and self.ttl_s > 0 else ()
        recent = tuple(s for s in scans if 0 <= now_stamp_s-s.stamp <= self.ttl_s and
                       0 <= now_received_s-s.received <= self.ttl_s)
        if recent and recent[-1] is not scans[-1]:
            recent = ()  # Never bridge across a future-dated current observation.
        return _LocalFreeView(grid, recent, self.ttl_s)


class _LocalFreeView:
    def __init__(self, grid, scans, ttl_s):
        self.grid, self.scans, self.ttl_s = grid, scans, ttl_s
        self.cache = {}
        self.oldest_used = None

    def __getitem__(self, k):
        value = self.grid['data'][k]
        # A neutral observation already obstructs older lines of sight in
        # _FreeObservation. Never borrow for the return itself either.
        if 0 < value < 100:
            return -1
        if value >= 0:
            return value
        if k not in self.cache:
            self.cache[k] = self._evidence(k)
        return 0 if self.cache[k] == 'measured_free' else value

    def _evidence(self, k):
        if not self.scans:
            return 'no_recent_free'
        width = self.grid['width']
        # Resolve intermittent sampling at the vehicle boundary only. A missing
        # sector outside the current footprint must still stop a braking sweep.
        if not self.scans[-1].overlaps(k % width, k // width):
            return 'outside_body'
        dx, dy = self.scans[-1].offset
        gx, gy = k % width + dx, k // width + dy
        # A measured endpoint anywhere on the intervening view invalidates
        # older evidence. A later real traversal can establish it afresh.
        for i in range(len(self.scans)-1, -1, -1):
            scan = self.scans[i]
            x, y = gx - scan.offset[0], gy - scan.offset[1]
            if not (0 <= x < width and 0 <= y < self.grid['height'] and scan.near(x, y)):
                return 'outside_near_range'
            if y*width + x in scan.free:
                if any(s.occluded(gx - s.offset[0], gy - s.offset[1]) for s in self.scans[i:]):
                    return 'occluded'
                if self.oldest_used is None or scan.stamp < self.oldest_used.stamp:
                    self.oldest_used = scan
                return 'measured_free'
        return 'no_recent_free'

    def reason(self, k):
        if 0 < self.grid['data'][k] < 100:
            return 'unconfirmed'
        if self.grid['data'][k] >= 0:
            return 'current_observed'
        self[k]
        return self.cache[k]

    def valid_at(self, stamp_s, received_s):
        old = self.oldest_used
        return old is None or (0 <= stamp_s-old.stamp <= self.ttl_s and
                               0 <= received_s-old.received <= self.ttl_s)


def _outside_edge(polygon, a, b):
    """Clip to the exterior half-plane of one counterclockwise body edge."""
    # Both the input and the cut are in grid-cell units. The tolerance only
    # suppresses roundoff when a shared edge is represented two ways.
    distances = [-_cross(a, b, p) for p in polygon]
    if max(distances) <= 1e-10:
        return []
    result = []
    for i, p in enumerate(polygon):
        previous, current = distances[i-1], distances[i]
        q = polygon[i-1]
        if (current > 0.) != (previous > 0.):
            fraction = previous / (previous - current)
            result.append((q[0] + fraction*(p[0]-q[0]), q[1] + fraction*(p[1]-q[1])))
        if current > 0.:
            result.append(p)
    return result


def _entering_faces(first, directions, enclosure):
    """Bound just the moving boundary that can admit previously exterior points."""
    for i, b in enumerate(first):
        a = first[i-1]
        # Outward normal speed is affine along a rigid edge. Interpolating its
        # two endpoint maxima bounds it for all twists in this interval.
        v = max(-_cross(a, b, d[i-1]) for d in directions)
        w = max(-_cross(a, b, d[i]) for d in directions)
        if max(v, w) <= 0.:
            continue
        section = []
        for points in enclosure:
            p, q = points[i-1], points[i]
            if min(v, w) < 0.:
                fraction = v / (v-w)
                cut = (p[0]+fraction*(q[0]-p[0]), p[1]+fraction*(q[1]-p[1]))
                if v < 0.:
                    p = cut
                else:
                    q = cut
            section.extend((p, q))
        yield _hull(section)


def _variable_step(first, before, footprint, grid, duration, twists):
    # A point has body velocity u = (v - w*y, lateral + w*x). For |angle| < pi/2,
    # R(angle)u = cos(angle)*(u + tan(angle)*J*u), with J the 90 degree rotation.
    # Its integral lies in the hull of zero and the extremes of twist and tangent,
    # scaled by duration. This also covers each intermediate mean-twist arc.
    angle = before[2]-grid['origin'][2]
    scale = duration/grid['resolution']
    c, s = math.cos(angle)*scale, math.sin(angle)*scale
    turn = [t[2]*duration for t in twists] + [0.]
    slopes = {math.tan(min(turn)), math.tan(max(turn))}
    directions, envelope = [], [first]
    for v, l, w in twists:
        if v == l == w == 0.:
            continue  # The zero displacement is already in first.
        speed = [(v-w*y, l+w*x) for x, y in footprint]
        delta = [(c*dx-s*dy, s*dx+c*dy) for dx, dy in speed]
        directions.append([(x+dx, y+dy) for (x, y), (dx, dy) in zip(first, delta)])
        for k in slopes:
            envelope.append([(x+dx-k*dy, y+dy+k*dx) for (x, y), (dx, dy) in zip(first, delta)])
    return directions, envelope


def _new_caps(sections, original):
    return [_cell_overlap_test(cut) for section in sections for i, p in enumerate(original)
            for cut in [_outside_edge(section, original[i-1], p)] if cut]


def _grid_blockage(polygon, grid, threshold, unknown, outside_is_blocked=True, original=None, faces=None):
    """Occupied cells block the entire body, unknown cells block newly swept area."""
    xmin, xmax = min(x for x, _ in polygon), max(x for x, _ in polygon)
    ymin, ymax = min(y for _, y in polygon), max(y for _, y in polygon)
    w, h = grid['width'], grid['height']
    if outside_is_blocked and (xmin < 0 or ymin < 0 or xmax >= w or ymax >= h):
        return "out_of_bounds"
    # A cell whose right/top edge touches a minimum bound counts as contact.
    x0, x1 = max(math.ceil(xmin)-1, 0), min(math.floor(xmax), w-1)
    y0, y1 = max(math.ceil(ymin)-1, 0), min(math.floor(ymax), h-1)
    caps = None
    for iy in range(y0, y1+1):
        for ix in range(x0, x1+1):
            value = grid['data'][iy*w + ix]
            if value < threshold and (not unknown or value >= 0):
                continue
            cell = [(ix, iy), (ix+1, iy), (ix+1, iy+1), (ix, iy+1)]
            if value >= threshold or original is None:
                if intersect(polygon, cell):
                    if grid.get("trace") is not None:
                        grid["trace"].collision_cell = (ix, iy, value)
                    return "occupied" if value >= threshold else "unknown"
                continue
            if caps is None:
                caps = _new_caps((polygon,), original)
            if not any(overlaps(ix, iy) for overlaps in caps):
                continue
            if faces is not None:
                # Only the unknown-space query needs a tighter bound on newly entered
                # space. Occupied cells still use the whole swept footprint above.
                caps = _new_caps(faces, original)
                faces = None
                if not any(overlaps(ix, iy) for overlaps in caps):
                    continue
            if grid.get("trace") is not None:
                grid["trace"].collision_cell = (ix, iy, value)
            return "unknown"
    return ""


def _cell_overlap_test(polygon):
    # A cell newly enters unknown space only if the interiors overlap.
    # Precompute vertex projections once for all map cells under this cap.
    tol = 1e-10
    xmin = min(p[0] for p in polygon)
    xmax = max(p[0] for p in polygon)
    ymin = min(p[1] for p in polygon)
    ymax = max(p[1] for p in polygon)
    normals = []
    for i, b in enumerate(polygon):
        a = polygon[i-1]
        nx, ny = a[1]-b[1], b[0]-a[0]
        # Clipping at a shared vertex can emit two copies a few ulps apart.
        # Such an edge has no reliable separating axis at this tolerance.
        length = math.hypot(nx, ny)
        if length > tol:
            # Maximum cell projection = n·(x,y) + max(0,nx) + max(0,ny).
            cut = nx*a[0] + ny*a[1] - max(0.,nx) - max(0.,ny)
            normals.append((nx, ny, cut + tol*length))

    def overlaps(x, y):
        if xmax <= x+tol or xmin >= x+1-tol or ymax <= y+tol or ymin >= y+1-tol:
            return False
        return all(nx*x + ny*y > cut for nx, ny, cut in normals)

    return overlaps


def _footprint_blockage(pose, footprint, grid, threshold, unknown, outside_is_blocked=True):
    return _grid_blockage(_grid_footprint(pose, footprint, grid), grid, threshold, unknown,
                          outside_is_blocked)


def footprint_clear(pose, footprint, grid, threshold=100, unknown=True, outside_is_blocked=True):
    return not _footprint_blockage(pose, footprint, grid, threshold, unknown, outside_is_blocked)


def body_twist_between(start, end, dt):
    """Estimate a constant body-frame planar twist between consecutive LIO poses."""
    angle = end[2] - start[2]
    angle = math.atan2(math.sin(angle), math.cos(angle))
    half = .5 * angle
    mid_yaw = start[2] + half
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(mid_yaw), math.sin(mid_yaw)
    duration = dt * (math.sin(half) / half if abs(half) > 1e-9 else 1.)
    return (c*dx + s*dy) / duration, (c*dy - s*dx) / duration, angle / dt


def _advance(pose, forward, lateral, angle):
    """Apply a constant body-frame twist integrated over one interval."""
    x, y, yaw = pose
    c, s = math.cos(yaw + angle / 2), math.sin(yaw + angle / 2)
    half = angle / 2
    sinc = math.sin(half) / half if half else 1.
    return (x + sinc * (c * forward - s * lateral),
            y + sinc * (s * forward + c * lateral), yaw + angle)


def _sweep_steps(horizon, edge_speed, resolution, max_step=.1):
    step = min(max_step, resolution / (2 * edge_speed)) if edge_speed else max_step
    return max(1, math.ceil(horizon / step))


def _stopping_sweep(pose, entry, twist, limits, grid, dt):
    linear, lateral, angular = twist
    speed = math.hypot(linear, lateral)
    linear_stop = speed / limits.linear_braking_mps2
    # This uses the existing angular acceleration as an offline braking proxy.
    angular_stop = abs(angular) / limits.angular_acceleration_rps2
    # Allow one more publish interval before a newly unsafe command is seen.
    reaction = limits.guard_reaction_sec + dt if speed or angular else 0.
    horizon = reaction + max(linear_stop, angular_stop)
    extent = max(math.hypot(*point) for point in limits.footprint)
    edge_speed = max(math.hypot(*motion[:2]) + abs(motion[2]) * extent for motion in (entry, twist))
    steps = _sweep_steps(horizon, edge_speed, grid["resolution"], max_step=.05)
    step = horizon / steps
    vx_delta, vy_delta, yaw_delta = (start - goal for start, goal in zip(entry, twist))

    def travel_time(t, stop):
        if t <= reaction:
            return t
        braking = min(t - reaction, stop)
        return reaction + braking * (1. - .5 * braking / stop) if stop else reaction

    def lead_time(t):
        # Integrate the linear change from measured to executable twist during reaction.
        t = min(t, reaction)
        return t * (1. - .5 * t / reaction) if reaction else 0.

    def sample(index, after):
        start, distance = samples[index]
        before = index * step
        linear_time = travel_time(after, linear_stop) - travel_time(before, linear_stop)
        angular_time = travel_time(after, angular_stop) - travel_time(before, angular_stop)
        lead = lead_time(after) - lead_time(before)
        forward = linear * linear_time + vx_delta * lead
        side = lateral * linear_time + vy_delta * lead
        return (_advance(start, forward, side, angular * angular_time + yaw_delta * lead),
                distance + math.hypot(forward, side))

    # Integrate each axis to its own stop time, preserving yaw travel after
    # translation stops and vice versa. Within one sample use its mean twist.
    samples = [(pose, 0.)]
    for index in range(steps):
        samples.append(sample(index, (index + 1) * step))

    def sample_at(t):
        if not step or t >= horizon:
            return samples[-1]
        index = min(steps - 1, int(t / step))
        return sample(index, t)

    def pose_at(t):
        return sample_at(t)[0]

    def velocity(t):
        if t < reaction:
            return tuple(a+(b-a)*(t/reaction) for a, b in zip(entry, twist))
        elapsed = t-reaction
        v = max(0., 1.-elapsed/linear_stop) if linear_stop else 0.
        w = max(0., 1.-elapsed/angular_stop) if angular_stop else 0.
        return linear*v, lateral*v, angular*w

    # The speed law is piecewise linear, with independent translation and yaw stops.
    breaks = reaction, reaction+linear_stop, reaction+angular_stop
    def changes(a, b):
        # With no curvature change, even a varying speed follows the same segment.
        if entry == twist and (b <= reaction or not angular or not speed):
            return ()
        if a >= reaction+min(linear_stop, angular_stop):
            return ()
        samples = {velocity(a), velocity(b)}
        samples.update(velocity(t) for t in breaks if a < t < b)
        return samples if len(samples) > 1 else ()

    collision, cause, end = _first_collision(pose_at, limits.footprint, grid, horizon, steps,
                                              current_body_known=True, changes=changes)
    distance = math.inf if collision is None else sample_at(collision)[1]
    budget = samples[-1][1]
    turns = angular or entry[2]
    translates = speed or any(entry[:2])
    motion = ("arc" if turns else "straight") if translates else ("rotation" if turns else "stationary")
    return SweepTrace(motion, twist, distance, budget, cause, horizon, pose_at, end)


def _sweep_blockage(pose_at, footprint, grid, threshold, unknown, original, changes, begin, end):
    """Keep recursive subdivision outside the closure that holds the current map."""
    before, after = pose_at(begin), pose_at(end)
    first = _grid_footprint(before, footprint, grid)
    last = _grid_footprint(after, footprint, grid)
    turn = after[2] - before[2]
    twists = changes(begin, end) if changes else ()
    if abs(turn) > math.pi/2 or any(abs(w)*(end-begin) >= math.pi/2 for _, _, w in twists):
        mid = (begin+end)*.5
        args = pose_at, footprint, grid, threshold, unknown, original, changes
        return _sweep_blockage(*args, begin, mid) or _sweep_blockage(*args, mid, end)
    tangents = []
    if turn:
        k = .5 * math.tan(turn/2)
        for a, b in zip(first, last):
            tangents.append(((a[0]+b[0])*.5 + k*(b[1]-a[1]),
                             (a[1]+b[1])*.5 - k*(b[0]-a[0])))
    faces = None
    bounds = first + last + tangents
    if twists:
        directions, envelope = _variable_step(first, before, footprint, grid, end-begin, twists)
        bounds.extend(p for section in envelope[1:] for p in section)
        faces = _entering_faces(first, directions, envelope)
    elif turn and original is not None:
        # Constant twist. Tangent displacement is proportional to corner velocity.
        faces = _entering_faces(first, [tangents], (first, tangents, last))
    swept = _hull(bounds)
    return _grid_blockage(swept, grid, threshold, unknown, original=original, faces=faces)


def _first_collision(pose_at, footprint, grid, horizon, steps, threshold=100, unknown=True,
                     current_body_known=False, changes=None):
    start = pose_at(0.)
    initial = _grid_footprint(start, footprint, grid)
    if _cross(initial[0], initial[1], initial[2]) < 0:
        footprint = tuple(reversed(footprint))
        initial.reverse()

    def blockage(begin, end):
        return _sweep_blockage(pose_at, footprint, grid, threshold, unknown,
                               initial if current_body_known else None, changes, begin, end)

    cause = _grid_blockage(initial, grid, threshold, unknown and not current_body_known)
    if cause:
        return 0., cause, 0.
    if horizon == 0.:
        return None, "", 0.
    # The velocity envelope can certify entire intervals. Subdivide an uncertain
    # one down to the same time steps used to integrate the braking law.
    index, previous = 0, 0.
    while index < steps:
        step = steps if changes else index+1
        while True:
            t = horizon * step / steps
            cause = blockage(previous, t)
            if not cause or step == index+1:
                break
            step = (index+step)//2
            if grid.get("trace") is not None:
                grid["trace"].collision_cell = ()
        if cause:
            for _ in range(7):
                middle = (previous + t) / 2
                earlier_cause = blockage(previous, middle)
                if earlier_cause:
                    t = middle
                    cause = earlier_cause
                else:
                    previous = middle
            return previous, cause, t
        index, previous = step, t
    return None, "", horizon


def swept_collision_time(pose, v, w, footprint, grid, horizon, threshold=100, unknown=True,
                         lateral=0.):
    """Return a conservative time to first footprint collision, or None."""
    extent = max(math.hypot(*point) for point in footprint)
    edge_speed = math.hypot(v, lateral) + abs(w) * extent
    if abs(w) >= 1e-9:
        # A constant body-frame twist revisits the same poses every revolution.
        horizon = min(horizon, math.tau / abs(w))
    steps = _sweep_steps(horizon, edge_speed, grid["resolution"])
    angular = w if abs(w) >= 1e-9 else 0.
    return _first_collision(lambda t: _advance(pose, v * t, lateral * t, angular * t), footprint,
                            grid, horizon, steps, threshold, unknown)[0]


def swept_clear(pose, v, w, footprint, grid, horizon, threshold=100, unknown=True,
                lateral=0.):
    return swept_collision_time(pose, v, w, footprint, grid, horizon, threshold, unknown,
                               lateral=lateral) is None
