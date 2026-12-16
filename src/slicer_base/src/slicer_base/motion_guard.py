"""Swept-footprint geometry from ugv_slicer_control/navigation_core.py.

Source is slicer-ugv 34e599365da1f8a79b034d447649d0f43049754f.
"""

from dataclasses import dataclass, field
import math
from typing import Callable

from .velocity_mux import ZERO


class MotionLimits:
    def __init__(self, settings):
        names = ("max_linear_mps", "max_angular_rps", "linear_acceleration_mps2",
                 "angular_acceleration_rps2", "linear_braking_mps2")
        for name in names:
            value = float(settings[name])
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
            setattr(self, name, value)
        for name, default in (("normal_decel_mps2", self.linear_acceleration_mps2),
                              ("guard_reaction_sec", .25)):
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
                return self._hard_stop(stop.distance_m, f"CLOSE_OBSTACLE {name} braking sweep")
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


def _footprint_blockage(pose, footprint, grid, threshold, unknown, outside_is_blocked=True):
    """The grid uses a planar origin (x, y, yaw) and row-major occupancy data."""
    x, y, yaw = pose
    ox, oy, oa = grid['origin']
    ca, sa = math.cos(oa), math.sin(oa)
    c, s = math.cos(yaw), math.sin(yaw)
    polygon = []
    for px, py in footprint:
        wx, wy = x + c * px - s * py - ox, y + s * px + c * py - oy
        polygon.append(((ca * wx + sa * wy) / grid['resolution'],
                        (-sa * wx + ca * wy) / grid['resolution']))
    x0, x1 = math.floor(min(p[0] for p in polygon)), math.floor(max(p[0] for p in polygon))
    y0, y1 = math.floor(min(p[1] for p in polygon)), math.floor(max(p[1] for p in polygon))
    if outside_is_blocked and (x0 < 0 or y0 < 0 or x1 >= grid['width'] or y1 >= grid['height']):
        return "out_of_bounds"
    # Skip only a completely clear bounding box. Any unknown or high cost
    # still takes the exact signed cell / polygon test below.
    if unknown and threshold <= 128 and outside_is_blocked and 'unsigned' in grid:
        if int(grid['unsigned'][y0:y1 + 1, x0:x1 + 1].max()) < threshold:
            return ""
    for iy in range(max(y0, 0), min(y1 + 1, grid['height'])):
        for ix in range(max(x0, 0), min(x1 + 1, grid['width'])):
            value = grid['data'][iy * grid['width'] + ix]
            if value >= threshold or (value < 0 and unknown):
                cell = [(ix, iy), (ix + 1, iy), (ix + 1, iy + 1), (ix, iy + 1)]
                if intersect(polygon, cell):
                    return "occupied" if value >= threshold else "unknown"
    return ""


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


def _sweep_box_clear(samples, extent, grid):
    """A clear bounding box proves clearance. Any doubt uses the full sweep."""
    ox, oy, yaw = grid['origin']
    if yaw or 'unsigned' not in grid:
        return False
    # An integration step moves the centre by at most half a cell.
    # Include one cell to cover interpolation and rounding at boundaries.
    r = grid['resolution']
    margin = extent + r
    xs, ys, _ = zip(*(pose for pose, _ in samples))
    x0, x1 = math.floor((min(xs) - ox - margin) / r), math.floor((max(xs) - ox + margin) / r)
    y0, y1 = math.floor((min(ys) - oy - margin) / r), math.floor((max(ys) - oy + margin) / r)
    if x0 < 0 or y0 < 0 or x1 >= grid['width'] or y1 >= grid['height']:
        return False
    # This is a view of the signed map. Unknown (-1) is 255.
    return int(grid['unsigned'][y0:y1 + 1, x0:x1 + 1].max()) < 100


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

    if _sweep_box_clear(samples, extent, grid):
        collision, cause, end = None, "", horizon
    else:
        collision, cause, end = _first_collision(pose_at, limits.footprint, grid, horizon, steps)
    distance = math.inf if collision is None else sample_at(collision)[1]
    budget = samples[-1][1]
    turns = angular or entry[2]
    translates = speed or any(entry[:2])
    motion = ("arc" if turns else "straight") if translates else ("rotation" if turns else "stationary")
    return SweepTrace(motion, twist, distance, budget, cause, horizon, pose_at, end)


def _first_collision(pose_at, footprint, grid, horizon, steps, threshold=100, unknown=True):
    def blockage(t):
        return _footprint_blockage(pose_at(t), footprint, grid, threshold, unknown)

    cause = blockage(0.)
    if cause:
        return 0., cause, 0.
    previous = 0.
    for step in range(1, steps + 1):
        t = horizon * step / steps
        cause = blockage(t)
        if cause:
            for _ in range(7):
                middle = (previous + t) / 2
                earlier_cause = blockage(middle)
                if earlier_cause:
                    t = middle
                    cause = earlier_cause
                else:
                    previous = middle
            return previous, cause, t
        previous = t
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
