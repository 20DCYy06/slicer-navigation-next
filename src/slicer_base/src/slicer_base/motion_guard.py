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
                              ("soft_decel_mps2", .30),
                              ("guard_reaction_sec", .25),
                              ("guard_hard_stop_m", .40)):
            value = float(settings.get(name, default))
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
            setattr(self, name, value)
        self.guard_soft_stop_m = float(settings.get("guard_soft_stop_m", self.guard_hard_stop_m))
        if not math.isfinite(self.guard_soft_stop_m) or self.guard_soft_stop_m < self.guard_hard_stop_m:
            raise ValueError("guard_soft_stop_m must be finite and >= guard_hard_stop_m")
        self.guard_release_margin_m = float(settings.get("guard_release_margin_m", 0.))
        self.guard_release_distance_m = self.guard_hard_stop_m + self.guard_release_margin_m
        if (not math.isfinite(self.guard_release_margin_m) or self.guard_release_margin_m < 0.
                or self.guard_release_distance_m > self.guard_soft_stop_m):
            raise ValueError("Guard release distance must lie between hard stop and soft stop")
        self.guard_soft_frames = settings.get("guard_soft_frames", 2)
        if type(self.guard_soft_frames) is not int or self.guard_soft_frames not in (2, 3):
            raise ValueError("guard_soft_frames must be 2 or 3")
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
        return (max(previous[0] - linear_step, min(previous[0] + linear_step, linear)),
                max(previous[1] - angular_step, min(previous[1] + angular_step, angular)))

    def horizon(self, twist, timeout):
        linear, lateral, angular = twist
        return max(.8, math.hypot(linear, lateral) / self.linear_braking_mps2 + timeout,
                   abs(angular) / self.angular_acceleration_rps2 + timeout)

    def guard_lookahead(self, speed):
        return (self.guard_soft_stop_m + speed ** 2 / (2 * self.soft_decel_mps2)
                + speed * self.guard_reaction_sec)

    def braking_distance(self, speed):
        return speed ** 2 / (2 * self.linear_braking_mps2) + speed * self.guard_reaction_sec

    def braking_speed(self, distance, deceleration=None):
        # Invert v² / (2a) + v * reaction_time for either braking rate.
        if deceleration is None:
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
    clearance_m: float
    turn_horizon_s: float
    pose_at: Callable
    end: float


@dataclass
class GuardTrace:
    checks: dict = field(default_factory=dict)
    trigger: str = ""
    hard_distance_m: float = math.nan
    blocked_frames: int = 0
    frame: str = ""
    grid_stamp: object = None
    elapsed_ms: float = math.nan
    phase: str = "skipped"


class MotionGuard:
    def __init__(self, limits):
        self.limits = limits
        self.obstacle_stop = False
        self.reset()

    def reset(self):
        self.grid_stamp = None
        self.blocked_frames = 0

    def sensor_stale(self, reason):
        self.reset()
        return ZERO, f"HARD_STOP SENSOR_STALE d_free=n/a cap=0.000 m/s ({reason})"

    def _hard_stop(self, distance, reason):
        self.reset()
        return ZERO, f"HARD_STOP d_free={distance:.3f} m cap=0.000 m/s ({reason})"

    def _clearance(self, pose, twist, grid, hard_distance, sweeps=None):
        linear, lateral, angular = twist
        speed = math.hypot(linear, lateral)
        margin = 0.
        if not speed:
            # Keep the existing angular stop horizon for turns in place.
            horizon = self.limits.horizon(twist, .5) if angular else 0.
            # A turn has no linear advance to compare against the margin.
            # Check the edge gap over the same angular sweep.
            margin = hard_distance if angular and self.limits.guard_release_margin_m else 0.
            scale = 1.
        else:
            distance = max(self.limits.guard_lookahead(speed), self.limits.braking_distance(speed))
            # Parameterize by arc length, or by angle if a tight turn completes a
            # revolution within the horizon. Neither divides distance by tiny speeds.
            if abs(angular) * distance > math.tau * speed:
                scale, horizon = abs(angular), math.tau
            else:
                scale, horizon = speed, distance
        v, vy, w = linear / scale, lateral / scale, angular / scale
        collision, cause, end, pose_at = _swept_collision(
            pose, v, w, self.limits.footprint, grid, horizon, lateral=vy, clearance=margin)
        distance = math.inf if collision is None else collision * (speed / scale)
        if sweeps is not None:
            if speed:
                motion = "arc" if abs(w) >= 1e-9 else "straight"
            else:
                motion = "rotation" if abs(w) >= 1e-9 else "stationary"
            sweeps[twist] = SweepTrace(motion, twist, distance, self.limits.braking_distance(speed),
                                       cause, margin, horizon if motion == "rotation" else math.nan,
                                       pose_at, end)
        return distance

    def command(self, requested, previous, dt, pose, observed, grid, grid_stamp, trace=None):
        if requested == previous == ZERO:
            self.reset()
            return ZERO, ""
        if grid is None or grid_stamp is None or pose is None or observed is None:
            return self.sensor_stale("Guard requires fresh local costmap, base TF and LIO")

        requested = self.limits.clip(requested)
        output = self.limits.output(requested, previous, dt)
        requested_twist = requested[0], 0., requested[1]
        output_twist = output[0], 0., output[1]
        hard_distance = (self.limits.guard_release_distance_m if self.obstacle_stop
                         else self.limits.guard_hard_stop_m)
        clearances = {}
        sweeps = None if trace is None else {}
        if trace is not None:
            trace.hard_distance_m = hard_distance
        for name, twist in (("observed", observed), ("requested", requested_twist), ("output", output_twist)):
            if twist not in clearances:
                clearances[twist] = self._clearance(pose, twist, grid, hard_distance, sweeps)
            distance = clearances[twist]
            if trace is not None:
                trace.checks[name] = sweeps[twist]
            if distance <= hard_distance:
                self.obstacle_stop = True
                if trace is not None:
                    trace.trigger = name
                return self._hard_stop(distance, f"CLOSE_OBSTACLE {name} footprint")
            if name == "observed" and distance <= self.limits.braking_distance(math.hypot(*observed[:2])):
                if trace is not None:
                    trace.trigger = name
                return self._hard_stop(distance, "observed motion exceeds physical braking budget")

        self.obstacle_stop = False
        distance = min((clearance for twist, clearance in clearances.items()
                        if clearance <= self.limits.guard_lookahead(math.hypot(*twist[:2]))),
                       default=math.inf)
        if math.isinf(distance):
            self.blocked_frames = 0
        elif self.grid_stamp is None or grid_stamp > self.grid_stamp:
            self.blocked_frames = min(self.blocked_frames + 1, self.limits.guard_soft_frames)
        self.grid_stamp = grid_stamp
        if trace is not None:
            trace.blocked_frames = self.blocked_frames

        speed = abs(output[0])
        target = speed
        reason = ""
        if self.blocked_frames >= self.limits.guard_soft_frames:
            deceleration = self.limits.soft_decel_mps2
            cap = self.limits.braking_speed(max(0., distance - self.limits.guard_soft_stop_m), deceleration)
            target = min(target, max(cap, abs(previous[0]) - deceleration * dt))
            if target < speed:
                if trace is not None:
                    trace.trigger = next(name for name, sweep in trace.checks.items()
                                         if sweep.distance_m == distance
                                         and distance <= self.limits.guard_lookahead(math.hypot(*sweep.twist[:2])))
                reason = f"SOFT_CAP d_free={distance:.3f} m cap={cap:.3f} m/s (APPROACH_OBSTACLE)"

        # A high command is not observed motion. Bound the candidate even on one
        # map frame when publishing it would exceed the known braking budget.
        output_distance = clearances[output_twist]
        physical_cap = self.limits.braking_speed(output_distance)
        if target > physical_cap:
            target = physical_cap
            if trace is not None:
                trace.trigger = "output"
            reason = (f"SOFT_CAP d_free={output_distance:.3f} m cap={physical_cap:.3f} m/s "
                      "(physical braking budget)")
        if target < speed:
            # Keep the checked curvature when reducing linear speed.
            output = (target / speed * output[0], target / speed * output[1])
        return output, reason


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


def within_clearance(a, b, distance):
    """Test the distance between disjoint polygons in grid coordinates."""
    for polygon, other in ((a, b), (b, a)):
        for i, (x, y) in enumerate(polygon):
            nx, ny = polygon[(i + 1) % len(polygon)]
            dx, dy = nx - x, ny - y
            length_sq = dx * dx + dy * dy
            for px, py in other:
                t = max(0., min(1., ((px - x) * dx + (py - y) * dy) / length_sq))
                if (px - x - t * dx) ** 2 + (py - y - t * dy) ** 2 <= distance ** 2:
                    return True
    return False


def _footprint_blockage(pose, footprint, grid, threshold, unknown, outside_is_blocked=True,
                        clearance=0.):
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
    margin = clearance / grid['resolution']
    x0, x1 = math.floor(min(p[0] for p in polygon) - margin), math.floor(max(p[0] for p in polygon) + margin)
    y0, y1 = math.floor(min(p[1] for p in polygon) - margin), math.floor(max(p[1] for p in polygon) + margin)
    if outside_is_blocked and (x0 < 0 or y0 < 0 or x1 >= grid['width'] or y1 >= grid['height']):
        return "out_of_bounds"
    for iy in range(max(y0, 0), min(y1 + 1, grid['height'])):
        for ix in range(max(x0, 0), min(x1 + 1, grid['width'])):
            value = grid['data'][iy * grid['width'] + ix]
            if value >= threshold or (value < 0 and unknown):
                cell = [(ix, iy), (ix + 1, iy), (ix + 1, iy + 1), (ix, iy + 1)]
                if intersect(polygon, cell) or (margin and within_clearance(polygon, cell, margin)):
                    return "occupied" if value >= threshold else "unknown"
    return ""


def footprint_clear(pose, footprint, grid, threshold=100, unknown=True, outside_is_blocked=True,
                    clearance=0.):
    return not _footprint_blockage(pose, footprint, grid, threshold, unknown, outside_is_blocked,
                                   clearance)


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


def _swept_collision(pose, v, w, footprint, grid, horizon, threshold=100, unknown=True,
                     lateral=0., clearance=0.):
    extent = max(math.hypot(*point) for point in footprint)
    edge_speed = math.hypot(v, lateral) + abs(w) * extent
    turning = abs(w) >= 1e-9
    if turning:
        # A constant body-frame twist revisits the same poses every revolution.
        horizon = min(horizon, math.tau / abs(w))
    # Bound both translation and motion of the rotating edge to half a cell.
    dt = min(.1, grid["resolution"] / (2 * edge_speed)) if edge_speed else .1
    steps = max(1, math.ceil(horizon / dt))
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)

    def pose_at(t):
        if turning:
            end_yaw = yaw + w * t
            dsin = math.sin(end_yaw) - s
            dcos = math.cos(end_yaw) - c
            return (x + (v * dsin + lateral * dcos) / w,
                    y + (lateral * dsin - v * dcos) / w, end_yaw)
        return (x + t * (v * c - lateral * s), y + t * (v * s + lateral * c), yaw)

    def blockage(t):
        return _footprint_blockage(pose_at(t), footprint, grid, threshold, unknown, clearance=clearance)

    cause = blockage(0.)
    if cause:
        return 0., cause, 0., pose_at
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
            return previous, cause, t, pose_at
        previous = t
    return None, "", horizon, pose_at


def swept_collision_time(pose, v, w, footprint, grid, horizon, threshold=100, unknown=True,
                         lateral=0., clearance=0.):
    """Return a conservative time to first footprint collision, or None."""
    return _swept_collision(pose, v, w, footprint, grid, horizon, threshold, unknown,
                            lateral, clearance)[0]


def swept_clear(pose, v, w, footprint, grid, horizon, threshold=100, unknown=True,
                lateral=0.):
    return swept_collision_time(pose, v, w, footprint, grid, horizon, threshold, unknown,
                               lateral=lateral) is None
