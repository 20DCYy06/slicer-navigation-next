"""Track the odom path driven during RTK preparation and reverse along it."""

import math

from slicer_base.motion_guard import swept_clear


DEFAULT_RETURN_MIN_CLEARANCE_M = .40


def return_min_clearance_m(motion):
    # Older field motion overrides used a top-level key for the same RTK sweep.
    legacy = motion.get("guard_hard_stop_m", DEFAULT_RETURN_MIN_CLEARANCE_M)
    value = float(motion.get("rtk_return", {}).get("min_clearance_m", legacy))
    if not math.isfinite(value) or value <= 0.:
        raise ValueError("rtk_return/min_clearance_m must be finite and positive")
    return value


class OdomTrace:
    """Keep the actual path in the same frame as the rolling local costmap."""

    def __init__(self, stamp, pose):
        self.start = pose
        self.points = [pose[:2]]
        self.stamp = stamp
        self.pose = pose

    def record(self, stamp, pose):
        if stamp <= self.stamp:
            return
        if (stamp - self.stamp).to_sec() > .5 or math.dist(self.pose[:2], pose[:2]) > .25:
            raise ValueError("Odometry gap in the recorded preparation path")
        self.stamp, self.pose = stamp, pose
        if math.dist(self.points[-1], pose[:2]) >= .08:
            self.points.append(pose[:2])


class AlignmentReturn:
    position_tolerance = .08
    approach_tolerance = .8 * position_tolerance
    yaw_tolerance = .12
    track_tolerance = .15
    lookahead = .35

    def __init__(self, trace, min_clearance_m=DEFAULT_RETURN_MIN_CLEARANCE_M):
        self.start = trace.start
        self.min_clearance_m = min_clearance_m
        points = list(trace.points)
        stop = trace.pose[:2]
        if math.dist(stop, points[-1]) > .005:
            if len(points) > 1:
                previous, last = points[-2:]
                forward = sum((end - near) * (near - far)
                              for end, near, far in zip(stop, last, previous))
                # The stop sample can retract along the last recorded leg.
                # Trim that leg to the measured stop instead of adding a backtrack.
                if forward <= 0.:
                    points.pop()
            if math.dist(stop, points[-1]) > .005:
                points.append(stop)
        self.points = tuple(reversed(points))
        self.remaining = [0.] * len(points)
        for index in range(len(points) - 2, -1, -1):
            self.remaining[index] = (self.remaining[index + 1]
                                     + math.dist(self.points[index], self.points[index + 1]))
        if self.remaining[0] <= self.position_tolerance:
            raise ValueError("No measured preparation path is available for return")
        self.segment = 0
        self.distance = self.remaining[0]

    def arrived(self, pose, *, approaching=False):
        tolerance = self.approach_tolerance if approaching else self.position_tolerance
        xy, yaw = self.errors(pose)
        return xy <= tolerance and yaw <= self.yaw_tolerance

    def errors(self, pose):
        return math.dist(pose[:2], self.start[:2]), abs(math.remainder(self.start[2] - pose[2], math.tau))

    def target(self, pose):
        x, y = pose[:2]
        # Advance only along consecutive recorded segments. A nearby point
        # from a different part of the path cannot skip an intervening turn.
        while True:
            index = self.segment
            a, b = self.points[index:index + 2]
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            progress = ((x - a[0]) * dx + (y - a[1]) * dy) / (length * length)
            progress = max(0., min(1., progress))
            projected = a[0] + progress * dx, a[1] + progress * dy
            if math.dist((x, y), projected) > self.track_tolerance:
                raise ValueError("The vehicle left the recorded preparation path")
            if progress < 1. or index == len(self.points) - 2:
                break
            self.segment += 1
        self.distance = (1. - progress) * length + self.remaining[index + 1]
        target_distance = max(0., self.distance - self.lookahead)
        for index in range(self.segment, len(self.points) - 1):
            if target_distance >= self.remaining[index + 1]:
                a, b = self.points[index:index + 2]
                t = (self.remaining[index] - target_distance) / (self.remaining[index] - self.remaining[index + 1])
                return a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])

    def command(self, pose, measured_speed, grid, limits, max_speed):
        start_distance = math.dist(pose[:2], self.start[:2])
        if start_distance <= self.approach_tolerance:
            self.distance = start_distance
            if self.arrived(pose) or measured_speed > .02:
                return 0., 0.
            angle = math.remainder(self.start[2] - pose[2], math.tau)
            angular = math.copysign(min(limits.max_angular_rps, .30, 1.5 * abs(angle)), angle)
            if not swept_clear(pose, 0., angular, limits.footprint, grid, abs(angle / angular)):
                raise ValueError("The local costmap blocks the turn at the calibration start")
            return 0., angular

        target_x, target_y = self.target(pose)
        dx, dy = target_x - pose[0], target_y - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        longitudinal, lateral = c * dx + s * dy, -s * dx + c * dy
        if longitudinal >= 0. or abs(lateral) > -longitudinal:
            raise ValueError("Cannot reverse along the recorded preparation path from the current heading")
        curvature = 2. * lateral / (dx * dx + dy * dy)
        remaining = max(self.distance, start_distance)
        if limits.braking_distance(measured_speed) > remaining:
            return 0., 0.
        speed = min(max_speed, limits.braking_speed(remaining - .02))
        if curvature:
            speed = min(speed, limits.max_angular_rps / abs(curvature))
        linear, angular = -speed, -speed * curvature
        clearance = max(self.min_clearance_m, limits.braking_distance(max(speed, measured_speed)))
        if not swept_clear(pose, -1., -curvature, limits.footprint, grid, clearance):
            raise ValueError("The local costmap blocks the reverse swept footprint")
        return linear, angular
