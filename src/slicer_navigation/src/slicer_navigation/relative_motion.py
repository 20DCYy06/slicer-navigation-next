"""Relative motion in the continuous odom frame, with a fixed acceptance pose."""

import math


class MotionPathError(ValueError):
    """The measured chassis pose is outside the requested relative path."""


def positive(value, name):
    value = float(value)
    if not math.isfinite(value) or value <= 0.:
        raise ValueError(f"{name} must be finite and positive")
    return value


def initial_path_yaw(points):
    """Use the first 15 cm of the path to avoid near-coincident grid points."""
    points = iter(points)
    start = next(points, None)
    if start is None or not all(math.isfinite(value) for value in start):
        return None
    yaw = None
    for x, y in points:
        if not math.isfinite(x) or not math.isfinite(y):
            return None
        dx, dy = x - start[0], y - start[1]
        distance = math.hypot(dx, dy)
        if distance >= .02:
            yaw = math.atan2(dy, dx)
        if distance >= .15:
            break
    return yaw


class _RelativeMotion:
    def __init__(self, stamp, pose, limits):
        if not math.isfinite(stamp) or not all(math.isfinite(value) for value in pose):
            raise ValueError("A finite odom sample is required at acceptance")
        self.limits = limits
        self.start = self.pose = tuple(pose)
        self.stamp = stamp
        self.sample_interval = 0.
        self.valid = True
        self.speed = math.nan

    def observe(self, stamp, pose):
        pose = tuple(pose)
        if not self.valid:
            raise ValueError("The relative motion odom reference is already invalid")
        if stamp == self.stamp and pose == self.pose:
            return
        gap = stamp - self.stamp
        if (not math.isfinite(gap) or not 0. < gap <= .5
                or not all(math.isfinite(value) for value in pose)):
            self._invalidate("Invalid odom sample, timestamp or gap")
        dyaw = math.remainder(pose[2] - self.pose[2], math.tau)
        # Allow small estimator noise on top of the kinematic bound. A larger
        # discontinuity cannot establish a measured motion from this origin.
        max_translation = .02 + 1.25 * self.limits.max_linear_mps * gap
        max_rotation = min(math.pi, .05 + 1.25 * self.limits.max_angular_rps * gap)
        if math.dist(self.pose[:2], pose[:2]) > max_translation or abs(dyaw) >= max_rotation:
            self._invalidate("Odom pose jumped outside the motion bounds")
        self._update(pose, dyaw, gap)
        self.stamp, self.pose, self.sample_interval = stamp, pose, gap

    def _invalidate(self, reason):
        self.valid = False
        self.speed = math.nan
        raise ValueError(reason)


class OpenLoopTurn(_RelativeMotion):
    """Fixed direction and rate, with the fused yaw deciding when to stop."""

    def __init__(self, stamp, pose, angle, limits, *, rate, tolerance):
        super().__init__(stamp, pose, limits)
        self.angle = angle
        self.tolerance = tolerance
        # For a short turn the acceleration and deceleration ramps alone
        # cover peak_rate**2 / angular_acceleration radians.
        peak_rate = math.sqrt(abs(angle) * limits.angular_acceleration_rps2)
        self.rate = min(rate, limits.max_angular_rps, peak_rate)
        self.direction = math.copysign(1., angle)
        self.turned = 0.
        self.speed = 0.
        self.stopping = False

    def _update(self, _pose, dyaw, gap):
        self.turned += dyaw
        self.speed = dyaw / gap

    def aligned(self):
        return self.valid and abs(self.angle - self.turned) <= self.tolerance

    def command(self, sample_age=0.):
        if not self.valid:
            self.stopping = True
        elif not self.stopping:
            # A delayed pose already understates progress. Predict only for
            # braking, never for the measured alignment check.
            forward_speed = max(0., self.direction * self.speed)
            brake_angle = forward_speed ** 2 / (2. * self.limits.angular_acceleration_rps2)
            remaining = self.direction * (self.angle - self.turned) - forward_speed * sample_age
            self.stopping = remaining <= max(self.tolerance / 2., brake_angle)
        return 0. if self.stopping else self.direction * self.rate


class BaseGo(_RelativeMotion):
    def __init__(self, stamp, pose, distance_m, max_speed_mps, limits, *,
                 position_tolerance_m=.03, lateral_tolerance_m=.06, yaw_tolerance_deg=5.):
        super().__init__(stamp, pose, limits)
        self.distance = distance_m
        self.max_speed = min(limits.max_linear_mps, positive(max_speed_mps, "max_speed_mps"))
        self.position_tolerance = positive(position_tolerance_m, "position_tolerance_m")
        self.lateral_tolerance = positive(lateral_tolerance_m, "lateral_tolerance_m")
        self.yaw_tolerance = math.radians(positive(yaw_tolerance_deg, "yaw_tolerance_deg"))
        self.direction = math.copysign(1., distance_m)
        self._c, self._s = math.cos(self.start[2]), math.sin(self.start[2])
        self._progress = self.lateral = self.yaw_error = 0.

    @property
    def progress(self):
        return self._progress if self.valid else math.nan

    @property
    def remaining(self):
        return self.distance - self.progress

    def _update(self, pose, _dyaw, gap):
        dx, dy = pose[0] - self.start[0], pose[1] - self.start[1]
        projection = dx * self._c + dy * self._s
        self.speed = (projection - self._progress) / gap
        self._progress = projection
        self.lateral = -dx * self._s + dy * self._c
        self.yaw_error = math.remainder(pose[2] - self.start[2], math.tau)

    def arrived(self):
        return (self.valid and abs(self.remaining) <= self.position_tolerance
                and abs(self.lateral) <= self.lateral_tolerance
                and abs(self.yaw_error) <= self.yaw_tolerance)

    def resume_after_stop(self):
        # Adjust the requested direction along the original accepted line.
        if abs(self.remaining) > self.position_tolerance:
            self.direction = math.copysign(1., self.remaining)

    def command(self):
        if not self.valid:
            raise ValueError("The relative motion odom reference is invalid")
        if self.arrived():
            return 0., 0.
        if abs(self.lateral) > self.lateral_tolerance:
            raise MotionPathError("BaseGo left the accepted straight path")
        if abs(self.remaining) <= self.position_tolerance:
            return 0., self._steer(-self.yaw_error)
        if self.direction * self.remaining < 0.:
            raise MotionPathError("BaseGo overshot the requested distance")
        if abs(self.yaw_error) >= math.pi / 2:
            raise MotionPathError("BaseGo heading no longer follows the accepted direction")
        speed = min(self.max_speed,
                    self.limits.braking_speed(abs(self.remaining) - self.position_tolerance / 2))
        # Reverse steering has the opposite sign for the same cross-track error.
        correction = math.atan2(-self.direction * self.lateral, .20)
        return self.direction * speed, self._steer(correction - self.yaw_error)

    def _steer(self, error):
        return math.copysign(min(self.limits.max_angular_rps, .30, 1.5 * abs(error)), error)


class BaseTurn(_RelativeMotion):
    """Report clockwise degrees while retaining ROS angular commands internally."""

    def __init__(self, stamp, pose, angle_deg, limits, *, tolerance_deg=3., max_speed_rps=.30,
                 acceleration_rps2=.5):
        super().__init__(stamp, pose, limits)
        self.angle = angle_deg
        self.tolerance = positive(tolerance_deg, "tolerance_deg")
        self.max_speed = min(limits.max_angular_rps, positive(max_speed_rps, "max_speed_rps"))
        self.acceleration = min(limits.angular_acceleration_rps2,
                                positive(acceleration_rps2, "acceleration_rps2"))
        self._turned_ros = 0.
        self._command_stamp = stamp
        self._angular_command = 0.

    @property
    def progress(self):
        return -math.degrees(self._turned_ros) if self.valid else math.nan

    @property
    def remaining(self):
        return self.angle - self.progress

    def _update(self, _pose, dyaw, gap):
        self._turned_ros += dyaw
        self.speed = -math.degrees(dyaw / gap)

    def arrived(self):
        return self.valid and abs(self.remaining) <= self.tolerance

    def pause(self):
        self._command_stamp = self.stamp
        self._angular_command = 0.

    def command(self):
        if not self.valid:
            raise ValueError("The relative motion odom reference is invalid")
        dt = min(self.sample_interval, self.stamp - self._command_stamp)
        self._command_stamp = self.stamp
        if self.arrived():
            self._angular_command = 0.
        else:
            error = -math.radians(self.remaining)
            # Use the same proportional heading control as the RTK return with
            # an angular braking cap and a slew limit within the unified limits.
            stopping_speed = math.sqrt(2 * self.acceleration * abs(error))
            target_speed = min(self.max_speed, 1.5 * abs(error), stopping_speed)
            if self._angular_command * error < 0.:
                self._angular_command = 0.
            else:
                speed = min(target_speed, abs(self._angular_command) + self.acceleration * dt)
                self._angular_command = math.copysign(speed, error)
        return 0., self._angular_command
