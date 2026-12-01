"""Position-only, straight-to-target control for a fixed map goal."""

import math

from slicer_navigation.relative_motion import positive


class NavigateDirect:
    def __init__(self, x, y, limits, *, position_tolerance_m=.10, max_speed_mps=.20):
        self.target = x, y
        self.limits = limits
        self.position_tolerance = positive(position_tolerance_m, "position_tolerance_m")
        self.max_speed = min(limits.max_linear_mps, positive(max_speed_mps, "max_speed_mps"))
        self.remaining = math.nan
        self.heading_error = math.nan
        self.aligning = True

    def observe(self, pose):
        x, y, yaw = pose
        dx, dy = self.target[0] - x, self.target[1] - y
        self.remaining = math.hypot(dx, dy)
        self.heading_error = math.remainder(math.atan2(dy, dx) - yaw, math.tau)
        # Allow small tracking corrections after the initial turn without
        # repeatedly alternating between turning and driving.
        self.aligning = abs(self.heading_error) > (.12 if self.aligning else .35)

    def arrived(self):
        return self.remaining <= self.position_tolerance

    def ready_to_stop(self):
        # Leave room for the pose estimate to settle inside the final tolerance.
        return self.remaining <= .8 * self.position_tolerance

    def command(self):
        if not math.isfinite(self.remaining) or not math.isfinite(self.heading_error):
            raise ValueError("A valid current map pose is required for direct navigation")
        if self.ready_to_stop():
            return 0., 0.
        angular = math.copysign(min(self.limits.max_angular_rps, .30, 1.5 * abs(self.heading_error)),
                                self.heading_error)
        if self.aligning:
            return 0., angular
        speed = min(self.max_speed,
                    self.limits.braking_speed(self.remaining - self.position_tolerance / 2))
        return speed * math.cos(self.heading_error), angular
