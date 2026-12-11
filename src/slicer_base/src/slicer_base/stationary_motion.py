"""Recognize rest from the hardware stop window and the issued body command."""

from math import atan2, cos, hypot, sin


class StationaryMotion:
    def __init__(self, linear_limit, angular_limit, stop_window, freshness):
        self.distance = linear_limit * stop_window
        self.angle = angular_limit * stop_window
        self.window = stop_window
        self.freshness = freshness
        self.reset()

    def reset(self):
        self.issued = self.measured = None
        self.anchor = self.last_pose = None
        self.rest_after = float("-inf")

    def output(self, stamp, received, stopped):
        if self.issued and stamp <= self.issued[0]:
            if not stopped:
                self.rest_after = max(self.rest_after, self.issued[0] + self.window)
                self.issued = self.issued[0], self.issued[1], False
            return
        if not stopped or (self.issued and received - self.issued[1] > self.freshness):
            # The driver may still report stopped briefly after a command starts.
            self.rest_after = max(self.rest_after, stamp + self.window)
        self.issued = stamp, received, stopped

    def feedback(self, stamp, received, stopped):
        # The source stamps its velocity at MCU measurement. Re-publication of
        # a status snapshot must not renew the measurement's receipt age.
        if self.measured and stamp <= self.measured[0]:
            if not stopped:
                self.measured = self.measured[0], self.measured[1], False
            return
        self.measured = stamp, received, stopped

    def observe(self, stamp, frame, pose):
        if self.last_pose is not None:
            prev_stamp, prev_frame = self.last_pose
            if frame != prev_frame or not 0 < stamp - prev_stamp <= self.freshness:
                self.anchor = None
                self.rest_after = max(self.rest_after, stamp + self.window)
        self.last_pose = stamp, frame
        if self.anchor is not None:
            x, y, yaw = self.anchor
            dyaw = pose[2] - yaw
            if (hypot(pose[0]-x, pose[1]-y) > self.distance
                    or abs(atan2(sin(dyaw), cos(dyaw))) > self.angle):
                # Wheel/IMU rest alone cannot exclude a sideways push. Track
                # displacement across frames, not just an instantaneous deadband.
                self.rest_after = max(self.rest_after, stamp + self.window)
                self.anchor = None
        if self.anchor is None:
            self.anchor = pose

    def estimate(self, raw, stamp_now, receipt_now):
        if (raw is None or self.last_pose is None or self.last_pose[0] < self.rest_after
                or not 0 <= stamp_now - self.last_pose[0] <= self.freshness):
            return raw
        for evidence in (self.issued, self.measured):
            if (evidence is None or not evidence[2]
                    or not 0 <= stamp_now - evidence[0] <= self.freshness
                    or not 0 <= receipt_now - evidence[1] <= self.freshness):
                return raw
        return (0., 0., 0.)
