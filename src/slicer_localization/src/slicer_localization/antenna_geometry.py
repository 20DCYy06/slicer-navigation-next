"""GNSS phase centers and the roll/pitch projection into the yaw plane."""

from dataclasses import dataclass
import math

from .geographic_transform import finite


def level_vector(vector, roll, pitch):
    """Apply the roll and pitch of Rz(yaw) Ry(pitch) Rx(roll)."""
    x, y, z = vector
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    side, up = cr * y - sr * z, sr * y + cr * z
    return cp * x + sp * up, side, -sp * x + cp * up


@dataclass(frozen=True)
class Tilt:
    stamp_ns: int
    roll: float
    pitch: float

    def __post_init__(self):
        if self.stamp_ns <= 0 or not all(finite(value) for value in (self.roll, self.pitch)):
            raise ValueError("LIO tilt requires a positive stamp and finite roll and pitch")


class AntennaMount:
    def __init__(self, laser_xyz, height_above_laser_m, baseline_yaw_deg):
        if len(laser_xyz) != 3 or not all(finite(value) for value in (
                *laser_xyz, height_above_laser_m, baseline_yaw_deg)):
            raise ValueError("Invalid dual-antenna mounting geometry")
        self.center = laser_xyz[0], laser_xyz[1], laser_xyz[2] + height_above_laser_m
        self.baseline_yaw_deg = baseline_yaw_deg
        self.baseline_yaw = math.radians(baseline_yaw_deg)
        self.direction = math.cos(self.baseline_yaw), math.sin(self.baseline_yaw), 0.0

    def phase_centers(self, baseline_m):
        if not finite(baseline_m) or baseline_m <= 0:
            raise ValueError("The phase-center separation must be positive")
        half = tuple(axis * baseline_m / 2.0 for axis in self.direction)
        return (tuple(c - d for c, d in zip(self.center, half)),
                tuple(c + d for c, d in zip(self.center, half)))

    def base_yaw(self, nominal_yaw_enu, tilt):
        x, y, _ = level_vector(self.direction, tilt.roll, tilt.pitch)
        return nominal_yaw_enu + self.baseline_yaw - math.atan2(y, x)
