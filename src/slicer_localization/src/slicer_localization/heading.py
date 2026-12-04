"""Planar heading measurements from the UM982 master-to-slave baseline."""

from dataclasses import dataclass
import math
from typing import Optional

from .geographic_transform import finite, wrap_yaw


def antenna_heading_to_enu(heading_deg, baseline_yaw_in_base_deg):
    """Return base_link yaw, counterclockwise from ENU East."""
    if not all(finite(value) for value in (heading_deg, baseline_yaw_in_base_deg)):
        raise ValueError("GNSS heading and antenna mounting angle must be finite")
    return wrap_yaw(math.radians(90.0 - heading_deg - baseline_yaw_in_base_deg))


@dataclass(frozen=True)
class HeadingObservation:
    stamp_ns: int
    receiver_session: str
    yaw_enu_rad: Optional[float]
    variance: float
    baseline_m: Optional[float] = None

    def fresh(self, now_ns, max_age_ns):
        return (self.yaw_enu_rad is not None and 0 < self.stamp_ns <= now_ns
                and now_ns - self.stamp_ns <= max_age_ns)


@dataclass(frozen=True)
class MapHeading:
    stamp_ns: int
    yaw_map_rad: float
    variance: float
