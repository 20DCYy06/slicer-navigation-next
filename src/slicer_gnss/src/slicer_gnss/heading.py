"""Unicore N4 UNIHEADINGA parser and independent heading-stream ordering."""

import math
from dataclasses import dataclass, replace

from .core import finite_number
from .unicore import UNIHEADING_PREFIX, ascii_fields


MILLISECONDS_PER_WEEK = 604_800_000
GNSS_TIME_SYSTEMS = {"GPS", "GPST", "BDS", "BDST"}
INTEGER_SOLUTIONS = {"L1_INT", "WIDE_INT", "NARROW_INT"}


@dataclass(frozen=True)
class HeadingReport:
    usable: bool = False
    solution_status: str = ""
    heading_type: str = ""
    heading_deg: float = math.nan
    baseline_m: float = math.nan
    heading_std_deg: float = math.nan
    pitch_deg: float = math.nan
    pitch_std_deg: float = math.nan
    time_system: str = ""
    time_status: str = ""
    week: int = 0
    milliseconds_of_week: int = 0
    source_session: str = ""
    gps_utc_leap_seconds: int = -1
    receiver_output_delay_ms: int = -1

    @property
    def has_measurement_time(self):
        return self.time_status == "FINE" and self.time_system in GNSS_TIME_SYSTEMS and self.week > 0


def _measurement(field):
    value = finite_number(field)
    return math.nan if value is None else value


def _header_integer(header_fields, index, maximum):
    if len(header_fields) > index:
        field = header_fields[index]
        if field.isdecimal() and int(field) <= maximum:
            return int(field)
    return -1


def parse_uniheadinga(raw):
    """Decode a framed ASCII log, retaining receiver angles and GNSS epoch."""
    record = ascii_fields(raw, UNIHEADING_PREFIX)
    if record is None:
        return None

    header_fields, data = record
    fields = data.split(",")
    if len(header_fields) < 6 or len(fields) < 8:
        return None
    time_system, time_status, week, milliseconds = header_fields[2:6]
    if not week.isdecimal() or not milliseconds.isdecimal():
        return None
    week, milliseconds = int(week), int(milliseconds)
    if week > 0xFFFF or milliseconds >= MILLISECONDS_PER_WEEK:
        return None

    status, heading_type = fields[:2]
    baseline, heading, pitch, _, heading_std, pitch_std = map(_measurement, fields[2:8])
    report = HeadingReport(
        solution_status=status, heading_type=heading_type, heading_deg=heading,
        baseline_m=baseline, heading_std_deg=heading_std, pitch_deg=pitch, pitch_std_deg=pitch_std,
        time_system=time_system, time_status=time_status, week=week, milliseconds_of_week=milliseconds,
        gps_utc_leap_seconds=_header_integer(header_fields, 8, 0xFF) if time_system in ("GPS", "GPST") else -1,
        receiver_output_delay_ms=_header_integer(header_fields, 9, 0xFFFF),
    )
    return replace(report, usable=(
        report.has_measurement_time and status == "SOL_COMPUTED" and heading_type in INTEGER_SOLUTIONS
        and math.isfinite(baseline) and baseline > 0.0
        and 0.0 <= heading <= 360.0 and math.isfinite(heading_std) and heading_std > 0.0
    ))


class HeadingStream:
    """Publish heading measurements once, independently of GGA and NTRIP."""

    def __init__(self):
        self.session = ""
        self.last_epochs = {}

    def ingest(self, raw, session):
        report = parse_uniheadinga(raw)
        if report is None:
            return None
        if session != self.session:
            self.session = session
            self.last_epochs.clear()
        if report.has_measurement_time:
            epoch = (report.week, report.milliseconds_of_week)
            last_epoch = self.last_epochs.get(report.time_system)
            if last_epoch is not None:
                if epoch < last_epoch or (epoch == last_epoch and report.usable):
                    return None
            self.last_epochs[report.time_system] = epoch
        return replace(report, source_session=session)

    def disconnect(self):
        if not self.session:
            return None
        report = HeadingReport(solution_status="TRANSPORT_DISCONNECTED", source_session=self.session)
        self.session = ""
        self.last_epochs.clear()
        return report
