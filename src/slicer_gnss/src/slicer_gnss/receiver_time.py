"""Map receiver UTC epochs to live ROS input stamps without shifting twice."""

import re


NANOSECONDS_PER_SECOND = 1_000_000_000
NANOSECONDS_PER_DAY = 86_400 * NANOSECONDS_PER_SECOND
GPS_EPOCH_UNIX_SECONDS = 315_964_800
SECONDS_PER_WEEK = 604_800


def gga_utc_nanoseconds(utc, receipt_ns):
    """Resolve NMEA time-of-day against the nearest day of host UTC."""
    if not re.fullmatch(r"\d{6}(?:\.\d{1,9})?", utc):
        return None
    hours, minutes, seconds = int(utc[:2]), int(utc[2:4]), int(utc[4:6])
    if hours >= 24 or minutes >= 60 or seconds >= 60:
        return None
    subseconds = int(utc[7:].ljust(9, "0"))
    day_start = receipt_ns - receipt_ns % NANOSECONDS_PER_DAY
    candidate = day_start + (hours * 3600 + minutes * 60 + seconds) * NANOSECONDS_PER_SECOND + subseconds
    return min((candidate - NANOSECONDS_PER_DAY, candidate, candidate + NANOSECONDS_PER_DAY),
               key=lambda stamp: abs(stamp - receipt_ns))


def gps_utc_nanoseconds(report):
    """Resolve a GPS FINE UNIHEADINGA measurement using its leap seconds."""
    if (not report.has_measurement_time or report.time_system not in ("GPS", "GPST")
            or report.gps_utc_leap_seconds < 0):
        return None
    week_start = GPS_EPOCH_UNIX_SECONDS + report.week * SECONDS_PER_WEEK - report.gps_utc_leap_seconds
    return week_start * NANOSECONDS_PER_SECOND + report.milliseconds_of_week * 1_000_000


def measurement_or_receipt(measurement_ns, receipt_ns, max_age_s):
    """Use a live source epoch only when plausible against host receipt."""
    if measurement_ns is None:
        return receipt_ns, "receipt_no_receiver_utc"
    age = receipt_ns - measurement_ns
    if age < 0:
        return receipt_ns, "receipt_future_receiver_utc"
    if age > max_age_s * NANOSECONDS_PER_SECOND:
        return receipt_ns, "receipt_stale_receiver_utc"
    return measurement_ns, "receiver_utc"
