"""Audit yaw using signed motion of ANT1. Never feed the result to a filter."""
import math
from collections import Counter, defaultdict
from statistics import median

from slicer_localization.alignment import interpolate_pose
from slicer_localization.geographic_transform import rotate_xy, wrap_yaw


def difference(a, b):
    return b[0]-a[0], b[1]-a[1]


def motion(a, b, first, last):
    """Antenna displacement in the frame of the vehicle at the first epoch."""
    d = difference(a.antenna_xy(first), b.antenna_xy(last))
    return rotate_xy(d, -a.yaw)


def angle_between(u, v):
    return math.atan2(u[0]*v[1]-u[1]*v[0], u[0]*v[0]+u[1]*v[1])


def windows(pairs):
    """Non-overlapping 1 s windows of fixed positions, skipping gaps."""
    start = 0
    for i in range(1, len(pairs)):
        t = pairs[i].map_pose.stamp_ns
        if not 0 < t-pairs[i-1].map_pose.stamp_ns <= 250_000_000:
            start = i
        if t-pairs[start].map_pose.stamp_ns >= 1_000_000_000:
            yield start, i
            start = i


def report(pairs, wheels, lio, yaw_enu, yaw_map_from_enu):
    # Raw antenna displacement is independent of the dual-antenna azimuth.
    # Neither this nor the encoder is an absolute truth sensor.
    count, angles = Counter(), defaultdict(list)
    for i, j in windows(pairs):
        a, b = pairs[i], pairs[j]
        t, u = a.map_pose.stamp_ns, b.map_pose.stamp_ns
        gnss = difference(a.antenna_en, b.antenna_en)
        if math.hypot(*gnss) < .20:
            count['short_GNSS'] += 1
            continue
        estimates = {}
        for name, track in (('wheel',wheels), ('LIO',lio)):
            try:
                x, y = (interpolate_pose(track, stamp, 200_000_000) for stamp in (t, u))
            except ValueError:
                count[name + '_missing'] += 1
                continue
            d = motion(x, y, a.lever_xy, b.lever_xy)
            if math.hypot(*d) < .20:
                count[name + '_short'] += 1
                continue
            count[name + ('_forward' if d[0] >= 0 else '_back')] += 1
            yaw = estimates[name] = angle_between(d, gnss)
            angles[name + '-EKF'].append(wrap_yaw(yaw + yaw_map_from_enu - a.map_pose.yaw))
            if t in yaw_enu:
                angles[name + '-dual'].append(wrap_yaw(yaw - yaw_enu[t]))
        if len(estimates) == 2:
            angles['wheel-LIO'].append(wrap_yaw(estimates['wheel']-estimates['LIO']))
    print('direction windows', dict(count))
    for label, values in sorted(angles.items()):
        degrees = sorted(abs(math.degrees(v)) for v in values)
        print(label, 'n',len(degrees),'abs deg med/p95/max',
              *(round(d,2) for d in (median(degrees),degrees[math.ceil(.95*len(degrees))-1],max(degrees))),
              'opposed (>90)',sum(d>90 for d in degrees))
    return angles
