"""Freeze the two seconds available *before* each field A request. No ROS graph."""
from collections import defaultdict
from pathlib import Path
import sys
import time

from genpy import Duration
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rosbag
from rospy.numpy_msg import numpy_msg

from slicer_localization.geographic_session import project_goal
from slicer_localization.geographic_transform import EnuFrame, GeoPoint, MapFromEnu
from slicer_navigation.arrival_check import yaw_of
from slicer_navigation.observed_space import grid_occupancy

GOAL = '/ugv/navigate/goal'
REF = '/ugv/internal/geographic_reference'
MB = '/ugv/internal/move_base/'
G, L = (MB + side + '_costmap/costmap' for side in ['global', 'local'])
MAP, ODOM = '/odometry/global', '/lio/odom'
TOPICS = [REF, G, L, MAP, ODOM, '/scan', '/scan_front', '/scan_raw',
          '/ugv/internal/base_status', '/ugv/internal/body_velocity']
STARTS = (1, 14, 17, 23, 28, 30, 33, 37)
LIMIT = 1797496138.31822


def freeze(root, dest):
    dest.mkdir(exist_ok=True, parents=True)
    for i, segment in enumerate(STARTS, 1):
        out = dest / f'start-{i}.bag'
        if out.exists():
            continue
        with rosbag.Bag(str(root / f'field_{segment}.bag')) as b:
            goal, = b.read_messages(topics=[GOAL], raw=True)
            end = goal.timestamp
            assert end.to_sec() < LIMIT
            first = end - Duration(2)
            parts = [segment] if b.get_start_time() <= first.to_sec() else [segment-1, segment]
        tmp = out.with_suffix('.part')
        with rosbag.Bag(str(tmp), 'w', compression='lz4') as short:
            for part in parts:
                with rosbag.Bag(str(root / f'field_{part}.bag')) as bag:
                    for topic, raw, stamp in bag.read_messages(
                            topics=TOPICS, start_time=first, end_time=end, raw=True):
                        if stamp < end:
                            short.write(topic, raw, stamp, raw=True)
            short.write(*goal, raw=True)
        tmp.replace(out)
        print(out.name, segment, end.to_nsec(), flush=True)
        time.sleep(.75)


def pose(m):
    p = m.pose.pose
    return p.position.x, p.position.y, yaw_of(p.orientation)


def target(g, ref):
    if g.mode == g.LOCAL_POSE:
        return g.local_target.pose.position.x, g.local_target.pose.position.y
    assert ref.ready and ref.version
    origin = GeoPoint(ref.origin_latitude_deg, ref.origin_longitude_deg, ref.origin_ellipsoid_height_m)
    point = GeoPoint(g.latitude_deg, g.longitude_deg, g.altitude_ellipsoid_m if g.has_altitude else None)
    r = ref.map_from_enu
    q = project_goal(EnuFrame(origin), MapFromEnu(r.theta, (r.x, r.y), 0., 0.), ref.version, point, None)
    return q.x, q.y


def view(m):
    data = np.asarray(m.data, dtype=np.int8)
    o = grid_occupancy(m)
    assert o is not None
    o.update(data=memoryview(data), unsigned=data.view('u1').reshape(m.info.height, m.info.width))
    return o


def read(path):
    raw = defaultdict(list)
    with rosbag.Bag(str(path)) as bag:
        for k, msg, ts in bag.read_messages(raw=True):
            raw[k].append((ts, msg))
    (end, goal), = raw.pop(GOAL)
    assert end.to_sec() <= LIMIT
    streams = defaultdict(list)
    for k, rows in raw.items():
        for t, m in rows:
            assert t < end
            obj = (numpy_msg(OccupancyGrid)() if k in (G, L) else m[4]()).deserialize(m[1])
            if obj.header.stamp <= end:
                streams[k].append((t, obj))
    return end, goal[4]().deserialize(goal[1]).goal, streams


if __name__ == '__main__':
    freeze(Path(sys.argv[1]), Path(sys.argv[2]))
