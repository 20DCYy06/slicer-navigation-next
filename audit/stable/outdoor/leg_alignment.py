"""Read only the field A bags. Score a frozen transform on the next real Action.

No ROS graph or motion. Residuals compare two estimates of the same base position,
not the effect of driving to a reprojected goal. Public results are kept separate.
"""
from dataclasses import dataclass, field
from math import degrees, hypot
from pathlib import Path
from statistics import median
import sys

import rosbag
from tf.transformations import euler_from_quaternion

from slicer_localization.alignment import (
    AlignmentLimits, AlignmentPair, PlanarPose, fit_trajectory, interpolate_pose)
from slicer_localization.antenna_geometry import AntennaMount, level_vector
from slicer_localization.geographic_client import REFERENCE_TOPIC
from slicer_localization.geographic_node import _pose
from slicer_localization.geographic_transform import EnuFrame, GeoPoint, MapFromEnu, wrap_yaw

GOAL, RESULT = '/ugv/navigate/goal', '/ugv/navigate/result'
POSE, TILT = '/odometry/global', '/lio/base_attitude'
FIX, QUALITY = '/gnss/fix', '/gnss/fix_quality'
TOPICS = [GOAL, RESULT, POSE, TILT, FIX, QUALITY, REFERENCE_TOPIC]
ARMS = {k: AntennaMount((.060, 0., .115), .25, deg).phase_centers(.3242)[0]
        for k, deg in [('L', -90.), ('R', 90.)]}


@dataclass
class Leg:
    ident: str
    start: int
    poses: list = field(default_factory=list)
    tilts: list = field(default_factory=list)
    fixes: dict = field(default_factory=dict)
    fixed: set = field(default_factory=set)

    def ingest(self, key, msg):
        stamp = msg.header.stamp.to_nsec()
        if key == POSE and (msg.header.frame_id, msg.child_frame_id) == ('map', 'base_link'):
            self.poses.append(_pose(msg))
        elif key == TILT:
            q = msg.quaternion
            roll, pitch, _ = euler_from_quaternion((q.x, q.y, q.z, q.w))
            self.tilts.append(PlanarPose(stamp, roll, pitch, 0.))
        elif key == FIX and msg.status.status >= 0:
            self.fixes[stamp] = GeoPoint(msg.latitude, msg.longitude, msg.altitude)
        elif key == QUALITY:
            data = {p.key: p.value for st in msg.status if st.name == 'cup_gnss/receiver'
                    for p in st.values}
            if data.get('fresh_rtk_usable') == 'true' and data.get('gga_quality') == '4':
                self.fixed.add(stamp)

    def pairs(self, frame, end):
        for seq in (self.poses, self.tilts):
            if any(b.stamp_ns <= a.stamp_ns for a, b in zip(seq, seq[1:])):
                raise ValueError('non-monotonic source clock')
        out = {side: [] for side in ARMS}
        for stamp in sorted(self.fixed.intersection(self.fixes)):
            if not self.start <= stamp <= end:
                continue
            try:
                pose = interpolate_pose(self.poses, stamp, 200_000_000)
                tilt = interpolate_pose(self.tilts, stamp, 200_000_000)
            except ValueError:
                continue
            en = frame.project(self.fixes[stamp])[:2]
            for key, arm in ARMS.items():
                lever = level_vector(arm, tilt.x, tilt.y)[:2]
                out[key].append(AlignmentPair(pose, en, lever))
        return out


def stop_error(data, transform, end):
    if transform is None:
        return None
    deltas = []
    for pair in data:
        if end - pair.map_pose.stamp_ns <= 1_400_000_000:
            x, y = transform.project_xy(pair.antenna_en)
            u, v = pair.map_pose.antenna_xy(pair.lever_xy)
            deltas.append((x - u, y - v))
    if deltas:
        return round(hypot(*(median(axis) for axis in zip(*deltas))), 3)


def compare(paths):
    current = reference = frame = None
    previous = {}
    number = 0
    last = 0
    for path in paths:
        if path.suffix != '.bag':
            raise ValueError('read only closed .bag files')
        with rosbag.Bag(str(path), 'r') as bag:
            for key, msg, receipt in bag.read_messages(topics=TOPICS):
                now = receipt.to_nsec()
                if now < last:
                    raise ValueError('bags must be chronological')
                last = now
                if key == REFERENCE_TOPIC and msg.ready:
                    if reference is None:
                        reference = msg
                        frame = EnuFrame(GeoPoint(msg.origin_latitude_deg, msg.origin_longitude_deg,
                                                 msg.origin_ellipsoid_height_m))
                        r = msg.map_from_enu
                        live = MapFromEnu(r.theta, (r.x, r.y), 0., 0.)
                    elif msg.version != reference.version:
                        raise ValueError('different geographic sessions')
                elif key == GOAL:
                    if current is not None:
                        raise ValueError('overlapping Actions')
                    current = Leg(msg.goal_id.id, now)
                    number += 1
                elif key == RESULT:
                    if current is None or current.ident != msg.status.goal_id.id:
                        raise ValueError('unmatched result')
                    result = msg.result
                    if frame is None or not (result.stop_valid and result.stopped):
                        print(number, 'skip: no reference or no confirmed stop')
                        current, previous = None, {}
                        continue
                    samples = current.pairs(frame, now)
                    print(number, 'public', result.code, 'pairs', len(samples['L']),
                          'live', stop_error(samples['L'], live, now), end=' ')
                    for side, pairs in samples.items():
                        # First score the fit locked at the PREVIOUS result.
                        print(side, stop_error(pairs, previous.get(side), now), end=' ')
                        fit_data = [p for p in pairs if 400_000_000 < now - p.map_pose.stamp_ns
                                    <= 60_000_000_000]
                        try:
                            trial = fit_trajectory(fit_data, None, AlignmentLimits(min_baseline_m=4.))
                        except ValueError as error:
                            previous.pop(side, None)
                            print('no fit', str(error), end=' ')
                        else:
                            previous[side] = trial
                            print('next_deg', round(degrees(wrap_yaw(trial.yaw - live.yaw)), 3), end=' ')
                    print(flush=True)
                    current = None
                elif current is not None:
                    current.ingest(key, msg)
    if current is not None:
        raise ValueError('missing final result')


if __name__ == '__main__':
    compare([Path(name) for name in sys.argv[1:]])
