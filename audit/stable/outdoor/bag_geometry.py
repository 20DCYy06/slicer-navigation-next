"""Causal UM982 startup replay. No ROS node, playback, chassis or fused global pose."""
from dataclasses import replace
import json
import math
from pathlib import Path
from statistics import median
from unittest.mock import patch

import rosbag
import rospy
from slicer_localization.alignment import interpolate_pose
from slicer_localization.antenna_geometry import AntennaMount
from slicer_localization.geographic_transform import wrap_yaw
from slicer_localization.heading import antenna_heading_to_enu

from paired import Inputs


def stats(values):
    if not values:
        return None
    return dict(n=len(values), median=round(median(values), 4), max=round(max(values), 4))


def audit(path, motion_span=None):
    # First Dec 5 run sets the prior. Its own result is calibration only.
    mount = AntennaMount((.060, 0., .115), .25, -90.)
    cases = dict(recorded=Inputs(mount, None), masked=Inputs(mount, None),
                 masked_prior=Inputs(mount, .3242))
    if motion_span is not None:
        # Change only the trajectory-only case. The two controls stay identical.
        trial = cases['masked_prior']._session
        trial.limits = replace(trial.limits, min_baseline_m=motion_span)
    sources = {'/gnss/fix': '_fix', '/gnss/fix_quality': '_quality',
               '/lio/base_attitude': '_attitude', '/lio/odom': '_lio_pose',
               '/gnss/heading': '_heading'}
    for obj in cases.values():
        # Treat the LIO world as a private map, never feed back the GNSS result.
        obj._map_frame = 'odom'
    commits, early, spreads = {}, {}, {}
    reference, yaw_deltas = {}, []
    first = None
    with rosbag.Bag(str(path)) as bag, patch.object(rospy.Time, 'now', lambda: receipt):
        for topic, msg, receipt in bag.read_messages(topics=list(sources)):
            now = receipt.to_nsec()
            if first is None:
                first = now
                tick = now + 100_000_000
            # Do not use observations received after the simulated timer tick.
            while tick <= now:
                for key, obj in cases.items():
                    obj.tick(tick)
                    session = obj._session
                    if not session.version:
                        continue
                    if key not in commits:
                        commits[key] = tick
                        spreads[key] = round(obj.span, 3)
                    if tick - commits[key] <= 10_000_000_000:
                        early[key] = len(obj.errors)
                tick += 100_000_000
            if topic == '/gnss/heading':
                cases['recorded']._heading(msg)
                if msg.usable:
                    reference[msg.header.stamp.to_nsec()] = msg.heading_deg
                continue
            for obj in cases.values():
                getattr(obj, sources[topic])(msg)
                if topic == '/lio/odom':
                    obj._map_pose(msg)
            # Reference yaw is used for scoring only. Wait for bracketing LIO.
            if topic != '/lio/odom':
                continue
            s = cases['masked_prior']._session
            for stamp in list(reference):
                if now - stamp > 1_000_000_000:
                    del reference[stamp]
                    continue
                try:
                    pose = interpolate_pose(s.lio_poses, stamp, s.max_pose_gap_ns)
                    tilt = s._tilt_at(stamp)
                except ValueError:
                    continue
                yaw = mount.base_yaw(antenna_heading_to_enu(reference.pop(stamp), -90.), tilt)
                if 'masked_prior' in commits and stamp > commits['masked_prior']:
                    delta = wrap_yaw(pose.yaw - s.transform.yaw - yaw)
                    yaw_deltas.append((stamp, abs(math.degrees(delta))))
    report = dict(run=path.parent.name, file=path.name, cases={})
    for key, obj in cases.items():
        result = dict(pairs_max=obj.counts['max_pairs'], usable=obj.counts['usable'],
                      aligned=key in commits, reason=obj._session.reason)
        if key in commits:
            result.update(commit_s=round((commits[key]-first)*1e-9, 2),
                          displacement_m=spreads[key],
                          held_out_first10s_m=stats(obj.errors[:early[key]]),
                          held_out_m=stats(obj.errors))
        report['cases'][key] = result
    if 'masked_prior' in commits:
        report['prior_dual_abs_deg_10s'] = stats(
            [d for t, d in yaw_deltas if t <= commits['masked_prior'] + 10_000_000_000])
        report['prior_dual_abs_deg'] = stats([d for _, d in yaw_deltas])
    return report


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--motion-span', type=float, help='Minimum fit displacement in metres for masked_prior')
    parser.add_argument('bags', type=Path, nargs='+')
    args = parser.parse_args()
    for path in args.bags:
        print(json.dumps(audit(path, args.motion_span)), flush=True)
