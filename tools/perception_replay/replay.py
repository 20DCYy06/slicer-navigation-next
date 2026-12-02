#!/usr/bin/env python3
"""Replay local perception variants through stock Noetic ObstacleLayer."""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xmlrpc.client

import numpy as np
import rosbag
import rospy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs import point_cloud2
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage
import yaml

from cloud import cloud_xyz, projectable, raw_near, to_base

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/slicer_base/src'))
from slicer_base.motion_guard import MotionLimits, _footprint_blockage, _stopping_sweep

SCAN, BODY_CLOUD, LIVOX = '/scan', '/cloud_nav_filtered', '/livox/lidar'
CLOUD, RAW_CLOUD = '/p2_replay/cloud', '/p2_replay/raw_near_cloud'
COSTMAP = '/ugv/internal/move_base/local_costmap/costmap'
PROFILES = {
    'scan': (SCAN, 'LaserScan', True),
    'finite': (SCAN, 'LaserScan', False),
    'cloud': (CLOUD, 'PointCloud2', False),
    'raw-near': (RAW_CLOUD, 'PointCloud2', False),
}
CHECKS = {'forward_0.10': (.10, 0., 0.), 'reverse_0.10': (-.10, 0., 0.),
          'rotate_left_0.20': (0., 0., .20), 'rotate_right_0.20': (0., 0., -.20)}


def wait_for(condition, seconds, failure):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        if condition():
            return
        time.sleep(.025)
    raise RuntimeError(failure)


def stop(process):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def reserve_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def percentile(number_series):
    if not len(number_series):
        return None
    return {'min': float(np.min(number_series)), 'median': float(np.median(number_series)),
            'p95': float(np.percentile(number_series, 95)), 'max': float(np.max(number_series))}


def read_yaml(relative):
    with (ROOT / relative).open() as stream:
        return yaml.safe_load(stream)


def baseline_perception_config(name):
    source = subprocess.check_output(
        ['git', 'show', f'3b48553:src/slicer_perception/config/{name}'], cwd=ROOT, text=True)
    return yaml.safe_load(source)


def occupancy_parameters(base, profile, scan_settings):
    cfg = deepcopy(base)
    topic, data_type, inf = PROFILES[profile]
    observation = cfg['obstacle_layer']['scan']
    observation.update(topic=topic, data_type=data_type, inf_is_valid=inf)
    if data_type == 'PointCloud2':
        observation.update(sensor_frame='laser_link', min_obstacle_height=scan_settings['min_height'],
                           max_obstacle_height=scan_settings['max_height'])
    return cfg


def parse_recording(args):
    settings = baseline_perception_config('scan.yaml')
    own = baseline_perception_config('self_filter.yaml')
    lio = read_yaml('src/slicer_localization/config/lio.yaml')['preprocess']
    events, poses, original_grids = [], [], []
    cloud_entries, raw_entries, mounts, fixed_tf = [], [], {}, {}
    with rosbag.Bag(str(args.bag)) as bag:
        topics = bag.get_type_and_topic_info().topics
        unsupported = {profile: [topic for topic in required if topic not in topics]
                       for profile, required in {'scan': (SCAN,), 'finite': (SCAN,),
                                                 'cloud': (BODY_CLOUD,), 'raw-near': (BODY_CLOUD, LIVOX)}.items()}
        unavailable = {key: missing for key, missing in unsupported.items() if missing}
        requested = args.profiles or ['scan', 'finite', 'cloud']
        if args.raw_static and args.profiles is None:
            requested.append('raw-near')
        profiles = [profile for profile in requested if profile not in unavailable]
        if args.profiles and len(profiles) != len(requested):
            raise ValueError(f'Requested profile input is absent in bag: {unavailable}')
        if not profiles:
            raise ValueError('This bag contains no supported obstacle observations')
        for _, msg, _ in bag.read_messages(topics=['/tf_static']):
            for transform in msg.transforms:
                fixed_tf[(transform.header.frame_id, transform.child_frame_id)] = transform
                if transform.header.frame_id == 'base_link':
                    mounts[transform.child_frame_id] = transform.transform
        if not fixed_tf:
            raise ValueError('The bag contains no /tf_static')
        bag_start = bag.get_start_time()
        bag_end = bag.get_end_time()
        begin = bag_start + args.start
        end = min(bag_end, begin + args.duration) if args.duration is not None else bag_end
        if end - begin < 2.5:
            raise ValueError('At least 2.5 s of input is required to compare map updates')
        need_scan = bool({'scan', 'finite'} & set(profiles))
        need_cloud = bool({'cloud', 'raw-near'} & set(profiles))
        selected = ['/tf', COSTMAP]
        if need_scan:
            selected.append(SCAN)
        if need_cloud:
            selected.append(BODY_CLOUD)
        if 'raw-near' in profiles:
            selected.append(LIVOX)
        for topic, msg, timestamp in bag.read_messages(topics=selected, start_time=rospy.Time.from_sec(begin),
                                                        end_time=rospy.Time.from_sec(end)):
            rel = timestamp.to_sec() - begin
            if topic == '/tf':
                for item in msg.transforms:
                    if (item.header.frame_id, item.child_frame_id) == ('odom', 'base_link'):
                        v, q = item.transform.translation, item.transform.rotation
                        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
                        poses.append((item.header.stamp.to_sec(), v.x, v.y, yaw))
                events.append((rel, topic, msg))
            elif topic == SCAN:
                events.append((rel, topic, msg))
            elif topic == COSTMAP:
                original_grids.append(msg)
            elif topic == BODY_CLOUD:
                points = to_base(cloud_xyz(msg), msg.header.frame_id, mounts)
                points = points[projectable(points, settings, own)]
                header = deepcopy(msg.header)
                header.frame_id = 'base_link'
                cloud_entries.append((rel, header, points))
            elif topic == LIVOX:
                raw_entries.append(raw_near(msg, mounts, settings, own, lio))
    if not poses:
        raise ValueError('No odom → base_link transform in requested bag interval')
    poses = np.array(sorted(poses))
    poses[:, 3] = np.unwrap(poses[:, 3])
    raw_stamps = [stamp for stamp, _ in raw_entries]
    raw_matches = []
    for rel, header, points in cloud_entries:
        if 'cloud' in profiles:
            events.append((rel, CLOUD, point_cloud2.create_cloud_xyz32(header, points)))
        if 'raw-near' not in profiles or not raw_stamps:
            continue
        stamp = header.stamp.to_nsec()
        before = max(0, bisect_left(raw_stamps, stamp)-1)
        after = min(len(raw_stamps)-1, before+1)
        nearest = min((before, after), key=lambda index: abs(raw_stamps[index]-stamp))
        delay = abs(raw_stamps[nearest]-stamp)
        if delay > 20_000_000:
            continue
        raw_points = raw_entries[nearest][1]
        raw_matches.append((stamp/1e9, delay/1e6, raw_points))
        combined = np.concatenate((points, raw_points))
        events.append((rel, RAW_CLOUD, point_cloud2.create_cloud_xyz32(header, combined)))
    if 'raw-near' in profiles and not raw_matches:
        raise ValueError('No raw frame end matched the filtered cloud within 20 ms')
    events.sort(key=lambda event: event[0])
    return begin, profiles, unavailable, poses, TFMessage(list(fixed_tf.values())), events, original_grids, raw_matches


def pose_at(poses, stamp):
    return tuple(float(np.interp(stamp, poses[:, 0], poses[:, c])) for c in (1, 2, 3))


def footprint_distance(x, y, footprint):
    left, right = np.min(footprint[:, 0]), np.max(footprint[:, 0])
    low, high = np.min(footprint[:, 1]), np.max(footprint[:, 1])
    return np.hypot(np.maximum(np.maximum(left-x, x-right), 0),
                    np.maximum(np.maximum(low-y, y-high), 0))


def world_points(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.column_stack((pose[0] + c*points[:, 0] - s*points[:, 1],
                            pose[1] + s*points[:, 0] + c*points[:, 1]))


def cell_values(grid, xs, ys):
    ox, oy, _ = grid['origin']
    cols = np.floor((xs-ox) / grid['resolution']).astype(int)
    rows = np.floor((ys-oy) / grid['resolution']).astype(int)
    values = grid['data'].reshape(grid['height'], grid['width'])
    return values[rows, cols], rows * grid['width'] + cols


def maps_summary(frames, poses, limits, raw_matches, board=None):
    footprint = np.array(limits.footprint)
    raw_stamps = [frame[0] for frame in raw_matches]
    previous = None
    checks = {name: Counter() for name in ('stationary', *CHECKS)}
    timeline = []
    for stamp, message in frames:
        pose = pose_at(poses, stamp)
        x, y, yaw = pose
        center = message.info.origin.position
        if message.header.frame_id != 'odom':
            raise ValueError(f'Expected odom for local map, got {message.header.frame_id}')
        grid = dict(origin=(center.x, center.y, 0.), resolution=message.info.resolution,
                    width=message.info.width, height=message.info.height, data=np.asarray(message.data, dtype=np.int8))
        res = grid['resolution']
        extent = np.arange(-21, 22)
        wx = center.x + (np.floor((x-center.x)/res) + extent + .5)*res
        wy = center.y + (np.floor((y-center.y)/res) + extent + .5)*res
        wx, wy = np.meshgrid(wx, wy)
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c*(wx-x) + s*(wy-y), -s*(wx-x) + c*(wy-y)
        border = footprint_distance(bx, by, footprint)
        outside_near = (border > 0.) & (border <= .30)
        values, _ = cell_values(grid, wx, wy)
        row = dict(stamp=stamp, near_lethal=int(np.count_nonzero(outside_near & (values == 100))),
                   near_unknown=int(np.count_nonzero(outside_near & (values < 0))))
        if previous is not None:
            old_values, _ = cell_values(previous, wx, wy)
            row['near_lethal_switch'] = int(np.count_nonzero(outside_near & ((values == 100) != (old_values == 100))))
        previous = grid
        if board is not None:
            x0, x1, y0, y1 = board
            roi = (bx >= x0) & (bx <= x1) & (by >= y0) & (by <= y1)
            row['board_lethal'] = int(np.count_nonzero(roi & (values == 100)))
        closest = bisect_right(raw_stamps, stamp) - 1
        if closest >= 0 and stamp-raw_stamps[closest] < .30:
            t, _, points = raw_matches[closest]
            outside = footprint_distance(points[:, 0], points[:, 1], footprint) > 0.
            point_world = world_points(points[outside], pose_at(poses, t))
            raw_values, cells = cell_values(grid, *point_world.T)
            row['raw_supported_cells'] = len(np.unique(cells))
            row['raw_supported_lethal'] = len(np.unique(cells[raw_values == 100]))
        checks['stationary'][_footprint_blockage(pose, limits.footprint, grid, 100, True) or 'clear'] += 1
        for name, twist in CHECKS.items():
            cause = _stopping_sweep(pose, twist, twist, limits, grid, .05).cause
            checks[name][cause or 'clear'] += 1
        timeline.append(row)
    keys = ('near_lethal', 'near_unknown', 'near_lethal_switch', 'board_lethal', 'raw_supported_cells', 'raw_supported_lethal')
    return dict(grids=len(timeline), **{key: percentile([r[key] for r in timeline if key in r]) for key in keys},
                guard_sweeps={name: dict(counts) for name, counts in checks.items()}, timeline=timeline)


def replay(profile, costmap_parameters, begin, static, events, publishers, out, hold):
    robot = 'p2_' + profile.replace('-', '_')
    rospy.set_param('/' + robot + '/costmap', costmap_parameters)
    scan_topic = PROFILES[profile][0]
    samples = []
    topic = '/' + robot + '/costmap/costmap'
    print(f'{profile} Costmap: {topic}', flush=True)
    observer = rospy.Subscriber(topic, OccupancyGrid,
                                lambda msg: samples.append((time.monotonic(), msg)), queue_size=10)
    publishers['/tf_static'].publish(static)
    with (out / (profile + '.log')).open('w') as writer:
        instance = subprocess.Popen(['rosrun', 'costmap_2d', 'costmap_2d_node', '__name:=' + robot],
                                    stdout=writer, stderr=subprocess.STDOUT)
        try:
            wait_for(lambda: publishers['/tf'].get_num_connections() > 0, 7., 'Costmap TF subscription missing')
            start = time.monotonic()
            epoch = rospy.Time.now() - rospy.Time.from_sec(begin)
            for relative, topic, previous in events:
                if topic not in ('/tf', scan_topic):
                    continue
                time.sleep(max(0, start + relative - time.monotonic()))
                message = deepcopy(previous)
                headers = [tr.header for tr in message.transforms] if topic == '/tf' else [message.header]
                for header in headers:
                    header.stamp += epoch
                publishers[topic].publish(message)
            finished = time.monotonic()
            if hold:
                print(f'{profile}: displaying the last map for {hold:g} s', flush=True)
                time.sleep(hold)
        finally:
            stop(instance)
            observer.unregister()
    frames = [(msg.header.stamp.to_sec()-epoch.to_sec(), msg) for at, msg in samples if start+1.5 <= at <= finished]
    if not frames:
        raise RuntimeError(f'{profile} produced no measurement frames; see {out / (profile + ".log")}')
    return frames


def startup(master, process):
    if process.poll() is not None:
        raise RuntimeError(f'Isolated ROS Master terminated with code {process.returncode}')
    try:
        return master.getPid('/p2_replay_probe')[0] == 1
    except OSError:
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--motion', type=Path, required=True, help='Effective motion.yaml from the recording or release')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--start', type=float, default=0., help='First bag-relative second')
    parser.add_argument('--duration', type=float, help='Length of the replay interval (s)')
    parser.add_argument('--profiles', nargs='+', choices=PROFILES)
    parser.add_argument('--raw-static', action='store_true', help='Add undeskewed raw near points, for static recordings')
    parser.add_argument('--hold', type=float, default=0., help='Keep each final map available for RViz (s)')
    parser.add_argument('--board-roi', type=float, nargs=4, metavar=('X_MIN', 'X_MAX', 'Y_MIN', 'Y_MAX'))
    args = parser.parse_args()
    if not math.isfinite(args.hold) or args.hold < 0:
        parser.error('--hold must be finite and non-negative')
    if args.profiles and 'raw-near' in args.profiles and not args.raw_static:
        parser.error('raw-near requires --raw-static and a static vehicle recording')
    args.out.mkdir(parents=True, exist_ok=True)
    begin, profiles, unavailable, poses, static, events, recorded, raw_matches = parse_recording(args)
    cfg = read_yaml('src/slicer_navigation/config/costmaps.yaml')['local_costmap']
    with args.motion.open() as source:
        motion = yaml.safe_load(source)
    cfg['footprint'] = motion['footprint']
    limits = MotionLimits(motion)
    scan = baseline_perception_config('scan.yaml')
    parameters = {profile: occupancy_parameters(cfg, profile, scan) for profile in profiles}
    footprint = np.array(motion['footprint'])
    print('profiles:', profiles, 'missing inputs:', unavailable, flush=True)
    product = {'bag': str(args.bag), 'bag_start_offset_s': args.start, 'duration_s': args.duration,
               'missing_profile_topics': unavailable, 'motion': motion, 'profiles': parameters, 'results': {},
               'raw_matched_frames': len(raw_matches),
               'raw_match_ms': percentile([match[1] for match in raw_matches]),
               'raw_points_after_existing_masks': percentile([len(match[2]) for match in raw_matches]),
               'raw_points_inside_footprint_after_masks': percentile([
                   np.count_nonzero(footprint_distance(points[:, 0], points[:, 1], footprint) == 0.)
                   for _, _, points in raw_matches])}
    with tempfile.TemporaryDirectory(prefix='slicer-p2-ros-') as temp:
        port = reserve_port()
        if port in (11311, 11391):
            raise RuntimeError('Refusing to use a vehicle ROS port')
        uri = f'http://127.0.0.1:{port}'
        print(f'Isolated ROS Master: {uri}', flush=True)
        os.environ.update(ROS_MASTER_URI=uri, ROS_IP='127.0.0.1', ROS_HOME=temp, ROS_LOG_DIR=temp)
        os.environ.pop('ROS_HOSTNAME', None)
        with (args.out / 'roscore.log').open('w') as writer:
            core = subprocess.Popen(['roscore', '-p', str(port)], stdout=writer, stderr=subprocess.STDOUT)
            try:
                master = xmlrpc.client.ServerProxy(uri)
                wait_for(lambda: startup(master, core), 9., 'Isolated ROS Master did not start')
                rospy.init_node('slicer_p2_replay', disable_signals=True)
                types = {'/tf': TFMessage, '/tf_static': TFMessage, SCAN: LaserScan, CLOUD: PointCloud2, RAW_CLOUD: PointCloud2}
                pubs = {topic: rospy.Publisher(topic, typ, queue_size=10, latch=topic == '/tf_static')
                        for topic, typ in types.items()}
                for profile in profiles:
                    frames = replay(profile, parameters[profile], begin, static, events, pubs, args.out, args.hold)
                    row = maps_summary(frames, poses, limits, raw_matches, args.board_roi)
                    product['results'][profile] = row
                    print(profile, json.dumps({k: v for k, v in row.items() if k != 'timeline'}), flush=True)
                    (args.out / 'summary.json').write_text(json.dumps(product, indent=2) + '\n')
            finally:
                rospy.signal_shutdown('finished offline replay')
                stop(core)
    if recorded:
        frames = [(msg.header.stamp.to_sec(), msg) for msg in recorded]
        product['results']['recorded'] = maps_summary(frames, poses, limits, raw_matches, args.board_roi)
    (args.out / 'summary.json').write_text(json.dumps(product, indent=2) + '\n')


if __name__ == '__main__':
    main()
