"""Copy pre-cutoff field topics offline, retaining time, bytes and public Action IDs.

ROS1 messages are never published. The two high-bandwidth cloud streams and IMU
are indexed by timestamp only. The final segment stops on the recorded result,
not at the end of its bag. Re-run after interruption to resume at that segment.
"""
from collections import Counter
import csv
import gzip
import json
from pathlib import Path
import shutil
import struct
import sys
import time

import rosbag


CLOUD = {'/livox/lidar', '/livox/imu', '/cloud_registered_body'}
PRIVATE = '/ugv/internal/'
TOPICS = {'/scan', '/scan_raw', '/scan_front', '/tf', '/tf_static', '/odometry/global',
          '/lio/odom', '/lio/base_attitude', '/odom', '/cup_nav/emergency_stop',
          '/ugv/status', '/gnss/fix', '/gnss/heading', '/gnss/fix_quality',
          '/teleop/cmd_vel', '/ugv/cmd_vel/mission', '/rosout_agg',
          '/slicer_operator_ui/map_point'} | CLOUD
TOPICS.update(PRIVATE + k for k in (
    'nav_velocity', 'body_velocity', 'manual_override', 'guard_debug', 'relative_odom',
    'geographic_reference', 'base_status', 'driver_status', 'mcu_feedback', 'wheel_odom'))


def output_topic(name):
    return name in TOPICS or name.startswith(('/ugv/navigate/', PRIVATE+'move_base/'))


def run(root, dest, order):
    manifest = json.loads((root/'closed-17.json').read_text())
    last = manifest['last_scored_segment']
    cutoff = manifest['inclusive_last_result_s']
    assert last == 'field_38.bag' and cutoff == 1797496138.31822
    assert root.resolve() != dest.resolve()
    dest.mkdir(parents=True, exist_ok=True)
    stop = dest.parents[3]/'STOP'
    for n in order:
        if not 0 <= n <= 38:
            raise ValueError('outside operator cutoff')
        src = root/f'field_{n}.bag'
        if src.stat().st_size != manifest['segments_bytes'][src.name]:
            raise ValueError('unexpected file size')
        final = dest/src.name
        if final.exists():
            continue
        tmp = final.with_suffix('.part')
        stampfile = final.with_suffix('.csv.gz')
        if stop.exists() or (dest/'STOP').exists() or shutil.disk_usage(dest).free < 8*2**30:
            raise SystemExit('paused before segment '+str(n))
        t0 = time.monotonic()
        started = time.process_time()
        counts = Counter()
        last_result = False
        with rosbag.Bag(str(src), 'r') as bag, rosbag.Bag(
                str(tmp), 'w', compression='lz4', chunk_threshold=2**20) as out, gzip.open(
                stampfile, 'wt', compresslevel=1) as times:
            topics = [c.topic for c in bag._get_connections() if output_topic(c.topic)]
            end = None
            if src.name == last:
                # Use the receipt index to avoid deserializing any later samples.
                entries = bag._get_entries(bag._get_connections(['/ugv/navigate/result']))
                end, = [e.time for e in entries if abs(e.time.to_sec()-cutoff) < 1e-6]
            writer = csv.writer(times)
            for topic, raw, receipt in bag.read_messages(topics=topics, end_time=end, raw=True):
                counts[topic] += 1
                if topic in CLOUD:
                    _, sec, ns = struct.unpack_from('<III', raw[1])
                    writer.writerow([topic, receipt.to_nsec(), sec*10**9+ns, len(raw[1])])
                else:
                    out.write(topic, raw, receipt, raw=True)
                if end is not None and receipt == end and topic == '/ugv/navigate/result':
                    last_result = True
                    break
                if time.process_time() - started > .16:
                    if stop.exists() or (dest/'STOP').exists():
                        raise SystemExit('paused during segment '+str(n))
                    time.sleep(.80)
                    started = time.process_time()
        if src.name == last and not last_result:
            raise RuntimeError('final result missing')
        tmp.replace(final)
        print(src.name, round(time.monotonic()-t0, 1), 'seconds', final.stat().st_size,
              'bytes, scans', counts['/scan'], 'goals', counts['/ugv/navigate/goal'],
              'results', counts['/ugv/navigate/result'], flush=True)


if __name__ == '__main__':
    run(Path(sys.argv[1]), Path(sys.argv[2]), list(map(int, sys.argv[3:])) or range(39))
