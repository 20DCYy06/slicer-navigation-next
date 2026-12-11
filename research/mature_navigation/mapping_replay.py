"""Feed two archived old 2D scan windows into a persistent OctoMap via recorded TF."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import rosbag

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'hierarchical_se2'))
from prepare_scenes import interpolate_tf, recorded_inputs, transform_pose


def recorded_laser_origin(path):
    offsets = set()
    with rosbag.Bag(str(path)) as bag:
        for _, msg, _ in bag.read_messages(topics=['/tf_static']):
            for tf in msg.transforms:
                if (tf.header.frame_id.strip('/'), tf.child_frame_id.strip('/')) == ('base_link', 'laser_link'):
                    translation = tf.transform.translation
                    offsets.add((translation.x, translation.y, translation.z))
    if len(offsets) != 1 or not np.isfinite(next(iter(offsets))).all():
        raise ValueError(f'{path} must contain one finite static base_link → laser_link origin')
    return offsets.pop()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    binary = HERE/'build/mapping_replay'
    binary.parent.mkdir(exist_ok=True)
    subprocess.run(['g++', '-O3', '-std=c++17', HERE/'mapping_replay.cpp',
                    '-loctomap', '-loctomath', '-o', binary], check=True)
    for key in ('metal', 'white-wall-plastic'):
        _, _, _, _, _, scans, transforms, meta = recorded_inputs(args.data, key)
        bag = next(path for path in meta['source'] if path.endswith('.bag'))
        laser = recorded_laser_origin(args.data / bag)
        rows = []
        for scan in scans:
            if scan.header.frame_id.strip('/') != 'base_link':
                raise ValueError(scan.header.frame_id)
            stamp = scan.header.stamp.to_sec()
            a = interpolate_tf(transforms['map','odom'], stamp)
            b = interpolate_tf(transforms['odom','base_link'], stamp)
            if a is None or b is None:
                continue
            base = transform_pose(a, b)
            bx, by, h = base
            sx, sy, _ = transform_pose(base, (laser[0], laser[1], 0.0))
            r = np.asarray(scan.ranges)
            angle = scan.angle_min + np.arange(r.size)*scan.angle_increment + h
            keep = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
            # /scan already expresses the binned endpoints in base_link.
            x, y = bx+r[keep]*np.cos(angle[keep]), by+r[keep]*np.sin(angle[keep])
            rows.append(f'{sx} {sy} {len(x)}\n')
            rows.extend(f'{px} {py}\n' for px, py in zip(x, y))
        result = subprocess.run([binary, args.out/f'{key}.ot'], text=True, input=''.join(rows),
                                check=True, stdout=subprocess.PIPE, env=dict(os.environ, OMP_NUM_THREADS='1'))
        report = dict(json.loads(result.stdout), **meta, retained_frame='map', resolution=.05,
                      ray_origin_frame='laser_link', laser_origin_in_base_m=laser,
                      endpoint_frame='base_link')
        (args.out/f'{key}.json').write_text(json.dumps(report, indent=2))
        print(key, result.stdout.strip())

if __name__ == '__main__':
    main()
