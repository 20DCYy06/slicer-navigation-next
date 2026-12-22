"""Extract the immediately preceding TEB path for each post-stop comparison.

No ROS master. Only paths received *before* the new command computation. The
first command must have a matching solve, grid and measured twist in series.py.
"""
import argparse
import csv
import json
from math import atan2, cos, sin, hypot
from pathlib import Path
import struct

import genpy
import numpy as np
import rosbag
from series import path, sessions, T


def previous(root, segs, stamp, seq):
    for r in sorted((r for r in segs if r['session'] == root.name),
                    key=lambda r: float(r['start']), reverse=True):
        if float(r['start']) >= stamp/1e9:
            continue
        last = None
        with rosbag.Bag(str(root/r['file'])) as bag:
            for _, msg, rt in bag.read_messages(topics=[T+'local_plan'],
                    end_time=genpy.Time(*divmod(stamp-1, 10**9))):
                last = (msg, rt.to_nsec())
        if last is not None:
            msg, recv = last
            if msg.header.seq != seq-1 or max(msg.header.stamp.to_nsec(), recv) >= stamp:
                raise ValueError(('not an adjacent, causal path', seq, msg.header.seq, stamp, recv))
            return path(msg), recv
    raise LookupError(('missing previous path', root.name, seq))


def extract(q, task, records, out, lab=False):
    segs, tasks = sessions(q, lab)
    root = q/'runs'/tasks[task]['session']
    src = records/task
    with src.with_suffix('.csv').open() as stream:
        f = next(csv.DictReader(stream))
    with src.with_suffix('.bin').open('rb') as stream:
        t = struct.unpack('<d', stream.read(8))[0]
    if abs(t - float(f['elapsed'])) > 1.e-5 or not f['obstacles']:
        raise ValueError('not the first command')
    stamp = int(f['stamp'])
    seq = int(f['seq'])
    prev, recv = previous(root, segs, stamp, seq)
    if len(prev)<2 or not np.isfinite(prev).all():
        raise ValueError('invalid history')
    p = prev[-1]
    gap = hypot(float(f['goal_x'])-p[0], float(f['goal_y'])-p[1])
    diff = float(f['goal_yaw'])-p[2]
    dyaw = abs(atan2(sin(diff),cos(diff)))
    cfg = json.loads(src.with_suffix('.json').read_text())
    meta = dict(task=task, prev_seq=seq-1, curr_seq=seq, age_s=round((stamp-recv)*1e-9,5),
                prev_n=len(prev), goal_diff_m=round(gap,6), goal_diff_rad=round(dyaw,6),
                eligible=gap < cfg['force_reinit_new_goal_dist'] and dyaw < cfg['force_reinit_new_goal_angular'],
                field_n=int(f['pose_n']), field_ms=float(f['age_ms']), start_s=t)
    prefix = out/task
    tmp = prefix.with_suffix('.tmp')
    np.savetxt(tmp, prev, fmt='%.17g')
    tmp.replace(prefix.with_suffix('.band'))
    tmp.write_text(json.dumps(meta, indent=2)+'\n')
    tmp.replace(prefix.with_suffix('.json'))
    return meta


if __name__ == '__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('archive',type=Path)
    ap.add_argument('records',type=Path)
    ap.add_argument('out',type=Path)
    ap.add_argument('tasks',nargs='+')
    ap.add_argument('--lab',action='store_true')
    args=ap.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    for task in args.tasks:
        print(extract(args.archive,task,args.records,args.out,args.lab),flush=True)
