"""Extract native global EKF inputs, no replay to ROS. Outputs stay outside Git."""
import sys
from pathlib import Path
from collections import Counter
import os
import rosbag
from math import atan2, isfinite

TOPICS = {'/odometry/global':'G', '/ugv/localization/gnss_xy':'P',
          '/ugv/localization/gnss_yaw':'Y', '/ugv/internal/wheel_odom':'W',
          '/lio/global_motion':'L', '/ugv/internal/mcu_feedback':'B'}


def yaw(p):
    q = p.orientation
    return atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def extract(path, dest):
    stop = Path(os.environ['A'])/'STOP'
    if dest.exists():
        return
    rows = []
    last = None
    with rosbag.Bag(str(path),'r') as bag:
        for k,m,rx in bag.read_messages(topics=TOPICS):
            if len(rows)%250 == 0 and stop.exists():
                sys.exit(9)
            kind = TOPICS[k]
            t = m.header.stamp.to_nsec()
            if not t:
                continue
            if kind == 'B':
                d = {v.key:v.value for s in m.status for v in s.values}
                tick = d['body_mcu_tick_us']
                if tick == last or d['body_fresh'] != 'True':
                    continue
                last = tick
                obs = (0.,0.,float(d['body_wz_rps']),0.,.1,.1,0.)
            elif kind in ('L','W'):
                assert (m.child_frame_id if kind=='W' else m.header.frame_id) == 'base_link'
                z,c = m.twist.twist,m.twist.covariance
                obs = (z.linear.x,z.linear.y,z.angular.z,c[0],c[7],c[35],c[1])
            else:
                assert m.header.frame_id == 'map'
                p,c = m.pose.pose,m.pose.covariance
                obs = (p.position.x,p.position.y,yaw(p),c[0],c[7],c[35],c[1])
            assert all(map(isfinite,obs))
            rows.append((t,kind,*obs,rx.to_nsec()-t))
    rows.sort(key=lambda row: row[0])
    assert set(TOPICS.values()) == {r[1] for r in rows}
    t0 = rows[0][0]
    tmp = dest.with_suffix('.tmp')
    with tmp.open('w') as f:
        for t,k,*r in rows:
            print((t-t0)*1e-9,k,*r,file=f)
    tmp.replace(dest)
    print(path.parent.name, Counter(r[1] for r in rows), flush=True)


if __name__ == '__main__':
    for p in sorted(map(Path,sys.argv[1:]),key=lambda p: p.stat().st_size):
        extract(p,Path('geo-'+p.parent.name+'.txt'))
