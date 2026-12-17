"""Private numeric cache from the bounded copies produced by slices.py."""
from collections import defaultdict
import gzip
import json
import math
from pathlib import Path
import struct
import sys
import time

import numpy as np
import rosbag
from tf.transformations import euler_from_quaternion

from inputs import MAP, ODOM, G, L, GOAL, MB, REF, LIMIT, pose

U = '/ugv/internal/'
T = MB + 'TebLocalPlannerROS/'
N = '/ugv/navigate/'
TOPICS = {GOAL: 'goal', N+'feedback': 'feedback', N+'result': 'result', N+'cancel': 'cancel',
          MB+'goal': 'leg', MB+'result': 'outcome', MB+'GlobalPlanner/plan': 'plan',
          T+'command': 'teb', T+'local_plan': 'local', T+'global_plan': 'via',
          U+'nav_velocity': 'nav', U+'body_velocity': 'body', U+'guard_debug': 'guard',
          U+'base_status': 'base', U+'mcu_feedback': 'mcu', '/ugv/status': 'status',
          '/gnss/fix': 'antenna', '/gnss/heading': 'dual', '/gnss/fix_quality': 'quality',
          '/lio/base_attitude': 'tilt', REF: 'reference', G: 'global_grid', L: 'local_grid',
          MAP: 'map', ODOM: 'lio', '/odom': 'odom', '/scan': 'scan',
          '/scan_raw': 'raw', '/rosout_agg': 'log', '/cup_nav/emergency_stop': 'estop',
          MB+'recovery_status': 'recovery', MB+'current_goal': 'waypoint'}


def xy(p):
    return p.position.x, p.position.y


def scan(m, footprint):
    r = np.array(m.ranges)
    keep = np.isfinite(r)
    keep[keep] = (r[keep] >= m.range_min) & (r[keep] < m.range_max)
    if not np.any(keep):
        return 0, None, None, None, None
    theta = m.angle_min + np.nonzero(keep)[0] * m.angle_increment
    x, y = r[keep] * np.cos(theta), r[keep] * np.sin(theta)
    left, right = footprint.min(axis=0), footprint.max(axis=0)
    dist = np.hypot(x - np.clip(x, left[0], right[0]), y - np.clip(y, left[1], right[1]))
    idx = np.argmin(dist)
    ahead = (x >= right[0]) & (left[1] <= y) & (y <= right[1])
    return len(dist), dist[idx], x[idx], y[idx], float(min(dist[ahead])) if ahead.any() else None


def entry(kind, m, footprint):
    if kind in ('map', 'lio', 'odom'):
        return (*pose(m), m.twist.twist.linear.x, m.twist.twist.angular.z)
    if kind in ('scan', 'raw'):
        return scan(m, footprint)
    if kind == 'goal':
        g = m.goal
        return (m.goal_id.id, g.mode, g.latitude_deg, g.longitude_deg, *xy(g.local_target.pose),
                g.xy_tolerance_m, g.has_yaw, g.timeout.to_sec(), g.require_geographic_verification)
    if kind == 'feedback':
        f = m.feedback
        return (f.goal_id, f.phase, f.reason, f.remaining_distance_m if f.remaining_distance_valid else None,
                xy(f.projected_target.pose) if f.projected_target_valid else None, f.transform_version)
    if kind == 'result':
        r = m.result
        return (m.status.goal_id.id, r.code, r.reason, r.stopped and r.stop_valid, r.error_source,
                r.position_error_m if r.position_error_valid else None, r.stop_commanded)
    if kind == 'leg':
        return (m.goal_id.id, *xy(m.goal.target_pose.pose), m.goal.target_pose.header.stamp.to_nsec())
    if kind == 'outcome':
        return m.status.goal_id.id, m.status.status, m.status.text
    if kind == 'recovery':
        return (m.current_recovery_number, m.recovery_behavior_name, *xy(m.pose_stamped.pose))
    if kind == 'waypoint':
        return xy(m.pose)
    if kind in ('plan','via','local'):
        points = [xy(p.pose) for p in m.poses]
        distance = sum(math.dist(a,b) for a,b in zip(points,points[1:]))
        return len(points), distance, points if kind == 'plan' else None
    if kind in ('body','nav','teb'):
        return (m.twist.linear.x, m.twist.angular.z,
                m.target_stamp.to_nsec() if kind == 'teb' else getattr(m, 'goal_id', ''))
    if kind == 'base':
        return (m.velocity.header.stamp.to_nsec(), m.velocity_valid, m.velocity.twist.linear.x,
                m.velocity.twist.angular.z, m.stop_valid and m.stopped, m.active_velocity_source,
                m.reason, m.hold, m.manual_override, m.estop, m.base_online, m.nav_goal_id)
    if kind == 'status':
        return m.phase, m.navigation_reason, m.pose_valid, m.goal_id, m.alignment_state
    if kind in ('quality','mcu','guard'):
        d = {v.key:v.value for item in m.status for v in item.values}
        if kind == 'quality':
            return d.get('gga_quality') == '4' and d.get('fresh_rtk_usable') == 'true', d.get('session')
        if kind == 'guard':
            return (m.status[0].message if m.status else '', d.get('trigger',''),
                    *[d.get(k) for k in ('requested_v_mps','requested_w_radps','output_v_mps',
                                         'output_w_radps','costmap_stamp_s','elapsed_ms','source')])
        return tuple(d.get(k) for k in ('body_mcu_tick_us','body_fresh','body_vx_mps','body_wz_rps',
                      'body_target_vx_mps','body_target_wz_rps','wheel_fresh','wheel_pwm_ticks_abcd',
                      'wheel_speed_mm_s_abcd','wheel_voltage_v','body_source'))
    if kind == 'reference':
        p = m.map_from_enu
        return (m.version,m.ready,p.x,p.y,p.theta,m.origin_latitude_deg,m.origin_longitude_deg,
                m.origin_ellipsoid_height_m,m.verification_stamp.to_nsec(),m.verification_x,
                m.verification_y,m.verification_variance_m2)
    if kind == 'tilt':
        q = m.quaternion
        return euler_from_quaternion((q.x,q.y,q.z,q.w))[:2]
    if kind == 'dual':
        return (m.usable,)
    if kind == 'antenna':
        return m.latitude, m.longitude, m.altitude, m.status.status
    if kind == 'cancel':
        return (m.id,)
    if kind == 'estop':
        return (m.data,)
    if kind == 'log' and (m.level >= 4 or 'Observed ' in m.msg or 'No observed' in m.msg) and (
            'move_base' in m.name or 'slicer_navigate' in m.name):
        return m.name, m.msg


def run(base, motion, order, rest, *, field_b=None):
    out = base / 'events'
    out.mkdir(exist_ok=True)
    if field_b is not None:
        manifest = json.loads((field_b/'closed-B.json').read_text())
        assert manifest['candidate'].endswith('-B-47435d20e0a0')
        stop = json.loads((field_b/'window-B.json').read_text())['stop_before_receipt_ns']
        assert stop==1797521163000000000
        assert not (base/'thin').exists()
    for i in order:
        if i < 0 or (field_b is None and i > 38):
            raise ValueError('outside field interval')
        path = (base/'thin' if field_b is None else field_b) / f'field_{i}.bag'
        if field_b is not None:
            assert manifest['segments_bytes'][path.name] == path.stat().st_size
        final = out / f'{i}.json.gz'
        if not path.exists() or final.exists():
            continue
        data = defaultdict(list)
        tick = time.process_time()
        with rosbag.Bag(str(path)) as bag:
            if field_b is None:
                assert bag.get_end_time() <= LIMIT + .000001
            for topic, msg, t in bag.read_messages(topics=list(TOPICS),raw=True):
                if time.process_time() - tick > .07:
                    if (base/'PAUSE').exists():
                        return
                    time.sleep(rest)
                    tick = time.process_time()
                name = TOPICS[topic]
                if field_b is not None and t.to_nsec()>=stop and name not in ('result','cancel'):
                    continue
                if name in ('global_grid','local_grid'):
                    sec, ns = struct.unpack_from('<II', msg[1], 4)
                    data[name].append((t.to_nsec(), sec*10**9+ns))
                    continue
                m = msg[4]().deserialize(msg[1])
                row = entry(name, m, motion)
                if row is None:
                    continue
                stamp = m.header.stamp.to_nsec() if hasattr(m,'header') else t.to_nsec()
                data[name].append((t.to_nsec(),stamp,*row))
        if field_b is None and i == 38:
            assert abs(data['result'][-1][0]*1e-9-LIMIT) < 1e-6
        tmp = final.with_suffix('.part')
        with gzip.open(tmp,'wt',compresslevel=1) as f:
            f.write(json.dumps(data,separators=(',',':')))
        tmp.replace(final)
        print(i, len(data['map']), len(data['scan']), len(data['goal']), len(data['result']), flush=True)


if __name__ == '__main__':
    footprint = np.array(json.loads(Path(sys.argv[2]).read_text())['/ugv/motion']['footprint'])
    run(Path(sys.argv[1]), footprint, list(map(int,sys.argv[4:])) or range(39), float(sys.argv[3]))
