"""Exercise the sealed B observation selector and make_plan at fixed recorded poses.

Use a disposable network/PID namespace. No driver, public Action, motion grant,
or action goal. Each case starts a new move_base, never clears a live map.
"""
from collections import deque
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan
from rospy.numpy_msg import numpy_msg
from sensor_msgs.msg import LaserScan
from tf.transformations import quaternion_from_euler

from inputs import G, L, MAP, ODOM, REF, pose, read, target, view
from navigate_server import map_pose
from observations import observation_plan
from self_scan_filter import front_scan_ranges
from slicer_base.motion_guard import MotionGuard, MotionLimits, body_twist_between
from slicer_navigation.observed_space import grid_cell
from slicer_navigation.relative_motion import initial_path_yaw


def transform(parent, child, x, y, yaw):
    msg = TransformStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.transform.translation.x, msg.transform.translation.y = x, y
    q = msg.transform.rotation
    q.x, q.y, q.z, q.w = quaternion_from_euler(0., 0., yaw)
    return msg


def probe(limits, data, local):
    # Identical short requests on the recorded odom pose. These are function
    # arguments, never published and not predictions of TEB or chassis motion.
    a, b = [m for _, m in data[ODOM][-2:]]
    elapsed = (b.header.stamp - a.header.stamp).to_sec()
    assert 0. < elapsed <= .5
    observed = body_twist_between(pose(a), pose(b), elapsed)
    previous = data['/ugv/internal/body_velocity'][-1][1].twist
    prior = previous.linear.x, previous.angular.z
    guard = MotionGuard(limits)
    out = {}
    for name, request in [('straight', (.20, 0.)), ('left', (0., .6)), ('right', (0., -.6))]:
        vel, reason = guard.command(request, prior, .05, pose(b), observed, view(local), local.header.stamp)
        out[name] = [list(vel), reason]
    return out


def test_case(root, prefix, n, kind, output):
    t, goal, stream = read(root / f'start-{n}.bag')
    sx, sy, yaw = pose(stream[MAP][-1][1])
    ox, oy, oa = pose(stream[ODOM][-1][1])
    gx, gy = target(goal, stream[REF][-1][1])
    start = map_pose(sx, sy, yaw)
    tf = tf2_ros.StaticTransformBroadcaster()
    theta = yaw - oa
    c, s = math.cos(theta), math.sin(theta)
    tf.sendTransform([transform('map', 'odom', sx - c*ox + s*oy, sy - s*ox - c*oy, theta),
                      transform('odom', 'base_link', ox, oy, oa)])
    config = prefix / 'share/slicer_navigation/config'
    params = yaml.safe_load((config / 'planner.yaml').read_text())
    params.update(yaml.safe_load((config / 'costmaps.yaml').read_text()))
    assert params['GlobalPlanner']['allow_unknown'] is False and not params['make_plan_clear_costmap']
    motion = yaml.safe_load((prefix / 'share/slicer_bringup/config/motion_c30d_v110_field.yaml').read_text())
    rospy.set_param('/ugv/motion', motion)
    half = math.radians(yaml.safe_load((prefix / 'share/slicer_perception/config/self_filter.yaml')
                                      .read_text())['sensors']['front_fov_deg'] / 2.)
    scan = copy.deepcopy(stream['/scan'][-1][1])
    assert scan.header.frame_id == 'base_link'
    front = copy.copy(scan)
    front.ranges = front_scan_ranges(scan, half)
    scan_pub = rospy.Publisher('/scan', LaserScan, queue_size=1)
    front_pub = rospy.Publisher('/scan_front', LaserScan, queue_size=1)
    gridtype = numpy_msg(OccupancyGrid)
    original = stream[G][-1][1]
    if kind == 'frozen':
        # OccupancyGrid has already quantized inflation. Keep both forbidden
        # costs (99/100) lethal and never add a second inflation layer.
        static = copy.deepcopy(original)
        static.data = np.where(original.data >= 99, 100, original.data).astype(np.int8)
        publisher = rospy.Publisher('/snapshot', gridtype, queue_size=1, latch=True)
        publisher.publish(static)
        params['global_costmap'].update(
            rolling_window=False, plugins=[dict(name='snapshot', type='costmap_2d::StaticLayer')],
            snapshot=dict(map_topic='/snapshot', unknown_cost_value=-1, lethal_cost_threshold=100,
                          track_unknown_space=True, trinary_costmap=False))
    name = f'input_{n}_{kind}'
    ns = '/' + name + '/move_base'
    rospy.set_param(ns, params)
    maps = [deque(maxlen=1), deque(maxlen=1)]
    listeners = [rospy.Subscriber(ns + '/' + what + '_costmap/costmap', gridtype, data.append,
                                  queue_size=1, buff_size=4*1024*1024)
                 for what, data in zip(('global', 'local'), maps)]
    proc = subprocess.Popen([str(prefix / 'lib/slicer_navigation/run_move_base.py'),
                             '__name:=move_base', '__ns:=/' + name, 'cmd_vel:=unused'])
    try:
        deadline = time.monotonic() + 24
        # Repeat this one scan with fresh envelope stamps at a fixed pose.
        # Never substitute later scans or the subsequent vehicle trajectory.
        while True:
            assert proc.poll() is None and time.monotonic() < deadline, (name, proc.poll())
            scan.header.stamp = rospy.Time.now()
            scan_pub.publish(scan)
            front_pub.publish(front)
            time.sleep(.10)
            if all(d and np.any(d[-1].data == 100) for d in maps):
                break
        rospy.wait_for_service(ns + '/make_plan', timeout=5)
        plan = rospy.ServiceProxy(ns + '/make_plan', GetPlan)
        grid, local = [d[-1] for d in maps]
        if kind == 'frozen':
            assert grid.info.width == original.info.width and grid.info.height == original.info.height
            assert np.array_equal(grid.data < 0, original.data < 0)
            assert np.array_equal(grid.data >= 99, original.data >= 99)

        def evaluate(x, y, visited=()):
            i = grid_cell(grid, x, y)
            choice = observation_plan(plan, map_pose, start, map_pose(x, y, yaw), grid, visited)
            points = [(p.pose.position.x, p.pose.position.y) for p in choice.plan.poses]
            costs = [int(grid.data[grid_cell(grid, u, v)]) for u,v in points]
            return dict(goal=[x,y], cost=None if i is None else int(grid.data[i]),
                        kind='none' if not points else ('observation' if choice.observation else 'direct'),
                        route=points, unknown_center_samples=costs.count(-1), tangent=initial_path_yaw(points),
                        length=sum(math.dist(a,b) for a,b in zip(points, points[1:])))

        direct = evaluate(gx, gy)
        tests = dict(recorded=direct)
        if n in (1, 2, 4):
            # Deliberately outside the rolling window. Exclude one proposal
            # only as a query about alternatives, never as an executed route.
            scale = 120 / math.hypot(gx-sx, gy-sy)
            far = sx + scale*(gx-sx), sy + scale*(gy-sy)
            first = tests['beyond'] = evaluate(*far)
            if first['kind'] == 'observation':
                tests['exclude'] = evaluate(*far, visited=[first['route'][-1]])
        meta = dict(goal=n, input=kind, stamp_ns=t.to_nsec(), scan_count=len(scan.ranges),
                    start=[sx,sy,yaw], known=int(np.count_nonzero(grid.data >= 0)),
                    lethal=int(np.count_nonzero(grid.data == 100)),
                    age={k: round((t - stream[k][-1][1].header.stamp).to_sec(),4)
                         for k in (G,L,MAP,ODOM,'/scan')}, queries=tests,
                    guard_logged=probe(MotionLimits(motion), stream, stream[L][-1][1]),
                    guard_cold=probe(MotionLimits(motion), stream, local))
        o = grid.info.origin.position
        np.savez_compressed(output.with_suffix('.npz'), global_grid=grid.data.reshape(
            grid.info.height,grid.info.width), geometry=[o.x, o.y, grid.info.resolution])
        part = output.with_suffix('.part')
        part.write_text(json.dumps(meta, indent=1, allow_nan=False))
        part.replace(output)
        print(name, meta['known'], direct['kind'], round(direct['length'],2), flush=True)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=12)
        for node in listeners + [scan_pub, front_pub]:
            node.unregister()
        if kind == 'frozen':
            publisher.unregister()


if __name__ == '__main__':
    if os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:12130' or Path('/dev/c30d').exists():
        raise SystemExit('Private snapshot test only')
    rospy.init_node('frozen_decisions')
    base, install, out, stop = map(Path, sys.argv[1:5])
    out.mkdir(exist_ok=True)
    for case in sys.argv[5:]:
        number, mode = case.split('-')
        assert mode in ('frozen', 'cold') and 1 <= int(number) <= 8
        result = out / (case + '.json')
        if stop.exists():
            break
        if not result.exists():
            test_case(base, install, int(number), mode, result)
            time.sleep(1.)
