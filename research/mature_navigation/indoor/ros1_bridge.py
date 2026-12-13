#!/usr/bin/env python3
"""ROS1 navigation owner with a private Nav2 child, or a Hold-only shadow observer."""
import argparse
import base64
from collections import deque
import json
import math
import os
import re
from pathlib import Path
import subprocess
import sys
import threading
import time

import numpy as np
import message_filters
import rospy
from rospy.numpy_msg import numpy_msg
import tf2_ros
import yaml
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from slicer_interfaces.msg import NavigateToPointGoal, NavigateToPointResult, UgvStatus
from slicer_navigation.msg import PlannerVelocity

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO/'src/slicer_base/src'))
sys.path.insert(0, str(REPO/'src/slicer_navigation/scripts'))
sys.path.insert(0, str(HERE.parent))
from mission import FrontierTargets
from navigate_server import NAVIGATION_INPUT_ERROR, NavigationServer, map_pose, fresh
from slicer_navigation.arrival_check import yaw_of
from slicer_base.motion_guard import (GuardTrace, MotionGuard, MotionLimits, footprint_clear, observation_resolution,
                                      c30d_body_velocity as executable_body_velocity)


OBSERVED = '/ugv/research/observed'
OBSERVED_ODOM = '/ugv/research/observed_odom'
MAPPED = '/ugv/research/map'
LOCAL_COSTS = '/ugv/research/nav2/local_costmap'
GLOBAL_COSTS = '/ugv/research/nav2/global_costmap'
POINT_RADIUS = .08
GridArray = numpy_msg(OccupancyGrid)
SEALED = 'Observed walls disconnect the requested destination'
NO_APPROACH = 'No reachable observed frontier'
BLOCKED_SWEEP = 'First command still blocked on the latest observation'


def state_xy(th):
    t = th.transform.translation
    return [t.x, t.y, yaw_of(th.transform.rotation)]


def grid_payload(msg, cells):
    info = msg.info
    p = info.origin.position
    return dict(frame=msg.header.frame_id, resolution=info.resolution, w=info.width,
                h=info.height, origin=[p.x, p.y, yaw_of(info.origin.orientation)],
                data=base64.b64encode(cells.tobytes()).decode('ascii'))


def lower_cost_point(grid, target, radius):
    """Propose a cell on the published Nav2 costmap. Smac still has to reach it."""
    info = grid.info
    ox, oy = info.origin.position.x, info.origin.position.y
    res = info.resolution
    i, j = math.floor((target.x-ox)/res), math.floor((target.y-oy)/res)
    if not (0 <= i < info.width and 0 <= j < info.height):
        return None
    # OccupancyGrid projection: unknown -1, inscribed 99, lethal 100.
    ceiling = min(99, grid.data[j*info.width+i])
    n = math.ceil(radius/res)
    choices = []
    for row in range(max(0, j-n), min(info.height, j+n+1)):
        for col in range(max(0, i-n), min(info.width, i+n+1)):
            cost = grid.data[row*info.width+col]
            # Preserve the click's sub-cell position. Snapping every sample to
            # a cell center puts the lattice cost lookup on a rounding boundary.
            dx, dy = (col-i)*res, (row-j)*res
            offset = math.hypot(dx, dy)
            if 0 <= cost < ceiling and offset <= radius:
                choices.append((cost, offset, target.x+dx, target.y+dy))
    return min(choices)[2:] if choices else None


class IndoorServer(NavigationServer):
    def __init__(self, *args, **kwargs):
        params = yaml.safe_load((HERE/'jazzy_nav.yaml').read_text())
        self.lookahead = params['controller_server']['ros__parameters']['FollowPath']['lookahead_dist']
        self.route_for = self.ranking = None
        super().__init__(*args, **kwargs)
        self.observed = message_filters.Subscriber(OBSERVED, GridArray, queue_size=1, buff_size=4194304)
        self.pair = message_filters.TimeSynchronizer([self.move_base.plan_input, self.observed], 4)
        self.pair.registerCallback(self.cache_pair)

    def cache_pair(self, belief, current):
        if (belief.header.frame_id == current.header.frame_id == 'map' and
                belief.info.resolution == current.info.resolution):
            self.ranking = belief, current

    @staticmethod
    def observation_grid(local):
        meta = local.info
        raw = np.asarray(local.data, 'i1')
        return dict(origin=(meta.origin.position.x, meta.origin.position.y, 0.),
                    resolution=observation_resolution(meta.resolution),
                    width=meta.width, height=meta.height, data=np.where(raw == 50, -1, raw))

    def reassess(self, local, pose, probe, allow_view):
        # A retry starts from measured rest. Use the old request only to veto
        # a retry, never to issue a command or give permission to move.
        grid = self.observation_grid(local)
        trace = GuardTrace()
        _, reason = MotionGuard(self.move_base.limits).command(
            probe, (0., 0.), .05, pose, (0., 0., 0.), grid, local.header.stamp, trace)
        self.move_base.record(type='probe', at=pose, command=probe,
                              map_stamp=local.header.stamp.to_nsec(), reason=reason)
        if not reason:
            return None
        if (allow_view and probe[1] and trace.trigger == 'output' and
                trace.checks['output'].cause == 'unknown'):
            # The front face swept through one lookahead must be observed now.
            # This only nominates an intermediate goal for Smac, RPP and the mux.
            xs, ys = zip(*self.move_base.limits.footprint)
            a, b = max(xs), max(xs) + self.lookahead
            strip = ((a, min(ys)), (b, min(ys)), (b, max(ys)), (a, max(ys)))
            if footprint_clear(pose, strip, grid):
                x, y, yaw = pose
                return 'observe', (x + self.lookahead * math.cos(yaw), y + self.lookahead * math.sin(yaw), yaw)
        return 'blocked', None

    def select(self, task, now, pair, pose, previous=None):
        g = task.target.pose.position
        self.query_stamp = pair[0].header.stamp
        search, request = self.frontiers, self.probe
        first_retry = task.retries == 1

        def choose():
            if request is not None and previous is None:
                alternate = self.reassess(pair[1], pose, request, first_retry)
                if alternate:
                    return alternate
            return search.approach(pair, pose, (g.x, g.y), self.move_base.limits.footprint,
                                   now, previous, self.lookahead)

        return self.planning_services.submit(choose)

    def prepare_position(self, task, now):
        if self.route_for is not task:
            self.route_for = task
            self.frontiers = FrontierTargets()
            self.refusal = self.probe = self.pending = None
        pair, pose = self.ranking, self.move_base.origin_pose
        if pair is None or pose is None or not fresh(pair[0].header.stamp, .5):
            if self.planning_ready_expired(task, now):
                self.begin_stop(task, NavigateToPointResult.LOCALIZATION_UNAVAILABLE, NAVIGATION_INPUT_ERROR)
            return False
        if task.start_plan is None:
            task.start_plan = self.select(task, now, pair, pose)
            return False
        if not task.start_plan.done:
            return False
        if task.start_plan.error:
            self.begin_stop(task, NavigateToPointResult.NO_PATH, str(task.start_plan.error))
            return False
        kind, point = task.start_plan.value
        if kind == 'blocked':
            self.begin_stop(task, NavigateToPointResult.NO_PATH, BLOCKED_SWEEP)
            return False
        self.probe = None
        if kind == 'direct':
            return True
        self.move_base.record(type=kind, at=pose, map_stamp=self.query_stamp.to_nsec(), target=point)
        if point is None:
            self.begin_stop(task, NavigateToPointResult.NO_PATH, SEALED if kind == 'sealed' else NO_APPROACH)
            return False
        task.planning_target = map_pose(*point)
        return True

    def drive(self, task, now, base):
        if task.move_sent:
            if (task is self.route_for and base.nav_goal_id == task.authority_id and
                    base.reason.startswith('HARD_STOP') and not base.reason.startswith('HARD_STOP SENSOR_STALE')):
                self.refusal = base.header.stamp
        elif (task.goal.mode == NavigateToPointGoal.LOCAL_POSE and not task.requires_yaw and
              task.planning_target is None and not self.prepare_position(task, now)):
            return
        super().drive(task, now, base)

    def confirm_stop(self, task, now):
        # A transient observation gap while braking forbids correction. Once
        # authority has been released, the stopped pose can still prove arrival.
        reason = task.settle_guard_reason
        if (reason and reason == task.reason and not task.motion_kind and not task.external_stop
                and task.stop_code in (NavigateToPointResult.NO_PATH, NavigateToPointResult.LOCALIZATION_UNAVAILABLE)
                and task.goal.mode == NavigateToPointGoal.LOCAL_POSE
                and (reason.startswith('HARD_STOP SENSOR_STALE') or reason.endswith('braking sweep: unknown)'))
                and now < min(task.deadline, task.stop_deadline)):
            with self.dispatch_lock:
                base = self.base
                if (self.admitted_goal == task.owner and not self.control_failure(base, task)
                        and not base.nav_goal_id and base.active_velocity_source == 'zero'
                        and self.stop_confirmed(task, base)):
                    if task.stop_observed_at is None:
                        task.stop_observed_at = base.velocity.header.stamp
                    sample = self.pose
                    stamp, arrived = self.settled_pose(task)
                    local = self.ranking and self.ranking[1]
                    if (stamp is None or sample is not self.pose or stamp < task.stop_observed_at or local is None
                            or local.header.stamp <= task.stop_stamp or not fresh(local.header.stamp, .5)
                            or not fresh(self.scan_stamp, .5)):
                        return
                    pose = sample.pose.pose
                    at = pose.position.x, pose.position.y, yaw_of(pose.orientation)
                    # Only the space already occupied at rest. No new swept area.
                    if arrived and footprint_clear(at, self.move_base.limits.footprint,
                                                   self.observation_grid(local), unknown=False):
                        self.move_base.record(type='stopped_at_goal', at=at, guard=reason,
                                              stop_stamp=task.stop_observed_at.to_nsec(),
                                              pose_stamp=stamp.to_nsec(), map_stamp=local.header.stamp.to_nsec())
                        task.settle_guard_reason = ''
                        task.stop_code = NavigateToPointResult.SUCCESS
        super().confirm_stop(task, now)

    def resume_settling_motion(self, task, now):
        if task is self.route_for:
            if task.start_plan and task.planning_target:
                p = task.planning_target.pose.position
                self.frontiers.exclude((p.x, p.y), now+35.)
                task.planning_target = None
            task.start_plan = self.pending = self.refusal = None
        super().resume_settling_motion(task, now)

    @staticmethod
    def tolerances(task, *, approaching=False):
        xy, yaw = NavigationServer.tolerances(task, approaching=approaching)
        if task.goal.mode != NavigateToPointGoal.LOCAL_POSE or task.requires_yaw:
            return xy, yaw
        # A larger explicit radius allows nearby parking only after a blocked
        # plan. Aim at the original click first, even for a very short trip.
        if task.goal.xy_tolerance_m and (approaching or task.planning_target is None):
            xy = min(xy, POINT_RADIUS)
        if approaching:
            xy -= min(.01, .2 * xy)  # allow for drift during the measured stop
        return xy, yaw

    def align_start_heading(self, task, now, base):
        return True  # Initial motion comes from the selected native controller.

    def navigation_pose(self, task, now):
        if (not task.move_sent or task.goal.mode != NavigateToPointGoal.LOCAL_POSE
                or self.current_grid() is None or self.pose is None):
            return super().navigation_pose(task, now)
        # Keep the active action only as long as the private Nav2 input budget.
        # Guard, ownership changes and cancellation remain independent.
        bridge = self.move_base
        with bridge.lock:
            pose = self.current_pose()
            if pose and fresh(self.scan_stamp, .5) and bridge.inputs_fresh(grid_limit_ns=500_000_000):
                if bridge.active is not None and bridge.sent_at is None:
                    bridge.sent_at = rospy.Time.now()  # new cutoff for both command gates
                    bridge.record(type='inputs_resumed', gen=bridge.active, after_ns=bridge.sent_at.to_nsec())
                return pose
            stamps = dict(scan=self.scan_stamp, lio=self.lio_stamp, pose=self.pose.header.stamp,
                          state=stamp_from_ns(bridge.last_state_ns), grid=stamp_from_ns(bridge.last_grid_ns))
            if bridge.sent_at is not None:
                bridge.sent_at = None
                bridge.record(type='inputs_paused', gen=bridge.active,
                              stamps_ns={k: v.to_nsec() for k, v in stamps.items()})
        self.ownership.disarm(task.owner)
        task.velocity_armed = False
        with self.dispatch_lock:
            if self.admitted_goal == task.owner:
                self.publish_motion_velocity(task.authority_id, 0., 0.)
        if not all(fresh(stamp, 1.) for stamp in stamps.values()):
            self.begin_stop(task, NavigateToPointResult.LOCALIZATION_UNAVAILABLE, NAVIGATION_INPUT_ERROR)
        return None

    def watch_tracking(self, task):
        # Only intermediate exploration targets may change under the same action.
        if task is not self.route_for or not task.start_plan or not task.planning_target:
            return
        pair, link = self.ranking, self.move_base
        if self.pending is None:
            if pair is None or pair[0].header.stamp <= self.query_stamp or not fresh(pair[0].header.stamp, .5):
                return
            old = task.planning_target.pose.position
            kind, first = task.start_plan.value
            if kind == 'observe' and first[:2] == (old.x, old.y):
                # The original route is still connected, but its first turn was
                # rejected. Reconsider it after the viewpoint has changed.
                x, y, _ = link.origin_pose
                if math.hypot(old.x - x, old.y - y) > self.lookahead / 2:
                    return
            self.pending = self.select(task, time.monotonic(), pair, link.origin_pose, (old.x, old.y))
            return
        if not self.pending.done:
            return
        reply, self.pending = self.pending, None
        if reply.error or not fresh(self.query_stamp, .5):
            return
        kind, point = reply.value
        if kind == 'sealed':
            self.begin_stop(task, NavigateToPointResult.NO_PATH, SEALED)
            return
        if point is None:
            return  # Finish the old approach while it remains valid.
        with link.lock:
            if not link.ready() or link.active is None:
                return
            event = dict(type='handoff', gen=link.active, x=point[0], y=point[1])
            link.record(**event, at=link.origin_pose, map_stamp=self.query_stamp.to_nsec(), final=kind == 'direct')
            link.send(event)
        task.planning_target = None if kind == 'direct' else map_pose(*point)

    def retry_navigation(self, task, code, reason, base):
        if task.motion_kind:
            return super().retry_navigation(task, code, reason, base)
        if task is not self.route_for or code != NavigateToPointResult.NO_PATH:
            return False
        outcome = self.move_base.native_result or {}
        blocked = task.move_sent and outcome.get('path_blocked')
        delayed = task.move_sent and outcome.get('no_progress') and self.refusal and fresh(self.refusal, .5)
        if not (blocked or delayed) and reason not in (SEALED, NO_APPROACH, BLOCKED_SWEEP):
            return False
        via = task.planning_target
        if via and not task.start_plan:
            return False  # Already tried the one permitted nearby stop.
        if not super().retry_navigation(task, code, reason, base):
            return False
        if delayed:
            self.probe = self.move_base.last_candidate
        self.refusal = self.pending = task.planning_target = None
        if blocked and via:
            pos = via.pose.position
            self.frontiers.exclude((pos.x, pos.y), time.monotonic()+35.)
        if blocked and not via and task.retries == 1 and task.goal.xy_tolerance_m > POINT_RADIUS:
            grid = self.move_base.global_costs
            if grid and grid.header.frame_id == 'map' and fresh(grid.header.stamp, 1.5):
                radius = min(.20, task.goal.xy_tolerance_m) - POINT_RADIUS
                point = lower_cost_point(grid, task.target.pose.position, radius)
                if point:
                    task.planning_target = map_pose(*point, 0.)
                    task.reason = "Trying a lower-cost point within the requested position tolerance"
        self.move_base.record(type='wait_opening', retry=task.retries, delayed=bool(delayed),
                              blocked=bool(blocked), reason=reason)
        return True


class Bridge:
    def __init__(self, folder, limits, shadow=False):
        folder.mkdir(parents=True, exist_ok=True)
        self.shadow = shadow
        self.folder = folder
        self.log_offsets = {}
        self.limits = limits
        self.command_callback = None
        self.audit_lock = threading.Lock()
        self.audit = (folder/'bridge.jsonl').open('w', buffering=1)
        self.lock = threading.RLock()
        self.out = threading.Condition()
        self.events = deque()
        self.latest = {}
        self.closed = False
        self.operational = False
        self.gen = 0
        self.active = self.retiring = self.sent_at = None
        self.result = (None, '')
        self.error = ''
        self.goal_tolerance = (.14, math.pi+.01)
        self.origin_pose = None
        self.last_state_ns = self.last_grid_ns = 0
        self.base = None
        self.hold_interrupted = False
        self.first_nonzero = None
        self.guard_reasons = {}
        self.native_result = None
        self.global_costs = None
        self.last_map_audit = 0
        self.first_map = self.last_map = None
        self.raw_grid = None
        self.counts = dict(paths=0, commands=0, nonzero=0, guard_allowed=0, guard_blocked=0,
                           start_blocked=0, cruise_blocked=0)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.path_pub = rospy.Publisher('/ugv/research/nav2/path', RosPath, queue_size=1)
        self.costmap_pubs = {
            'local': rospy.Publisher(LOCAL_COSTS, GridArray, queue_size=1),
            'global': rospy.Publisher(GLOBAL_COSTS, GridArray, queue_size=1),
        }
        self.candidate_pub = rospy.Publisher('/ugv/research/nav2/candidate_velocity', TwistStamped, queue_size=5)
        self.log = (folder/'jazzy.log').open('w')
        self.proc = subprocess.Popen(
            [str(HERE.parent/'nav2_in_image.sh'), str(folder.resolve()), 'python3', '-u',
             '/study/indoor/jazzy.py', '--emit-costmaps'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, text=True,
            bufsize=1, start_new_session=True)
        self.record(type='startup', worker_pid=self.proc.pid, shadow=shadow, footprint=limits.footprint,
                    max_v=limits.max_linear_mps,max_w=limits.max_angular_rps)
        rospy.on_shutdown(self.close)
        if shadow:
            from importlib.util import module_from_spec, spec_from_file_location
            spec = spec_from_file_location('research_mux_node', REPO/'src/slicer_base/scripts/velocity_mux.py')
            module = module_from_spec(spec)
            spec.loader.exec_module(module)
            rospy.set_param('~costmap_topic', OBSERVED)
            rospy.set_param('~lio_topic', '/lio/odom')
            rospy.set_param('~grid_freshness_s', .25)
            self.guard = module.Guard(limits,trace_previous=True)
        self.plan_input = message_filters.Subscriber(MAPPED, GridArray, queue_size=1, buff_size=4194304)
        self.local_input = message_filters.Subscriber(OBSERVED_ODOM, GridArray, queue_size=1, buff_size=4194304)
        self.map_pair = message_filters.TimeSynchronizer([self.plan_input, self.local_input], 4)
        self.map_pair.registerCallback(self.on_grid)
        self.inputs = [
            rospy.Subscriber('/odom', Odometry, self.on_odom, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber('/ugv/internal/base_status', UgvStatus, self.on_base, queue_size=1)]
        threading.Thread(target=self.write_loop, daemon=True).start()
        threading.Thread(target=self.read_loop, daemon=True).start()

    def record(self, **fields):
        with self.audit_lock:
            self.audit.write(json.dumps(dict(wall=time.time(), **fields), allow_nan=False)+'\n')

    def send(self, msg, sensor=False):
        with self.out:
            if self.closed:
                return
            if sensor:
                self.latest[msg['type']] = msg
            else:
                self.events.append(msg)
            self.out.notify()

    def write_loop(self):
        try:
            while True:
                with self.out:
                    self.out.wait_for(lambda: self.events or self.latest or self.closed)
                    if self.closed:
                        break
                    batch = list(self.events) + list(self.latest.values())
                    self.events.clear()
                    self.latest.clear()
                for item in batch:
                    self.proc.stdin.write(json.dumps(item, separators=(',', ':'), allow_nan=False)+'\n')
                self.proc.stdin.flush()
        except (BrokenPipeError, OSError, ValueError) as exc:
            self.fail(str(exc))

    def read_loop(self):
        try:
            for line in self.proc.stdout:
                msg = json.loads(line)
                kind = msg['type']
                if kind == 'grid':
                    self.native_grid(msg)
                elif kind == 'ready':
                    self.record(type='ready')
                    with self.lock:
                        self.operational = True
                elif kind == 'fault':
                    self.fail(msg['detail'])
                elif kind == 'result':
                    self.record(**msg)
                    with self.lock:
                        if self.retiring == msg['gen']:
                            self.retiring = None
                        if self.active == msg['gen']:
                            self.native_result = msg
                            code = {'succeeded':GoalStatus.SUCCEEDED,'canceled':GoalStatus.PREEMPTED,
                                    'failed':GoalStatus.ABORTED}[msg['status']]
                            self.result = code, msg['detail']
                elif kind == 'cmd':
                    self.command(msg)
                elif kind == 'path':
                    self.path(msg)
        except (ValueError, OSError, TypeError, KeyError) as exc:
            self.fail(str(exc))
        finally:
            self.fail('private Nav2 child disconnected')

    def fail(self, detail):
        with self.lock:
            if self.closed or self.error:
                return
            self.error = detail
            self.operational = False
            self.result = GoalStatus.ABORTED, detail
            self.record(type='fault', detail=detail)
        rospy.logerr('Indoor navigation backend: %s', detail)

    def close(self):
        with self.out:
            if self.closed:
                return
            self.closed = True
            self.out.notify_all()
        # The vehicle owner and Mux independently expire this source on shutdown.
        # Signal the namespace wrapper; --die-with-parent tears down its children.
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.log.close()

    def on_grid(self, msg, local):
        i = msg.info
        if (msg.header.frame_id != 'map' or local.header.frame_id != 'odom'
                or msg.header.stamp != local.header.stamp or not fresh(msg.header.stamp, 1.5)):
            return
        for grid in (msg, local):
            if (not math.isclose(grid.info.resolution, .05, abs_tol=1e-6) or len(grid.data) == 0
                    or len(grid.data) != grid.info.width * grid.info.height):
                return
        data = np.asarray(msg.data, dtype=np.int8)
        immediate = np.asarray(local.data, dtype=np.int8)
        if not all(np.all((g == -1) | (g == 0) | (g == 100)) for g in (data, immediate)):
            return
        stamp = msg.header.stamp.to_nsec()
        with self.lock:
            if stamp <= self.last_grid_ns:
                return
            self.last_grid_ns = stamp
            if self.shadow:
                origin = i.origin.position
                self.raw_grid = (data, i.width, i.height, i.resolution, origin.x, origin.y)
                if stamp-self.last_map_audit >= 1_000_000_000:
                    known = int(np.count_nonzero(data >= 0))
                    blocked = int(np.count_nonzero(data == 100))
                    m = dict(stamp_ns=stamp,w=i.width,h=i.height,origin_xy=[origin.x,origin.y],
                             resolution=i.resolution,known=known,occupied=blocked,
                             unknown=len(data)-known,known_fraction=known/len(data),
                             free_fraction=(known-blocked)/len(data),occupied_fraction=blocked/len(data))
                    self.first_map = self.first_map or m
                    self.last_map = m
                    self.record(type='observed',net_known_cells=known-self.first_map['known'],**m)
                    self.last_map_audit = stamp
        self.send(dict(type='grid', stamp_ns=stamp, **grid_payload(msg, data),
                       local=grid_payload(local, immediate)), sensor=True)

    def on_odom(self, msg):
        stamp = msg.header.stamp
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link' or not fresh(stamp, .45):
            return
        try:
            map_odom = state_xy(self.buffer.lookup_transform('map','odom',stamp,rospy.Duration(.08)))
            odom_base = state_xy(self.buffer.lookup_transform('odom','base_link',stamp,rospy.Duration(.08)))
        except tf2_ros.TransformException:
            return
        v = msg.twist.twist
        speed = [v.linear.x,v.angular.z]
        if not all(map(math.isfinite, map_odom+odom_base+speed)):
            return
        x,y,a = map_odom
        bx,by,ba = odom_base
        with self.lock:
            if stamp.to_nsec() <= self.last_state_ns:
                return
            self.origin_pose = x+bx*math.cos(a)-by*math.sin(a), y+bx*math.sin(a)+by*math.cos(a), a+ba
            if self.last_state_ns == 0:
                self.record(type='first_state',stamp_ns=stamp.to_nsec(),map_odom=map_odom,
                            odom_base=odom_base,velocity=speed)
            self.last_state_ns = stamp.to_nsec()
        self.send(dict(type='state', stamp_ns=stamp.to_nsec(), map_odom=map_odom, odom_base=odom_base,
                       velocity=speed),sensor=True)

    def native_grid(self, msg):
        grid = GridArray()
        grid.header.frame_id = msg['frame']
        grid.header.stamp = stamp_from_ns(msg['stamp_ns'])
        grid.info.width,grid.info.height,grid.info.resolution = msg['w'],msg['h'],msg['resolution']
        x,y,a = msg['origin']
        grid.info.origin.position.x,grid.info.origin.position.y = x,y
        grid.info.origin.orientation.z,grid.info.origin.orientation.w = math.sin(a/2),math.cos(a/2)
        cells = np.frombuffer(base64.b64decode(msg['data'],validate=True), np.int8)
        if len(cells) != grid.info.width*grid.info.height:
            raise ValueError('invalid native costmap length')
        grid.data = cells
        if msg['which'] == 'global':
            self.global_costs = grid
        self.costmap_pubs[msg['which']].publish(grid)

    def native_warnings(self):
        warnings = {}
        for role,offset in self.log_offsets.items():
            log = self.folder/(role+'.log')
            if not log.exists():
                continue
            with log.open('rb') as stream:
                stream.seek(max(offset, log.stat().st_size - 65536))
                lines = stream.read().decode(errors='replace').splitlines()
            messages = [re.sub(r'\x1b\[[0-9;]*m','',s) for s in lines
                        if any(mark in s for mark in ('[WARN]', '[ERROR]', '[FATAL]'))]
            if messages:
                warnings[role] = messages[-5:]
        return warnings

    def on_base(self, msg):
        if self.shadow:
            connection = getattr(msg, '_connection_header', {}) or {}
            if connection.get('callerid') != '/slicer_velocity_mux' or connection.get('latching','0') != '0':
                return
            self.guard.note_feedback(msg, shadow=True)
        with self.lock:
            self.base = msg
            if self.shadow and self.active is not None and not self.held():
                self.hold_interrupted = True
                self.cancel()

    def held(self):
        b = self.base
        return bool(b and b.hold and b.base_online and b.stopped and b.stop_valid
                    and b.velocity_valid and not b.manual_override and not b.estop
                    and not b.nav_goal_id and b.active_velocity_source == 'zero'
                    and fresh(b.velocity.header.stamp,.5) and fresh(b.header.stamp,.5))

    def inputs_fresh(self, grid_limit_ns=750_000_000):
        now = rospy.Time.now().to_nsec()
        return (0 <= now-self.last_state_ns <= 450_000_000 and
                0 <= now-self.last_grid_ns <= grid_limit_ns)

    def ready(self):
        with self.lock:
            return bool(self.operational and not self.error and self.inputs_fresh()
                        and self.retiring is None and (not self.shadow or self.held()))

    def configure(self, xy, yaw):
        with self.lock:
            self.goal_tolerance = xy,yaw

    def start(self, target):
        with self.lock:
            if not self.ready():
                raise RuntimeError('Nav2 or fresh observations unavailable')
            self.gen += 1
            self.last_candidate = None
            self.active = self.gen
            self.native_result = None
            if self.shadow:
                self.guard.start_generation(self.gen)
            self.sent_at = rospy.Time.now()
            self.target_stamp = target.header.stamp
            xy,yaw_tol = self.goal_tolerance
            has_yaw = yaw_tol <= math.pi
            yaw = yaw_of(target.pose.orientation)
            p = target.pose.position
            if not has_yaw and self.origin_pose is not None:
                x,y,_ = self.origin_pose
                yaw = math.atan2(p.y-y,p.x-x)
            self.result = GoalStatus.ACTIVE, ''
            event = dict(type='goal', gen=self.active, x=p.x,y=p.y, yaw=yaw,has_yaw=has_yaw,
                         xy_tol=xy,yaw_tol=yaw_tol)
            if self.shadow and self.raw_grid is not None:
                for role in ('planner_server','controller_server','bt_navigator'):
                    log = self.folder/(role+'.log')
                    self.log_offsets[role] = log.stat().st_size if log.exists() else 0
                cells,width,height,r,ox,oy = self.raw_grid
                ix,iy = math.floor((p.x-ox)/r), math.floor((p.y-oy)/r)
                value = int(cells[iy*width+ix]) if 0<=ix<width and 0<=iy<height else None
                self.record(type='shadow_target',gen=self.active, pose=self.origin_pose, goal_xy=[p.x,p.y],
                            occupancy=value,grid_stamp_ns=self.last_grid_ns)
            self.record(**event)
            self.send(event)

    def state(self):
        with self.lock:
            if self.error or not self.inputs_fresh():
                return GoalStatus.ABORTED,self.error or 'stale TF odometry or observed grid'
            return self.result

    def cancel(self):
        with self.lock:
            if self.active is not None:
                gen = self.active
                self.active = None
                if self.result[0] == GoalStatus.ACTIVE:
                    self.retiring = gen
                self.send(dict(type='cancel',gen=gen))
                self.record(type='cancel',gen=gen)
            self.sent_at = None

    def command(self, data):
        stamp = stamp_from_ns(data['stamp_ns'])
        v,w = data['v'],data['w']
        with self.lock:
            if (self.active != data['gen'] or self.result[0] != GoalStatus.ACTIVE or not self.ready()
                    or not fresh(stamp,.20) or not self.sent_at or stamp <= self.sent_at):
                return
            if (not all(map(math.isfinite,(v,w))) or v < -1e-8 or v > self.limits.max_linear_mps+1e-8
                    or abs(w) > self.limits.max_angular_rps+1e-8):
                self.fail('native command violates first-test velocity envelope')
                return
            raw_v,raw_w = v,w
            v,w = executable_body_velocity(v,w)
            self.counts['commands'] += 1
            nonzero = abs(v)+abs(w) > 1e-6
            if nonzero:
                self.last_candidate = v, w
            self.counts['nonzero'] += int(nonzero)
            gen,target_stamp = self.active,self.target_stamp
        if 'rpp_v' in data:  # An input-timeout stop has no controller sample.
            candidate_speed = TwistStamped()
            candidate_speed.header.stamp,candidate_speed.header.frame_id = stamp,'base_link'
            candidate_speed.twist.linear.x,candidate_speed.twist.angular.z = data['rpp_v'], data['rpp_w']
            self.candidate_pub.publish(candidate_speed)
        if self.shadow:
            start_trace, cruise_trace = GuardTrace(), GuardTrace()
            safe,reason = self.guard.command((v,w),(0.,0.),.05,start_trace)
            # Wheels remain stopped in shadow. Check both the first executable
            # step and the stopping envelope if this request were already in flight.
            cruise,cruise_reason = self.guard.command((v,w),(v,w),.05,cruise_trace)
            start_reason = reason or ('zero_guard_output' if nonzero and safe == (0.,0.) else '')
            reason = start_reason or cruise_reason
            candidate = dict(gen=gen,raw_v=raw_v,raw_w=raw_w,v=v,w=w,stamp_ns=data['stamp_ns'],
                             guard_v=safe[0],guard_w=safe[1],start_reason=start_reason,
                             cruise_v=cruise[0],cruise_w=cruise[1],cruise_reason=cruise_reason,
                             guard_reason=reason)
            for stage,trace in (('start',start_trace),('cruise',cruise_trace)):
                if trace.trigger:
                    candidate[stage+'_collision'] = dict(cell=trace.collision_cell,
                        grid_stamp_ns=trace.grid_stamp.to_nsec(),motion=trace.trigger,
                        twist=trace.checks[trace.trigger].twist,prior_free=trace.prior_free)
            if nonzero:
                self.counts['start_blocked'] += int(bool(start_reason))
                self.counts['cruise_blocked'] += int(bool(cruise_reason))
                self.counts['guard_blocked' if reason else 'guard_allowed'] += 1
                if self.first_nonzero is None:
                    self.first_nonzero = candidate
                if reason:
                    self.guard_reasons[reason] = self.guard_reasons.get(reason,0) + 1
            self.record(type='shadow_cmd',**candidate)
        else:
            cmd = PlannerVelocity()
            cmd.header.stamp,cmd.header.frame_id = stamp,'base_link'
            cmd.target_stamp = target_stamp
            cmd.twist.linear.x,cmd.twist.angular.z = v,w
            if self.command_callback:
                self.command_callback(cmd)
            self.record(**dict(data,raw_v=raw_v,raw_w=raw_w,v=v,w=w))

    def path(self, msg):
        with self.lock:
            if self.active != msg['gen']:
                return
        path = RosPath()
        path.header.stamp,path.header.frame_id = stamp_from_ns(msg['stamp_ns']),msg['frame']
        for x,y,yaw in msg['points']:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x,p.pose.position.y = x,y
            p.pose.orientation.z,p.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
            path.poses.append(p)
        if path.poses:
            self.counts['paths'] += 1
        self.path_pub.publish(path)
        self.record(**msg)


def stamp_from_ns(value):
    return rospy.Time(int(value)//10**9,int(value)%10**9)


def run_shadow(bridge, seconds, distance):
    end = time.monotonic()+seconds
    sent = False
    held_during_observation = True
    first_candidate_at = None
    sample_complete = False
    while not rospy.is_shutdown() and time.monotonic() < end and not bridge.error:
        if sent and (bridge.hold_interrupted or not bridge.held()):
            held_during_observation = False
            break
        # A held chassis must never advance. Inspect three seconds of controller
        # proposals rather than waiting for the native progress checker to abort.
        if bridge.counts['nonzero']:
            if first_candidate_at is None:
                first_candidate_at = time.monotonic()
            elif time.monotonic()-first_candidate_at >= 3. and bridge.counts['nonzero'] >= 10:
                sample_complete = True
                break
        if not sent and bridge.ready():
            x,y,a = bridge.origin_pose
            target = map_pose(x+distance*math.cos(a),y+distance*math.sin(a),a)
            target.header.stamp = rospy.Time.now()
            bridge.start(target)
            sent = True
        time.sleep(.05)
    held_during_observation = held_during_observation and not bridge.hold_interrupted and bridge.held()
    bridge.cancel()
    if bridge.error:
        outcome = 'native_backend_fault'
    elif sent and (not held_during_observation or bridge.hold_interrupted):
        outcome = 'hold_lost'
    elif not bridge.last_state_ns or not bridge.last_grid_ns or not bridge.inputs_fresh():
        outcome = 'missing_or_stale_tf_odom_or_observations'
    elif not sent:
        outcome = 'no_verified_hold_or_native_readiness'
    elif bridge.native_result and bridge.native_result['status'] == 'failed':
        outcome = 'native_failed_after_plan' if bridge.counts['paths'] else 'native_failed_before_plan'
    elif not bridge.counts['paths']:
        outcome = 'no_native_path_in_window'
    elif not bridge.counts['nonzero']:
        outcome = 'no_nonzero_native_command'
    elif bridge.counts['guard_blocked']:
        outcome = 'guard_rejected_candidate'
    elif not sample_complete:
        outcome = 'insufficient_continuous_candidate_window'
    else:
        outcome = 'path_and_nonzero_guard_passed'
    summary = dict(bridge.counts, goal_sent=sent, hold_continuous=held_during_observation and sent,
                   sample_complete=sample_complete,
                   outcome=outcome, native_result=bridge.native_result, native_warnings=bridge.native_warnings(),
                   first_nonzero=bridge.first_nonzero,
                   guard_reasons=bridge.guard_reasons,first_map=bridge.first_map,last_map=bridge.last_map,
                   worker_ready=bridge.operational, fault=bridge.error,
                   last_state_ns=bridge.last_state_ns,last_grid_ns=bridge.last_grid_ns)
    bridge.record(type='shadow_summary', **summary)
    print(json.dumps(summary),flush=True)
    return 0 if outcome == 'path_and_nonzero_guard_passed' else 2


def main():
    if os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:11479' or Path('/dev/c30d').exists():
        raise SystemExit('This research checkout is for the isolated mock only')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir',type=Path,required=True)
    parser.add_argument('--shadow',action='store_true')
    parser.add_argument('--duration',type=float,default=50.)
    parser.add_argument('--distance',type=float,default=.6)
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('indoor_nav2_shadow' if args.shadow else 'indoor_nav2_navigation')
    key = '/ugv/research/motion' if args.shadow else '/ugv/motion'
    limits = MotionLimits(rospy.get_param(key))
    profile = MotionLimits(yaml.safe_load((HERE/'motion.yaml').read_text()))
    if (limits.footprint != profile.footprint or limits.max_linear_mps != profile.max_linear_mps
            or limits.max_angular_rps != profile.max_angular_rps):
        raise RuntimeError(f'{key} disagrees with the indoor footprint or low-speed caps')
    bridge = Bridge(args.run_dir,limits,args.shadow)
    try:
        if args.shadow:
            return run_shadow(bridge,args.duration,args.distance)
        # Advertise the public action after the cold lattice configuration and first sensor map.
        while not rospy.is_shutdown() and not bridge.ready():
            if bridge.error:
                raise RuntimeError(bridge.error)
            time.sleep(.05)
        if rospy.is_shutdown():
            return 0
        server = IndoorServer(backend=bridge, global_grid_topic=MAPPED, local_grid_topic=LOCAL_COSTS)
        server.run()
    finally:
        bridge.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
