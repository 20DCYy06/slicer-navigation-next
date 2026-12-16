#!/usr/bin/env python3
"""Own navigation and its shared private goal execution."""
from collections import deque
from copy import deepcopy
from dataclasses import dataclass, field
from functools import partial
from itertools import islice
import math
from queue import Empty, SimpleQueue
from threading import Lock
from time import monotonic, sleep
from uuid import uuid4

import actionlib
import rospy
from rospy.numpy_msg import numpy_msg
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Imu, LaserScan
from tf.transformations import quaternion_from_euler

from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointFeedback as Feedback
from slicer_interfaces.msg import NavigateToPointGoal as Goal, NavigateToPointResult as Result
from slicer_interfaces.msg import BaseGoResult as MotionResult
from slicer_interfaces.msg import NavigationVelocity, UgvStatus
from slicer_interfaces.srv import NavigationAuthority
from slicer_localization.geographic_client import RosGeographicClient
from slicer_localization.geographic_session import GeographicUnavailable

from slicer_base.motion_guard import MotionLimits, swept_clear
from slicer_navigation.arrival_check import pose_error, yaw_of
from slicer_navigation.direct_motion import NavigateDirect
from slicer_navigation.goal_ownership import GoalOwnership
from slicer_navigation.motion_actions import ACTIONS, DIRECT, GO, TURN, motion_feedback, motion_result, validate_motion
from slicer_navigation.move_base_adapter import MOVE_BASE, MoveBaseAdapter, SerialServiceCalls
from slicer_navigation.msg import PlannerVelocity
from slicer_navigation.observed_space import grid_cell, grid_occupancy, nearby_goal_cells
from slicer_navigation.relative_motion import BaseGo, BaseTurn, MotionPathError, OpenLoopTurn, initial_path_yaw, positive


NAVIGATION_RETRY_LIMIT = 3
NAVIGATION_RETRY_DELAY = 1.


@dataclass
class Task:
    handle: object
    accepted: float
    deadline: float
    goal_id: str
    goal: object
    phase: int = Feedback.PLANNING
    reason: str = ""
    target: PoseStamped = None
    approach_target: PoseStamped = None
    projected: object = None
    grant: object = None
    control_epoch: int = None
    config: object = None
    move_sent: bool = False
    velocity_armed: bool = False
    start_plan: object = None
    start_heading_done: bool = False
    start_turn: object = None
    start_turn_deadline: float = 0.
    start_turn_stop_stamp: object = None
    stop_code: int = None
    stop_stamp: object = None
    stop_observed_at: object = None
    stop_deadline: float = 0.0
    stop_call: object = None
    external_stop: bool = False
    settling: bool = False
    settle_guard_reason: str = ""
    replan_started: float = None
    verify_deadline: float = 0.0
    arrival: object = None
    motion_kind: str = ""
    controller: object = None
    motion_stamp: object = None
    motion_issue: str = ""
    spin_samples: deque = field(default_factory=deque)
    loop_samples: deque = field(default_factory=deque)
    retries: int = 0
    retry_at: float = 0.
    spin_attempted: bool = False
    spin_backup_deadline: float = 0.
    after_stop: object = None
    authority_id: str = field(default_factory=lambda: uuid4().hex)

    @property
    def owner(self):
        return self.motion_kind or "Navigate", self.goal_id, self.authority_id

    @property
    def guard_disabled(self):
        return self.motion_kind in (GO, TURN) and self.goal.disable_guard

    @property
    def requires_yaw(self):
        return not self.motion_kind and self.goal.mode == Goal.LOCAL_POSE and self.goal.has_yaw


def fresh(stamp, limit, now=None):
    if stamp.is_zero():
        return False
    if now is None:
        now = rospy.Time.now()
    return 0 <= (now - stamp).to_sec() <= limit


def observe_spin(samples, stamp, pose):
    if samples:
        gap = stamp - samples[-1][0]
        if gap == 0.:
            return False
        if not 0. < gap <= .5:
            samples.clear()
    samples.append((stamp, pose))
    cutoff = stamp - 5.
    while len(samples) > 1 and samples[1][0] <= cutoff:
        samples.popleft()
    if len(samples) < 2 or samples[0][0] > cutoff:
        return False

    # Interpolate the oldest segment so the window is exactly five seconds.
    (first, origin), (following, next_pose) = samples[0], samples[1]
    fraction = (cutoff - first) / (following - first)
    start_xy = tuple(a + fraction * (b - a) for a, b in zip(origin[:2], next_pose[:2]))
    if math.dist(start_xy, pose[:2]) >= .25:
        return False
    turn = sum(abs(math.remainder(b[1][2] - a[1][2], math.tau))
               for a, b in zip(samples, islice(samples, 1, None)))
    turn -= fraction * abs(math.remainder(next_pose[2] - origin[2], math.tau))
    return turn > math.radians(120.)


def observe_loop(samples, stamp, pose):
    if samples:
        gap = stamp - samples[-1][0]
        if gap == 0.:
            return False
        if not 0. < gap <= .5:
            samples.clear()
    samples.append((stamp, pose))
    while stamp - samples[0][0] > 12.:
        samples.popleft()

    last = pose
    distance = turn = 0.
    for older_stamp, older in islice(reversed(samples), 1, None):
        distance += math.dist(last[:2], older[:2])
        turn += math.remainder(last[2] - older[2], math.tau)
        last = older
        if stamp - older_stamp < 4. or abs(turn) <= math.radians(250):
            continue
        # Check for a tight arc curling back toward its own start.
        if .65 < distance < .95 * abs(turn) and math.dist(pose[:2], older[:2]) < .50 * distance:
            return True
    return False


def map_pose(x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.position.x, pose.pose.position.y = x, y
    q = pose.pose.orientation
    q.x, q.y, q.z, q.w = quaternion_from_euler(0, 0, yaw)
    return pose


class NavigationServer:
    def __init__(self):
        self.base = None
        self.pose = None
        self.lio_stamp = rospy.Time()
        self.odom = None
        self.relative_odom = None
        self.relative_imu_stamp = rospy.Time()
        self.relative_wheel_stamp = rospy.Time()
        self.grid = None
        self.local_grid = None
        self.scan_stamp = rospy.Time()
        self.last_result = None
        self.last_status_at = 0.0
        self.last_velocity_goal = ""
        self.task = None
        self.ownership = GoalOwnership()
        self.dispatch_lock = Lock()
        self.admitted_goal = None
        self.admitted_handle = None
        self.latest_navigation_at = float("-inf")
        self.relative_task = None
        self.inbox = SimpleQueue()
        self.services = SerialServiceCalls()
        self.planning_services = SerialServiceCalls()
        self.last_config = None
        self.last_disable = None
        self.last_disable_args = None
        motion = rospy.get_param("/ugv/motion")
        self.footprint = motion["footprint"]
        self.motion_limits = MotionLimits(motion)
        self.stop_timeout = rospy.get_param("/ugv/motion/stop_timeout_s")
        self.stop_freshness = rospy.get_param("/ugv/motion/stop_freshness_s")
        self.default_timeout = rospy.get_param("~default_timeout_s", 120.0)
        self.go_settings = {
            "position_tolerance_m": rospy.get_param("~base_go_position_tolerance_m", .03),
            "lateral_tolerance_m": rospy.get_param("~base_go_lateral_tolerance_m", .06),
            "yaw_tolerance_deg": rospy.get_param("~base_go_yaw_tolerance_deg", 5.0),
        }
        self.turn_settings = {
            "tolerance_deg": rospy.get_param("~base_turn_tolerance_deg", 3.0),
            "max_speed_rps": rospy.get_param("~base_turn_max_speed_rps", .30),
            "acceleration_rps2": rospy.get_param("~base_turn_acceleration_rps2", .50),
        }
        self.direct_settings = {
            "position_tolerance_m": rospy.get_param("~navigate_direct_position_tolerance_m", .10),
            "max_speed_mps": rospy.get_param("~navigate_direct_max_speed_mps", .20),
        }
        if not all(math.isfinite(value) and value > 0 for settings in
                   (self.go_settings, self.turn_settings, self.direct_settings)
                   for value in settings.values()):
            raise ValueError("Motion action limits and tolerances must be finite and positive")
        self.startup_timeout = rospy.get_param("~startup_timeout_s", 3.0)
        self.start_heading_tolerance = math.radians(10.)
        self.start_turn_rate = positive(rospy.get_param("~start_turn_rate_rps", .60), "start_turn_rate_rps")
        self.geo = RosGeographicClient()
        self.move_base = MoveBaseAdapter(motion)
        self.claim = rospy.ServiceProxy("/ugv/internal/nav_authority", NavigationAuthority)
        self.claim_relative = rospy.ServiceProxy("/ugv/internal/relative_motion_authority", NavigationAuthority)
        self.velocity = rospy.Publisher("/ugv/internal/nav_velocity", NavigationVelocity, queue_size=1)
        self.status = rospy.Publisher("/ugv/internal/navigation_status", UgvStatus, queue_size=1)
        grid_type = numpy_msg(OccupancyGrid)
        self.subscribers = [
            rospy.Subscriber("/ugv/internal/base_status", UgvStatus, self.on_base, queue_size=1),
            rospy.Subscriber("/odometry/global", Odometry, self.on_pose, queue_size=1),
            rospy.Subscriber("/lio/odom", Odometry, self.on_lio, queue_size=5),
            rospy.Subscriber("/ugv/internal/relative_odom", Odometry, self.on_relative_odom, queue_size=1),
            rospy.Subscriber("/ugv/internal/wheel_odom", Odometry, self.on_relative_wheel, queue_size=1),
            rospy.Subscriber("/livox/imu", Imu, self.on_relative_imu, queue_size=1),
            rospy.Subscriber("/scan", LaserScan, self.on_scan, queue_size=1),
            rospy.Subscriber(MOVE_BASE + "/global_costmap/costmap", grid_type, self.on_grid,
                             queue_size=1, buff_size=4 * 1024 * 1024),
            rospy.Subscriber(MOVE_BASE + "/local_costmap/costmap", grid_type, self.on_local_grid,
                             queue_size=1, buff_size=4 * 1024 * 1024),
            rospy.Subscriber(MOVE_BASE + "/TebLocalPlannerROS/command", PlannerVelocity, self.on_velocity,
                             queue_size=1, tcp_nodelay=True),
        ]
        self.server = actionlib.ActionServer("/ugv/navigate", NavigateToPointAction,
                                             self.on_goal, self.on_cancel, auto_start=False)
        self.calibration_server = actionlib.ActionServer(
            "/ugv/calibrate_rtk", NavigateToPointAction,
            self.on_calibration_goal, lambda _handle: None,
            auto_start=False)
        self.motion_servers = [
            actionlib.ActionServer(topic, action, partial(self.on_goal, motion_kind=kind),
                                   partial(self.on_cancel, motion_kind=kind), auto_start=False)
            for kind, (topic, action) in ACTIONS.items()
        ]
        self.server.start()
        self.calibration_server.start()
        for server in self.motion_servers:
            server.start()

    def on_base(self, msg):
        with self.dispatch_lock:
            self.base = msg
            task = self.task
            if task is not None and task.phase == Feedback.STOPPING:
                if not self.observed_stop(task, msg)[1]:
                    task.stop_observed_at = None
                if ((task.settling or task.stop_code == Result.SUCCESS and task.after_stop is None)
                        and not task.guard_disabled and self.admitted_goal == task.owner
                        and msg.nav_goal_id == task.authority_id
                        and fresh(msg.header.stamp, .5) and msg.reason.startswith("HARD_STOP")):
                    task.settle_guard_reason = msg.reason
                    self.ownership.disarm(task.owner)
        if task is not None and (task.phase != Feedback.STOPPING or task.settling):
            issue = self.control_failure(msg, task)
            if issue is not None and (issue[0] != Result.BASE_FAULT or task.grant is not None):
                with self.dispatch_lock:
                    if self.admitted_goal == task.owner and self.ownership.cancel(task.owner):
                        self.admitted_goal = self.admitted_handle = None
                        self.inbox.put(("interrupted", (task.owner, issue)))

    def on_pose(self, msg):
        if msg.header.frame_id == "map" and msg.child_frame_id == "base_link":
            position = msg.pose.pose.position
            q = msg.pose.pose.orientation
            if (math.isfinite(position.x) and math.isfinite(position.y)
                    and abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) <= .02):
                self.pose = msg

    def on_lio(self, msg):
        with self.dispatch_lock:
            previous = self.odom
            self.odom = self.odometry_sample(msg)
            if msg.header.frame_id == "odom" and msg.child_frame_id == "base_link":
                self.lio_stamp = msg.header.stamp
            task = self.task
            if task is not None and not task.motion_kind:
                if task.start_turn is not None:
                    self.observe_relative(task, previous, self.odom, task.start_turn)
                elif isinstance(task.controller, BaseGo):
                    self.observe_relative(task, previous, self.odom)

    def on_relative_odom(self, msg):
        with self.dispatch_lock:
            previous = self.relative_odom
            self.relative_odom = self.odometry_sample(msg)
            if self.relative_task is not None:
                self.observe_relative(self.relative_task, previous, self.relative_odom)

    def on_relative_imu(self, msg):
        gyro = msg.angular_velocity
        if (msg.header.frame_id == "livox_frame" and all(math.isfinite(v) for v in (gyro.x, gyro.y, gyro.z))
                and fresh(msg.header.stamp, .5)):
            self.relative_imu_stamp = msg.header.stamp

    def on_relative_wheel(self, msg):
        if (msg.child_frame_id == "base_link" and math.isfinite(msg.twist.twist.linear.x)
                and fresh(msg.header.stamp, .5)):
            self.relative_wheel_stamp = msg.header.stamp

    def relative_inputs_fresh(self):
        return fresh(self.relative_imu_stamp, .5) and fresh(self.relative_wheel_stamp, .5)

    @staticmethod
    def odometry_sample(msg):
        if msg.header.frame_id != "odom" or msg.child_frame_id != "base_link":
            return None
        header = msg.header
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if (all(math.isfinite(v) for v in (p.x, p.y))
                and abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) <= .02 and fresh(header.stamp, .5)):
            return header, (p.x, p.y, yaw_of(q))
        return None

    @staticmethod
    def observe_relative(task, previous, sample, controller=None):
        if task.motion_issue:
            return
        try:
            if sample is None:
                raise ValueError("Fresh continuous odom is required")
            header, pose = sample
            if previous is not None and header.seq < previous[0].seq:
                raise ValueError("Odom publisher sequence restarted")
            (controller if controller is not None else task.controller).observe(header.stamp.to_sec(), pose)
            task.motion_stamp = header.stamp
        except ValueError as exc:
            task.motion_issue = str(exc)

    def on_grid(self, msg):
        if msg.header.frame_id == "map":
            self.grid = msg

    def on_local_grid(self, msg):
        if msg.header.frame_id == "odom":
            self.local_grid = msg

    def on_scan(self, msg):
        if msg.header.frame_id == "base_link":
            self.scan_stamp = msg.header.stamp

    def on_velocity(self, msg):
        if msg.header.frame_id != "base_link" or not fresh(msg.header.stamp, .25):
            return
        pose = self.current_pose()
        if pose is None and (msg.twist.linear.x or msg.twist.angular.z):
            return
        if not all(math.isfinite(v) for v in (msg.twist.linear.x, msg.twist.angular.z)):
            return

        def publish(owner):
            task = self.task
            if task is None or task.owner != owner:
                return
            _, _, goal_id = owner
            twist = msg.twist
            if twist.linear.x > 0.:
                # TEB can finish inside its tolerance before the chassis coasts
                # to a stop. Preserve curvature while slowing for its active goal.
                destination = task.approach_target or task.target
                distance, _ = pose_error(pose.pose.pose, destination.pose, False)
                speed = self.motion_limits.braking_speed(distance)
                if twist.linear.x > speed:
                    twist = deepcopy(twist)
                    twist.angular.z *= speed / twist.linear.x
                    twist.linear.x = speed
            self.velocity.publish(NavigationVelocity(header=msg.header, goal_id=goal_id, twist=twist))
            self.last_velocity_goal = goal_id

        self.ownership.route(msg.header.stamp, publish, msg.target_stamp)

    def validate(self, goal):
        if (not math.isfinite(goal.xy_tolerance_m) or goal.xy_tolerance_m < 0 or
                not math.isfinite(goal.yaw_tolerance_rad) or not 0 <= goal.yaw_tolerance_rad <= math.pi or
                goal.timeout.to_sec() < 0):
            return Result.INVALID_GOAL, "Invalid tolerance or deadline"
        if goal.mode == Goal.WGS84:
            if (not -90 <= goal.latitude_deg <= 90 or not -180 <= goal.longitude_deg <= 180 or
                    (goal.has_altitude and not math.isfinite(goal.altitude_ellipsoid_m)) or
                    (goal.has_yaw and not math.isfinite(goal.yaw_enu_rad))):
                return Result.INVALID_GOAL, "Invalid WGS84 coordinate or ENU yaw"
            altitude = goal.altitude_ellipsoid_m if goal.has_altitude else None
            try:
                self.geo.validate_site(goal.latitude_deg, goal.longitude_deg, altitude)
            except GeographicUnavailable:
                return None
            except ValueError as exc:
                return Result.OUTSIDE_MAP, str(exc)
            return None
        if goal.mode != Goal.LOCAL_POSE or goal.require_geographic_verification:
            return Result.INVALID_GOAL, "Select LOCAL_POSE without geographic verification or WGS84"
        pose = goal.local_target
        if pose.header.frame_id != "map":
            return Result.INVALID_GOAL, "Local targets require the map frame"
        if not pose.header.stamp.is_zero() and not fresh(pose.header.stamp, 5.0):
            return Result.INVALID_GOAL, "Local target timestamp is stale or in the future"
        xyz = pose.pose.position
        q = pose.pose.orientation
        if not all(math.isfinite(v) for v in (xyz.x, xyz.y, xyz.z, q.x, q.y, q.z, q.w)) or xyz.z != 0:
            return Result.INVALID_GOAL, "Local target requires finite planar coordinates"
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if goal.has_yaw and (abs(norm - 1.0) > .002 or abs(q.x) > .001 or abs(q.y) > .001):
            return Result.INVALID_GOAL, "Local yaw requires a unit planar quaternion"
        return None

    def on_goal(self, handle, motion_kind=""):
        received = monotonic()
        goal_id, goal = handle.get_goal_id().id, handle.get_goal()
        if motion_kind:
            reason = validate_motion(motion_kind, goal)
            issue = (Result.INVALID_GOAL, reason) if reason else None
            if issue is None and motion_kind == DIRECT and self.direct_outside_map(goal):
                issue = Result.OUTSIDE_MAP, "Direct target is outside the current global costmap"
        else:
            issue = self.validate(goal)
        if issue:
            self.reject(handle, goal_id, goal, motion_kind, *issue)
            return
        with self.dispatch_lock:
            relative = motion_kind in (GO, TURN)
            if not relative and received < self.latest_navigation_at:
                issue = Result.REPLACED, "A newer navigation goal arrived during validation"
            elif self.relative_task is not None or (
                    relative and (self.admitted_goal is not None or self.task is not None)):
                issue = (MotionResult.BUSY if motion_kind else Result.HELD,
                         "Motion is busy with an active or pending Action")
            else:
                accepted = monotonic()
                deadline = accepted + (goal.timeout.to_sec() or self.default_timeout)
                task = Task(handle, accepted, deadline, goal_id, goal, motion_kind=motion_kind)
                if motion_kind:
                    task.phase = Feedback.PREPARING
                if relative:
                    issue = self.admit_relative(task)
                elif motion_kind == DIRECT:
                    p = goal.local_target.pose.position
                    task.controller = NavigateDirect(p.x, p.y, self.motion_limits, **self.direct_settings)
            if issue is None:
                if not relative:
                    self.latest_navigation_at = received
                self.ownership.accept(task.owner, valid=True)
                self.admitted_goal, self.admitted_handle = task.owner, handle
                handle.set_accepted()
                self.inbox.put(("goal", task))
        if issue is not None:
            self.reject(handle, goal_id, goal, motion_kind, *issue)

    def on_calibration_goal(self, handle):
        self.reject(handle, handle.get_goal_id().id, handle.get_goal(), "", Result.INVALID_GOAL,
                    "CalibrateRTK is deprecated. The geographic localization node establishes the reference.")

    def reject(self, handle, goal_id, goal, motion_kind, code, reason):
        result = (motion_result(motion_kind, code, reason) if motion_kind
                  else self.result_for(goal, code, reason))
        handle.set_rejected(result, reason)
        self.inbox.put(("rejected", (goal_id, code, rospy.Time.now())))

    def admit_relative(self, task):
        base = self.base
        issue = self.control_failure(base)
        if issue:
            return issue
        if base.nav_goal_id:
            return MotionResult.BUSY, "The previous navigation authority is still active"
        if (not base.stop_valid or not base.stopped or not base.velocity_valid
                or not fresh(base.velocity.header.stamp, self.stop_freshness)):
            return Result.STOP_NOT_CONFIRMED, "Fresh measured stop is required at acceptance"
        if (self.relative_odom is None or not fresh(self.relative_odom[0].stamp, .5)
                or not self.relative_inputs_fresh()):
            return Result.LOCALIZATION_UNAVAILABLE, "Fresh MID360 IMU and wheel odometry are required at acceptance"
        header, pose = self.relative_odom
        stamp = header.stamp.to_sec()
        if task.motion_kind == GO:
            task.controller = BaseGo(stamp, pose, task.goal.distance_m, task.goal.max_speed_mps,
                                     self.motion_limits, **self.go_settings)
        else:
            task.controller = BaseTurn(stamp, pose, task.goal.angle_deg,
                                       self.motion_limits, **self.turn_settings)
        task.motion_stamp = header.stamp
        self.relative_task = task
        return None

    def direct_outside_map(self, goal):
        grid = self.current_grid()
        p = goal.local_target.pose.position
        return grid is not None and grid_cell(grid, p.x, p.y) is None

    def on_cancel(self, handle, motion_kind=""):
        kind = motion_kind or "Navigate"
        with self.dispatch_lock:
            owner = self.admitted_goal
            active = self.admitted_handle
            if owner is None or owner[0] != kind or active is None:
                return
            # actionlib builds another handle around the same per-goal tracker on cancel.
            if active is not handle and (
                    getattr(active, "status_tracker", None) is None
                    or active.status_tracker is not getattr(handle, "status_tracker", None)):
                return
            if not self.ownership.cancel(owner):
                return
            self.admitted_goal = self.admitted_handle = None
            if motion_kind or (self.task is not None and self.task.owner == owner
                               and self.task.start_turn is not None):
                self.publish_motion_velocity(owner[2], 0., 0.)
            self.inbox.put(("cancel", owner))

    def receive_events(self):
        while True:
            try:
                kind, value = self.inbox.get_nowait()
            except Empty:
                return
            if kind == "rejected":
                self.last_result = value
            elif kind == "cancel":
                if self.task is not None and self.task.owner == value:
                    self.begin_stop(self.task, Result.CANCELED, "Canceled by the client")
            elif kind == "interrupted":
                owner, issue = value
                if self.task is not None and self.task.owner == owner:
                    self.begin_interruption(self.task, *issue)
            elif kind == "goal":
                if self.task:
                    old = self.task
                    self.release(old)
                    if old.external_stop:
                        self.finish(old, old.stop_code, old.reason)
                    elif old.stop_code == Result.CANCELED:
                        self.finish(old, Result.CANCELED, old.reason, replacing_canceled=True)
                    else:
                        self.finish(old, Result.REPLACED, "Replaced by a new goal")
                self.task = value

    def control_failure(self, base, task=None):
        if base is None or not fresh(base.header.stamp, .5):
            return Result.BASE_FAULT, "Base feedback unavailable"
        if base.estop:
            return Result.ESTOP, "Emergency stop is active"
        if not base.base_online:
            return Result.BASE_FAULT, "Base feedback unavailable"
        if base.manual_override:
            return Result.MANUAL_OVERRIDE, "Manual control is active"
        if base.hold:
            return Result.HELD, "Autonomous motion is held"
        if base.active_velocity_source == "mission":
            return Result.HELD, "Mission control is active"
        if task and task.control_epoch is not None and task.control_epoch != base.control_epoch:
            return Result.HELD, "Base control authority changed"
        return None

    def current_pose(self):
        pose = self.pose
        if pose is not None and fresh(pose.header.stamp, .5) and fresh(self.lio_stamp, .5):
            return pose
        return None

    def current_grid(self):
        grid = self.grid
        if grid is not None and fresh(grid.header.stamp, 1.5):
            return grid
        return None

    def reference_changed(self, task):
        return task.projected is not None and self.geo.version != task.projected.transform_version

    def move(self, task, now):
        base = self.base
        if task.settle_guard_reason and (task.settling or task.stop_code == Result.SUCCESS):
            self.stop_settling_for_guard(task, task.settle_guard_reason)
            return
        if task.settling:
            self.settle(task, now)
            return
        if task.phase == Feedback.STOPPING:
            issue = self.control_failure(base, task)
            if task.stop_code == Result.SUCCESS and issue and issue[0] in (
                    Result.ESTOP, Result.MANUAL_OVERRIDE, Result.HELD):
                self.begin_interruption(task, *issue)
                return
            if task.stop_code == Result.SUCCESS and self.reference_changed(task):
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "The accepted geographic reference changed")
                return
            self.confirm_stop(task, now)
            return
        issue = self.control_failure(base, task)
        if issue and issue[0] != Result.BASE_FAULT:
            self.begin_interruption(task, *issue)
            return
        if now >= task.deadline:
            name = task.owner[0]
            reason = f"{name} deadline exceeded"
            self.begin_stop(task, Result.TIMEOUT, reason)
            return
        if issue:
            if (task.motion_kind not in (GO, TURN) and now - task.accepted <= self.startup_timeout
                    and task.grant is None):
                return
            self.begin_interruption(task, *issue)
            return
        if now < task.retry_at:
            return
        if self.reference_changed(task):
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "The accepted geographic reference changed")
            return
        if task.motion_kind or task.controller is not None:
            self.drive_motion(task, now, base)
            return
        if task.phase == Feedback.VERIFYING:
            self.verify(task, now)
            return

        pose, grid = self.current_pose(), self.current_grid()
        if not pose or grid is None or not fresh(self.scan_stamp, .5):
            if task.move_sent or self.planning_ready_expired(task, now):
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Fresh localization, lidar scan and costmap are required")
            return
        if task.target is None:
            if task.goal.mode == Goal.WGS84:
                if not self.geographic_target(task, now):
                    return
            else:
                task.target = deepcopy(task.goal.local_target)
                if not task.requires_yaw:
                    task.target.pose.orientation = pose.pose.pose.orientation

        if not task.requires_yaw:
            destination = task.approach_target or task.target
            position_error, _ = pose_error(pose.pose.pose, destination.pose, False)
            if position_error <= self.tolerances(task, approaching=True)[0]:
                self.begin_settle(task, now, base)
                return
        self.drive(task, now, base)

    def update_direct_pose(self, task):
        sample = self.current_pose()
        if sample is None:
            task.motion_stamp = None
            return
        p, q = sample.pose.pose.position, sample.pose.pose.orientation
        task.controller.observe((p.x, p.y, yaw_of(q)))
        task.motion_stamp = sample.header.stamp

    def motion_measurement(self, task):
        if (task.motion_issue or task.motion_stamp is None or not fresh(task.motion_stamp, .5)
                or (task.motion_kind in (GO, TURN) and not self.relative_inputs_fresh())):
            return None
        return task.controller

    def drive_motion(self, task, now, base):
        backing_out = not task.motion_kind
        if backing_out and now >= task.spin_backup_deadline:
            self.begin_stop(task, Result.NO_PATH, "Spin recovery could not complete the reverse")
            return
        if task.motion_issue:
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, task.motion_issue)
            return
        if (not task.guard_disabled and base.nav_goal_id == task.authority_id
                and base.reason.startswith("HARD_STOP")):
            stale = base.reason.startswith("HARD_STOP SENSOR_STALE")
            blocked = Result.NO_PATH if backing_out else MotionResult.BLOCKED
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE if stale else blocked, base.reason)
            return
        grid = self.local_grid
        guard_ready = task.guard_disabled or (
            grid is not None and fresh(grid.header.stamp, 1.5) and fresh(self.scan_stamp, .5))
        if not guard_ready or not base.velocity_valid or not fresh(base.velocity.header.stamp, self.stop_freshness):
            if task.grant is not None or self.planning_ready_expired(task, now):
                reason = ("Fresh measured velocity is required" if task.guard_disabled
                          else "Fresh local costmap, lidar and measured velocity are required")
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, reason)
            return
        if task.motion_kind == DIRECT:
            self.update_direct_pose(task)
            if self.current_grid() is None:
                if task.grant is not None or self.planning_ready_expired(task, now):
                    self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Fresh global costmap is required")
                return
            if self.direct_outside_map(task.goal):
                self.begin_stop(task, Result.OUTSIDE_MAP, "Direct target is outside the current global costmap")
                return
        with self.dispatch_lock:
            controller = self.motion_measurement(task)
            if controller is None:
                arrived = False
            elif task.motion_kind == DIRECT and task.phase == Feedback.NAVIGATING:
                arrived = controller.ready_to_stop()
            else:
                arrived = controller.arrived()
        if controller is None:
            if task.motion_kind != DIRECT or task.grant is not None or self.planning_ready_expired(task, now):
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE,
                                task.motion_issue or "Fresh pose for motion is unavailable")
            return
        # Even a zero-distance goal needs the atomic grant. A zero mission
        # stream can own the mux while the public velocity source reads "zero".
        if not self.claim_motion(task, base) or base.nav_goal_id != task.authority_id:
            return
        if arrived:
            if backing_out:
                self.begin_stop(task, Result.SUCCESS, "Spin recovery reversed, confirming measured stop",
                                after_stop=self.resume_after_spin_backup)
            else:
                self.begin_settle(task, now, base)
            return
        try:
            with self.dispatch_lock:
                if self.admitted_goal == task.owner and self.motion_measurement(task) is not None:
                    self.publish_motion_velocity(task.authority_id, *controller.command())
                    task.phase = Feedback.NAVIGATING
                    aligning = task.motion_kind == DIRECT and controller.aligning
                    task.reason = ("Backing out after a navigation spin" if backing_out else
                                   f"{task.motion_kind}: " + ("aligning to target" if aligning else "executing"))
        except MotionPathError as exc:
            self.begin_stop(task, Result.NO_PATH, str(exc))

    def geographic_target(self, task, now):
        if self.geo.ready:
            goal = task.goal
            altitude = goal.altitude_ellipsoid_m if goal.has_altitude else None
            try:
                projected = self.geo.project(goal.latitude_deg, goal.longitude_deg, altitude)
            except GeographicUnavailable:
                projected = None
            except ValueError as exc:
                self.begin_stop(task, Result.OUTSIDE_MAP, str(exc))
                return False
            if projected is not None and projected.transform_version == self.geo.version:
                task.projected = projected
                task.target = map_pose(projected.x, projected.y, 0.0)
                task.phase, task.reason = Feedback.PLANNING, ""
                return True
        task.reason = "Waiting for the geographic reference"
        if self.planning_ready_expired(task, now):
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Geographic reference unavailable")
        return False

    def drive(self, task, now, base):
        if task.move_sent:
            state, reason = self.move_base.state()
            if state == GoalStatus.ACTIVE:
                if not task.velocity_armed:
                    task.velocity_armed = self.ownership.arm(
                        task.owner, self.move_base.sent_at, task.target.header.stamp)
                if self.last_velocity_goal == task.authority_id:
                    task.phase = Feedback.NAVIGATING
                    self.watch_tracking(task)
            elif state == GoalStatus.SUCCEEDED:
                self.begin_settle(task, now, base)
            elif state is not None:
                self.begin_stop(task, Result.NO_PATH, reason or "The private navigation goal failed")
            return

        if not self.move_base.ready():
            if self.planning_ready_expired(task, now):
                self.begin_stop(task, Result.NO_PATH, "move_base is unavailable or still canceling the old goal")
            return
        if not task.start_heading_done and not self.align_start_heading(task, now, base):
            return
        if task.config is None:
            if self.last_config is not None and not self.last_config.done:
                if self.planning_ready_expired(task, now):
                    self.begin_stop(task, Result.NO_PATH, "The previous planner configuration timed out")
                return
            xy, yaw = self.tolerances(task, approaching=True)
            task.config = self.last_config = self.planning_services.submit(self.move_base.configure, xy, yaw)
        if not task.config.done:
            if self.planning_ready_expired(task, now):
                self.begin_stop(task, Result.NO_PATH, "Planner configuration timed out")
            return
        if task.config.error:
            self.begin_stop(task, Result.NO_PATH, "Could not apply planner tolerances: " + str(task.config.error))
            return
        if not self.claim_motion(task, base):
            return
        task.replan_started = None
        destination = task.approach_target or task.target
        destination.header.stamp = task.target.header.stamp = rospy.Time.now()
        self.move_base.start(destination)
        task.move_sent = True

    def log_start_failure(self, task, pose, reason):
        grid = self.current_grid()

        def describe(point):
            cell = grid_cell(grid, point.x, point.y) if grid is not None else None
            value = grid.data[cell] if cell is not None and cell < len(grid.data) else "n/a"
            return f"({point.x:.3f},{point.y:.3f}) occupancy={value}"

        geo = (f"lat={task.goal.latitude_deg:.8f} lon={task.goal.longitude_deg:.8f}"
               if task.goal.mode == Goal.WGS84 else "local")
        rospy.logwarn("Initial plan %s attempt=%d/%d %s start=%s goal=%s requested=%s: %s",
                      task.goal_id, task.retries + 1, NAVIGATION_RETRY_LIMIT + 1, geo,
                      describe(pose.pose.pose.position), describe(task.target.pose.position),
                      describe((task.approach_target or task.target).pose.position), reason)

    def align_start_heading(self, task, now, base):
        if task.start_turn is None:
            pose = self.current_pose()
            if pose is None:
                return False
            position_error, _ = pose_error(pose.pose.pose, task.target.pose, False)
            if position_error <= self.tolerances(task, approaching=True)[0]:
                # A goal at the current position has no departure tangent.
                task.start_heading_done = True
                return True
            if (not base.stop_valid or not base.stopped or not base.velocity_valid
                    or not fresh(base.velocity.header.stamp, self.stop_freshness)):
                task.reason = "Waiting for measured stop before initial alignment"
                if self.planning_ready_expired(task, now):
                    self.begin_stop(task, Result.STOP_NOT_CONFIRMED, task.reason)
                return False
            start = PoseStamped(header=pose.header, pose=pose.pose.pose)
            if task.start_plan is None:
                task.start_plan = self.planning_services.submit(self.move_base.plan, start, task.target, 0.)
                task.reason = "Planning the initial path tangent"
            if not task.start_plan.done:
                if self.planning_ready_expired(task, now):
                    self.log_start_failure(task, pose, "Initial global plan request timed out")
                    self.begin_stop(task, Result.NO_PATH, "Initial global plan request timed out")
                return False
            error = task.start_plan.error
            poses = [] if error else task.start_plan.value.plan.poses
            tangent = initial_path_yaw((p.pose.position.x, p.pose.position.y) for p in poses)
            if tangent is None:
                if error:
                    reason = f"Initial make_plan service error: {error}"
                elif not poses:
                    reason = "Initial make_plan returned an empty path"
                else:
                    reason = f"No usable initial path tangent ({len(poses)} poses)"
                self.log_start_failure(task, pose, reason)
                # Retry the true goal first. A rolling-window path may legitimately
                # end far from the goal, so never infer a substitute from plan.back().
                if (not error and not poses and task.goal.mode == Goal.WGS84 and task.retries
                        and task.approach_target is None and not self.planning_ready_expired(task, now)):
                    xy = self.tolerances(task)[0]
                    cells = nearby_goal_cells(self.current_grid(), task.target.pose.position,
                                              start.pose.position, xy)
                    if cells:
                        x, y = cells[(task.retries - 1) % len(cells)]
                        task.approach_target = map_pose(x, y, 0.)
                        task.start_plan = self.planning_services.submit(
                            self.move_base.plan, start, task.approach_target, 0.)
                        rospy.loginfo("Initial plan %s trying nearby WGS84 approach (%.3f,%.3f) m",
                                      task.goal_id, x, y)
                        return False
                self.begin_stop(task, Result.NO_PATH, reason)
                return False
            delta = math.remainder(tangent - yaw_of(pose.pose.pose.orientation), math.tau)
            # TEB can steer onto a forward-dominant path while moving.
            # Larger departures still need a separately measured turn.
            if abs(delta) <= math.pi / 4:
                task.start_heading_done = True
                return True
            with self.dispatch_lock:
                if self.admitted_goal != task.owner:
                    return False
                # Navigation already requires LIO. Use its continuous yaw delta
                # so stationary gyro bias cannot count as progress through a turn.
                sample = self.odom
                if sample is not None and fresh(sample[0].stamp, .5) and self.relative_inputs_fresh():
                    header, relative_pose = sample
                    task.start_turn = OpenLoopTurn(header.stamp.to_sec(), relative_pose, delta, self.motion_limits,
                                                   rate=self.start_turn_rate,
                                                   tolerance=self.start_heading_tolerance)
                    task.motion_stamp = header.stamp
                    task.start_turn_deadline = now + abs(delta) / task.start_turn.rate + self.stop_timeout + 2.
            if task.start_turn is None:
                task.reason = "Waiting for fresh LIO, MID360 IMU and wheel odometry before initial alignment"
                if self.planning_ready_expired(task, now):
                    self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, task.reason)
                return False
        return self.drive_start_turn(task, now, base)

    def drive_start_turn(self, task, now, base):
        if now >= task.start_turn_deadline:
            code = Result.STOP_NOT_CONFIRMED if task.start_turn_stop_stamp is not None else Result.NO_PATH
            self.begin_stop(task, code, "Initial heading turn did not complete in time")
            return False
        if not self.claim_motion(task, base):
            return False
        issue = None
        with self.dispatch_lock:
            base = self.base
            if self.admitted_goal != task.owner or base.nav_goal_id != task.authority_id:
                return False
            if base.reason.startswith("HARD_STOP"):
                stale = base.reason.startswith("HARD_STOP SENSOR_STALE")
                code = Result.LOCALIZATION_UNAVAILABLE if stale else Result.NO_PATH
                issue = code, base.reason
            elif task.motion_issue or not fresh(task.motion_stamp, .5) or not self.relative_inputs_fresh():
                issue = Result.LOCALIZATION_UNAVAILABLE, task.motion_issue or "Initial turn lost fresh LIO, MID360 IMU or wheel odometry"
            else:
                rate = task.start_turn.command(sample_age=(rospy.Time.now() - task.motion_stamp).to_sec())
                self.publish_motion_velocity(task.authority_id, 0., rate)
                task.phase = Feedback.PREPARING
                task.reason = "Turning to the first path segment"
                if rate == 0.:
                    if task.start_turn_stop_stamp is None:
                        task.start_turn_stop_stamp = rospy.Time.now()
                    task.reason = "Confirming measured stop after initial turn"
                    if (base.stop_valid and base.stopped and base.velocity_valid
                            and fresh(base.velocity.header.stamp, self.stop_freshness)
                            and min(base.velocity.header.stamp, task.motion_stamp) > task.start_turn_stop_stamp):
                        if task.start_turn.aligned():
                            task.start_heading_done = True
                            task.start_turn = None
                            # The planner RPC can only start after the measured stop.
                            task.replan_started = now
                            task.phase, task.reason = Feedback.PLANNING, ""
                            return True
                        issue = Result.NO_PATH, "Stopped outside initial heading tolerance"
        if issue is not None:
            self.begin_stop(task, *issue)
        return False

    def watch_tracking(self, task):
        odom = self.odom
        if odom is None or not fresh(odom[0].stamp, .5):
            task.spin_samples.clear()
            task.loop_samples.clear()
            return
        if task.requires_yaw and task.target is not None:
            pose = self.current_pose()
            if pose is not None:
                distance, _ = pose_error(pose.pose.pose, task.target.pose, False)
                if distance <= self.tolerances(task, approaching=True)[0]:
                    task.spin_samples.clear()
                    task.loop_samples.clear()
                    return
        stamp = odom[0].stamp.to_sec()
        spinning = observe_spin(task.spin_samples, stamp, odom[1])
        looping = observe_loop(task.loop_samples, stamp, odom[1])
        if not spinning and not looping:
            return
        task.spin_samples.clear()
        task.loop_samples.clear()
        if looping:
            self.begin_stop(task, Result.NO_PATH, "Navigation circled while tracking, stopping to replan")
        elif task.spin_attempted:
            self.begin_stop(task, Result.NO_PATH, "Navigation spun again after backing out")
        else:
            task.spin_attempted = True
            self.begin_stop(task, Result.SUCCESS, "Navigation spin detected, confirming measured stop",
                            after_stop=self.start_spin_backup)

    def start_spin_backup(self, task, now):
        odom, grid = self.odom, self.local_grid
        if (odom is None or not fresh(odom[0].stamp, .5)
                or grid is None or not fresh(grid.header.stamp, 1.5) or not fresh(self.scan_stamp, .5)):
            self.finish(task, Result.LOCALIZATION_UNAVAILABLE, "Spin recovery requires fresh odometry and lidar")
            return
        occupancy = grid_occupancy(grid)
        if occupancy is None or not swept_clear(odom[1], -1., 0., self.footprint, occupancy, .30):
            self.finish(task, Result.NO_PATH, "Spin recovery rear corridor is not observed clear")
            return
        with self.dispatch_lock:
            if self.admitted_goal != task.owner:
                return
            self.reset_private_motion(task)
            task.phase, task.reason = Feedback.PLANNING, "Backing out after a navigation spin"
            task.controller = BaseGo(odom[0].stamp.to_sec(), odom[1], -.28, .15, self.motion_limits)
            task.motion_stamp = odom[0].stamp
            task.spin_backup_deadline = now + 5.
            task.replan_started = now

    def resume_after_spin_backup(self, task, now):
        with self.dispatch_lock:
            if self.admitted_goal != task.owner:
                return
            controller = self.motion_measurement(task)
            if controller is not None and task.motion_stamp > task.stop_stamp and controller.arrived():
                self.reset_private_motion(task)
                task.controller = None
                task.phase, task.reason = Feedback.PLANNING, "Replanning after a navigation spin"
                task.replan_started = now
                self.last_velocity_goal = ""
                return
        if now >= task.stop_deadline:
            self.finish(task, Result.NO_PATH, "Spin recovery reverse was not confirmed at measured stop")

    def claim_motion(self, task, base):
        if task.grant is None:
            with self.dispatch_lock:
                if self.admitted_goal != task.owner:
                    return False
                if self.last_disable is not None:
                    if not self.last_disable.done:
                        return False
                    if not self.authority_released(self.last_disable):
                        self.last_disable = self.services.submit(self.claim, *self.last_disable_args)
                        return False
                task.control_epoch = base.control_epoch
                claim = self.claim_relative if task.guard_disabled else self.claim
                task.grant = self.services.submit(claim, task.authority_id, True, task.control_epoch)
            return False
        if not task.grant.done:
            return False
        if task.grant.error or not task.grant.value.accepted:
            reason = str(task.grant.error) if task.grant.error else task.grant.value.reason
            if not task.grant.error and reason == "mission command stream owns motion":
                self.begin_interruption(task, Result.HELD, reason)
            else:
                self.begin_stop(task, Result.BASE_FAULT, "Base rejected navigation authority: " + reason)
            return False
        return True

    def publish_motion_velocity(self, goal_id, linear, angular):
        message = NavigationVelocity(goal_id=goal_id)
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "base_link"
        message.twist.linear.x, message.twist.angular.z = linear, angular
        self.velocity.publish(message)

    @staticmethod
    def tolerances(task, *, approaching=False):
        geographic = task.goal.mode == Goal.WGS84
        xy = task.goal.xy_tolerance_m or (.50 if geographic else .20)
        if approaching and task.approach_target is not None:
            # Reserve the offset from the original goal before configuring TEB.
            xy -= pose_error(task.approach_target.pose, task.target.pose, False)[0]
        if approaching and task.goal.require_geographic_verification:
            # Leave room for the pose to settle before the stopped MAP and GNSS checks.
            xy *= .8
        if approaching and geographic:
            # Never use the full acceptance circle to stop early on a clear path.
            xy = min(.08, xy)
        yaw = (task.goal.yaw_tolerance_rad or .30) if task.requires_yaw else 3.15
        return xy, yaw

    def release(self, task):
        self.ownership.disarm(task.owner)
        self.move_base.cancel()
        if task.grant is not None and task.stop_call is None:
            self.last_disable_args = task.authority_id, False, task.control_epoch
            task.stop_call = self.last_disable = self.services.submit(self.claim, *self.last_disable_args)

    @staticmethod
    def authority_released(call):
        return (call.done and call.error is None and
                (call.value.accepted or call.value.reason == "goal has no navigation authority"))

    def planning_ready_expired(self, task, now):
        started = task.accepted if task.replan_started is None else task.replan_started
        return now - started > self.startup_timeout

    def begin_settle(self, task, now, base):
        if not self.claim_motion(task, base):
            return
        with self.dispatch_lock:
            base = self.base
            if (self.admitted_goal != task.owner or self.control_failure(base, task)
                    or base.nav_goal_id != task.authority_id):
                return
            self.ownership.disarm(task.owner)
            self.move_base.cancel()
            if task.motion_kind == TURN:
                task.controller.pause()
            if not task.guard_disabled and base.reason.startswith("HARD_STOP"):
                task.settle_guard_reason = base.reason
            task.settling = True
            task.phase, task.reason = Feedback.STOPPING, "Verifying the measured stopped pose"
            task.stop_stamp = rospy.Time.now()
            task.stop_observed_at = None
            task.stop_deadline = now + self.stop_timeout
            self.publish_motion_velocity(task.authority_id, 0., 0.)

    def settle(self, task, now):
        if self.reference_changed(task):
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "The accepted geographic reference changed")
            return

        with self.dispatch_lock:
            if self.admitted_goal != task.owner:
                return
            base = self.base
            issue = self.control_failure(base, task)
            guard = task.settle_guard_reason
            stopped = pose_ready = arrived = False
            if issue is None and base.nav_goal_id != task.authority_id:
                issue = Result.HELD, "Navigation no longer owns base motion"
            if issue is None and not task.guard_disabled and base.reason.startswith("HARD_STOP"):
                guard = base.reason
            if issue is None and not guard:
                self.publish_motion_velocity(task.authority_id, 0., 0.)
                stopped = self.observed_stop(task, base)[1]
                if not stopped:
                    task.stop_observed_at = None
                elif task.stop_observed_at is None:
                    task.stop_observed_at = base.velocity.header.stamp
                if stopped:
                    stamp, within_tolerance = self.settled_pose(task)
                    pose_ready = stamp is not None and stamp >= task.stop_observed_at
                    if pose_ready:
                        arrived = within_tolerance
                        if not arrived and now < min(task.stop_deadline, task.deadline):
                            self.resume_settling_motion(task, now)
                            return

        if issue is not None:
            self.begin_interruption(task, *issue)
        elif guard:
            self.stop_settling_for_guard(task, guard)
        elif now >= task.deadline:
            self.begin_stop(task, Result.TIMEOUT, f"{task.owner[0]} deadline exceeded")
        elif arrived:
            self.begin_stop(task, Result.SUCCESS, "Target reached and measured stop confirmed")
        elif now >= task.stop_deadline:
            if pose_ready:
                self.begin_stop(task, Result.NO_PATH, "Final stopped pose is outside tolerance after the settle window")
            elif stopped:
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Fresh pose at measured stop is unavailable")
            else:
                self.begin_stop(task, Result.STOP_NOT_CONFIRMED, "Measured stop unavailable during arrival")

    def stop_settling_for_guard(self, task, reason):
        code = MotionResult.BLOCKED if task.motion_kind else Result.NO_PATH
        if reason.startswith("HARD_STOP SENSOR_STALE"):
            code = Result.LOCALIZATION_UNAVAILABLE
        self.begin_stop(task, code, reason)

    def settled_pose(self, task):
        if task.motion_kind:
            if task.motion_kind == DIRECT:
                self.update_direct_pose(task)
            controller = self.motion_measurement(task)
            if controller is None:
                return None, False
            return task.motion_stamp, controller.arrived()
        pose = self.current_pose()
        if pose is None:
            return None, False
        position, heading = pose_error(pose.pose.pose, task.target.pose, task.requires_yaw)
        xy, yaw = self.tolerances(task)
        return pose.header.stamp, position <= xy and (heading is None or heading <= yaw)

    @staticmethod
    def resume_settling_motion(task, now):
        if task.motion_kind == GO:
            task.controller.resume_after_stop()
        if not task.motion_kind:
            task.replan_started = now
            task.spin_samples.clear()
            task.loop_samples.clear()
        task.phase = Feedback.NAVIGATING if task.motion_kind else Feedback.PLANNING
        task.reason = "Correcting the stopped pose under the same Action"
        task.settling = False
        task.stop_stamp = task.stop_observed_at = None
        task.move_sent = task.velocity_armed = False

    def begin_stop(self, task, code, reason, *, after_stop=None):
        if task.external_stop:
            return
        if task.stop_code == code and task.phase == Feedback.STOPPING:
            return
        if task.motion_kind or task.controller is not None or task.start_turn is not None:
            with self.dispatch_lock:
                if self.admitted_goal == task.owner:
                    self.publish_motion_velocity(task.authority_id, 0., 0.)
        stopping = task.phase == Feedback.STOPPING
        was_settling, task.settling = task.settling, False
        self.release(task)
        task.stop_code, task.reason, task.phase = code, reason, Feedback.STOPPING
        task.after_stop = after_stop
        task.stop_stamp = rospy.Time.now()
        task.stop_observed_at = None
        if not stopping or was_settling or not task.motion_kind:
            task.stop_deadline = monotonic() + self.stop_timeout

    def begin_interruption(self, task, code, reason):
        if not task.external_stop:
            self.begin_stop(task, code, reason)
            task.external_stop = True

    def observed_stop(self, task, base=None):
        base = self.base if base is None else base
        valid = (base is not None and fresh(base.header.stamp, .5) and base.stop_valid
                 and base.velocity_valid and fresh(base.velocity.header.stamp, self.stop_freshness)
                 and task.stop_stamp is not None and base.velocity.header.stamp > task.stop_stamp)
        return valid, bool(valid and base.stopped)

    def stop_confirmed(self, task, base=None):
        base = self.base if base is None else base
        if not self.observed_stop(task, base)[1]:
            return False
        if task.after_stop is not None and (base.nav_goal_id or base.active_velocity_source != "zero"):
            return False
        if task.stop_call is None:
            return True
        return self.authority_released(task.stop_call) and base.nav_goal_id != task.authority_id

    def confirm_stop(self, task, now):
        if task.external_stop:
            valid, stopped = self.observed_stop(task)
            other_owner = self.base is not None and (
                self.base.manual_override or self.base.active_velocity_source == "mission")
            if (valid and (stopped or other_owner)) or now >= task.stop_deadline:
                self.finish(task, task.stop_code, task.reason)
            return
        if task.motion_kind or task.after_stop is not None:
            with self.dispatch_lock:
                base = self.base
                stopped = self.stop_confirmed(task, base)
                if not stopped:
                    task.stop_observed_at = None
                elif task.stop_observed_at is None:
                    task.stop_observed_at = base.velocity.header.stamp
        else:
            stopped = self.stop_confirmed(task)
        if not stopped:
            if now < task.stop_deadline:
                call = task.stop_call
                if call is not None and call.done and not self.authority_released(call):
                    task.stop_call = self.last_disable = self.services.submit(self.claim, *self.last_disable_args)
                return
            code = Result.STOP_NOT_CONFIRMED if task.stop_code in (
                Result.CANCELED, Result.SUCCESS, MotionResult.BLOCKED) else task.stop_code
            self.finish(task, code, task.reason + "; stop could not be confirmed")
            return
        if task.stop_code != Result.SUCCESS:
            self.finish(task, task.stop_code, task.reason)
            return
        if task.after_stop is not None:
            task.after_stop(task, now)
            return
        if task.motion_kind:
            self.confirm_motion(task, now)
            return
        pose = self.current_pose()
        if pose is None:
            self.finish(task, Result.LOCALIZATION_UNAVAILABLE, "Fresh final pose unavailable")
            return
        position_error, yaw_error = pose_error(pose.pose.pose, task.target.pose, task.requires_yaw)
        xy, yaw = self.tolerances(task)
        if position_error > xy or (yaw_error is not None and yaw_error > yaw):
            self.finish(task, Result.NO_PATH, "Final stopped pose is outside the requested tolerance")
        elif task.goal.require_geographic_verification:
            task.phase, task.reason = Feedback.VERIFYING, "Waiting for a fresh stopped RTK observation"
            task.verify_deadline = min(task.deadline, now + 5.0)
        else:
            self.finish(task, Result.SUCCESS, "Target reached and measured stop confirmed")

    def confirm_motion(self, task, now):
        if task.motion_kind == DIRECT:
            self.update_direct_pose(task)
        self.finish(task, Result.SUCCESS, "Target reached and measured stop confirmed", confirm_at=now)

    @staticmethod
    def reset_private_motion(task):
        task.grant = task.config = task.control_epoch = None
        task.stop_call = task.stop_stamp = task.stop_code = None
        task.stop_observed_at = task.after_stop = None
        task.move_sent = task.velocity_armed = False

    def verify(self, task, now):
        if not self.observed_stop(task)[1]:
            self.begin_stop(task, Result.STOP_NOT_CONFIRMED, "Measured stop became unavailable during verification")
            return
        check = self.geo.verify(task.projected, task.stop_stamp.to_nsec(), self.tolerances(task)[0])
        if check.valid or now >= task.verify_deadline:
            task.arrival = check
            code = Result.SUCCESS if check.arrived else Result.GEOGRAPHIC_VERIFICATION_FAILED
            self.finish(task, code, check.reason)

    @staticmethod
    def result_for(goal, code, reason):
        result = Result(code=code, reason=reason)
        if goal.mode == Goal.WGS84:
            result.latitude_deg = goal.latitude_deg
            result.longitude_deg = goal.longitude_deg
            result.has_altitude = goal.has_altitude
            result.altitude_ellipsoid_m = goal.altitude_ellipsoid_m
        return result

    def retry_navigation(self, task, code, reason, base):
        if (task.motion_kind not in ("", DIRECT) or task.external_stop or self.admitted_goal != task.owner
                or code not in (Result.NO_PATH, Result.LOCALIZATION_UNAVAILABLE,
                                Result.GEOGRAPHIC_VERIFICATION_FAILED, MotionResult.BLOCKED)):
            return False
        now = monotonic()
        retry_at = now + NAVIGATION_RETRY_DELAY
        if (task.retries >= NAVIGATION_RETRY_LIMIT or retry_at >= task.deadline
                or self.control_failure(base, task) or not self.stop_confirmed(task, base)
                or base.nav_goal_id or base.active_velocity_source != "zero"):
            return False
        self.reset_private_motion(task)
        task.retries += 1
        task.retry_at = task.replan_started = retry_at
        task.phase = Feedback.PLANNING
        task.reason = f"Retrying navigation ({task.retries}/{NAVIGATION_RETRY_LIMIT}): {reason}"
        task.settling = False
        task.settle_guard_reason = ""
        task.arrival = None
        task.spin_samples.clear()
        task.loop_samples.clear()
        task.motion_stamp = None
        task.motion_issue = ""
        task.start_plan = task.start_turn = task.start_turn_stop_stamp = None
        # A new path can leave on the opposite side of an obstacle, even
        # when the public map goal is unchanged. Recheck after the stop.
        if task.approach_target is not None or (not task.motion_kind and code == Result.NO_PATH):
            task.approach_target = None
            task.start_heading_done = False
        self.last_velocity_goal = ""
        if task.motion_kind == DIRECT:
            p = task.goal.local_target.pose.position
            task.controller = NavigateDirect(p.x, p.y, self.motion_limits, **self.direct_settings)
        else:
            task.controller = None
            if self.reference_changed(task):
                task.projected = task.target = None
                task.start_heading_done = False
        return True

    def finish(self, task, code, reason, *, confirm_at=None, replacing_canceled=False):
        with self.dispatch_lock:
            if code == Result.SUCCESS and task.settle_guard_reason:
                return
            base = self.base
            controller = self.motion_measurement(task) if task.motion_kind else None
            confirmed_stop = False
            if confirm_at is not None:
                if self.admitted_goal != task.owner or not self.stop_confirmed(task, base):
                    return
                confirmed_stop = True
                if task.stop_observed_at is None:
                    task.stop_observed_at = base.velocity.header.stamp
                if controller is None or task.motion_stamp < task.stop_observed_at:
                    if confirm_at < task.stop_deadline:
                        return
                    code = Result.LOCALIZATION_UNAVAILABLE
                    reason = task.motion_issue or "Fresh final pose at measured stop is unavailable"
                    controller = None
                elif not controller.arrived():
                    code, reason = Result.NO_PATH, "Final stopped pose is outside the motion tolerance"
            elif replacing_canceled:
                confirmed_stop = self.stop_confirmed(task, base)
                if not confirmed_stop:
                    code = Result.STOP_NOT_CONFIRMED
            elif task.motion_kind and code in (Result.CANCELED, MotionResult.BLOCKED):
                if not self.stop_confirmed(task, base):
                    return
                confirmed_stop = True
            if self.retry_navigation(task, code, reason, base):
                return
            result = (motion_result(task.motion_kind, code, reason, controller) if task.motion_kind
                      else self.result_for(task.goal, code, reason))
            if code != Result.REPLACED:
                result.stop_valid, result.stopped = (True, True) if confirmed_stop else self.observed_stop(task, base)
            self.ownership.cancel(task.owner)
            if self.admitted_goal == task.owner:
                self.admitted_goal = None
            if self.admitted_handle is task.handle:
                self.admitted_handle = None
            if self.relative_task is task:
                self.relative_task = None
            self.task = None
        if not task.motion_kind:
            if code != Result.REPLACED:
                result.stop_commanded = bool(not task.external_stop and task.stop_call is not None
                                             and task.stop_call.done and task.stop_call.error is None
                                             and task.stop_call.value.accepted)
            self.set_navigation_errors(task, result)
        if code == Result.SUCCESS:
            task.handle.set_succeeded(result, reason)
        elif code in (Result.CANCELED, Result.REPLACED):
            task.handle.set_canceled(result, reason)
        else:
            task.handle.set_aborted(result, reason)
        self.last_result = (task.goal_id, code, rospy.Time.now())

    def set_navigation_errors(self, task, result):
        pose = self.current_pose()
        if task.target is not None and pose is not None:
            error, yaw_error = pose_error(pose.pose.pose, task.target.pose, task.requires_yaw)
            result.position_error_valid, result.position_error_m = True, error
            result.error_source = "map"
            if yaw_error is not None:
                result.yaw_error_valid, result.yaw_error_rad = True, yaw_error
        if task.arrival and task.arrival.valid:
            result.position_error_valid, result.position_error_m = True, task.arrival.error_m
            result.error_source = "gnss_xy"

    def publish_status(self):
        status = UgvStatus()
        status.header.stamp = rospy.Time.now()
        if self.last_result is not None:
            status.last_goal_id, status.last_result_code, status.last_result_stamp = self.last_result
            status.last_result_valid = True
        task = self.task
        if task:
            status.goal_id, status.phase, status.navigation_reason = task.goal_id, task.phase, task.reason
            if task.motion_kind:
                status.navigation_reason = task.reason or task.motion_kind
                with self.dispatch_lock:
                    feedback = motion_feedback(task.motion_kind, task.phase, self.motion_measurement(task))
                task.handle.publish_feedback(feedback)
                self.status.publish(status)
                return
            feedback = Feedback(phase=task.phase, goal_id=task.goal_id, reason=task.reason)
            base, pose = self.base, self.current_pose()
            if base is not None and base.velocity_valid and fresh(base.velocity.header.stamp, self.stop_freshness):
                feedback.velocity, feedback.velocity_valid = base.velocity, True
            if task.target is not None:
                feedback.projected_target = task.target
                feedback.projected_target_valid = True
                feedback.transform_version = task.projected.transform_version if task.projected else 0
                if pose is not None:
                    feedback.remaining_distance_m = pose_error(pose.pose.pose, task.target.pose, False)[0]
                    feedback.remaining_distance_valid = True
            task.handle.publish_feedback(feedback)
        self.status.publish(status)

    def run(self):
        while not rospy.is_shutdown():
            self.receive_events()
            now = monotonic()
            task = self.task
            if task is not None:
                try:
                    self.move(task, now)
                except (ValueError, RuntimeError) as exc:
                    rospy.logwarn("Navigation goal failed: %s", exc)
                    self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, str(exc))
            if now - self.last_status_at >= .1:
                self.publish_status()
                self.last_status_at = now
            sleep(.02)


if __name__ == "__main__":
    rospy.init_node("slicer_navigate")
    NavigationServer().run()
