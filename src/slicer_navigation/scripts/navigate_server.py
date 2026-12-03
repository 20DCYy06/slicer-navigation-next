#!/usr/bin/env python3
"""Own navigation, RTK calibration, and their shared private goal execution."""
from copy import deepcopy
from dataclasses import dataclass, field
from functools import partial
import math
from queue import Empty, SimpleQueue
from threading import Lock
from time import monotonic, sleep
from uuid import uuid4

import actionlib
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, Pose, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf.transformations import quaternion_from_euler
from tf2_geometry_msgs import do_transform_pose

from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointFeedback as Feedback
from slicer_interfaces.msg import NavigateToPointGoal as Goal, NavigateToPointResult as Result
from slicer_interfaces.msg import BaseGoResult as MotionResult
from slicer_interfaces.msg import NavigationVelocity, UgvStatus
from slicer_interfaces.srv import NavigationAuthority
from slicer_localization.geographic_node import RosGeographicSession
from slicer_localization.geographic_session import GeographicUnavailable

from slicer_base.motion_guard import MotionLimits
from slicer_navigation.arrival_check import pose_error, yaw_of
from slicer_navigation.direct_motion import NavigateDirect
from slicer_navigation.goal_ownership import GoalOwnership
from slicer_navigation.motion_actions import ACTIONS, DIRECT, GO, TURN, motion_feedback, motion_result, validate_motion
from slicer_navigation.move_base_adapter import MOVE_BASE, MoveBaseAdapter, SerialServiceCalls
from slicer_navigation.msg import PlannerVelocity
from slicer_navigation.observed_space import grid_cell, grid_occupancy, preparation_candidate
from slicer_navigation.relative_motion import BaseGo, BaseTurn, MotionPathError
from slicer_navigation.rtk_return import AlignmentReturn, OdomTrace, return_min_clearance_m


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
    projected: object = None
    drive_target: PoseStamped = None
    preparation: bool = False
    grant: object = None
    control_epoch: int = None
    config: object = None
    move_sent: bool = False
    velocity_armed: bool = False
    stop_code: int = None
    stop_stamp: object = None
    stop_observed_at: object = None
    stop_deadline: float = 0.0
    stop_call: object = None
    external_stop: bool = False
    settling: bool = False
    guard_stop_reason: str = ""
    verify_deadline: float = 0.0
    arrival: object = None
    calibration: bool = False
    alignment_version: int = 0
    preparation_trace: OdomTrace = None
    return_path: AlignmentReturn = None
    return_progress: tuple = None
    return_error: tuple = None
    motion_kind: str = ""
    controller: object = None
    motion_stamp: object = None
    motion_issue: str = ""
    authority_id: str = field(default_factory=lambda: uuid4().hex)

    @property
    def owner(self):
        kind = self.motion_kind or ("CalibrateRTK" if self.calibration else "Navigate")
        return kind, self.goal_id, self.authority_id

    @property
    def requires_yaw(self):
        return not self.motion_kind and self.goal.mode == Goal.LOCAL_POSE and self.goal.has_yaw


def fresh(stamp, limit, now=None):
    if stamp.is_zero():
        return False
    if now is None:
        now = rospy.Time.now()
    return 0 <= (now - stamp).to_sec() <= limit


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
        self.relative_task = None
        self.inbox = SimpleQueue()
        self.services = SerialServiceCalls()
        self.last_config = None
        self.last_disable = None
        self.last_disable_args = None
        self.cache_refresh = None
        self.grid_after = rospy.Time()
        motion = rospy.get_param("/ugv/motion")
        self.footprint = motion["footprint"]
        self.return_limits = MotionLimits(motion)
        self.return_min_clearance_m = return_min_clearance_m(motion)
        return_max = float(motion.get("calibration_return_max_linear_mps", .50))
        if not math.isfinite(return_max) or return_max <= 0.:
            raise ValueError("calibration_return_max_linear_mps must be finite and positive")
        self.return_max = min(return_max, self.return_limits.max_linear_mps, .80)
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
        self.preparation_timeout = rospy.get_param("~preparation_timeout_s", 60.0)
        self.geo = RosGeographicSession(preparation_timeout_s=self.preparation_timeout)
        self.move_base = MoveBaseAdapter()
        self.transforms = tf2_ros.Buffer()
        self.transform_listener = tf2_ros.TransformListener(self.transforms)
        self.claim = rospy.ServiceProxy("/ugv/internal/nav_authority", NavigationAuthority)
        self.velocity = rospy.Publisher("/ugv/internal/nav_velocity", NavigationVelocity, queue_size=1)
        self.status = rospy.Publisher("/ugv/internal/navigation_status", UgvStatus, queue_size=1)
        self.subscribers = [
            rospy.Subscriber("/ugv/internal/base_status", UgvStatus, self.on_base, queue_size=1),
            rospy.Subscriber("/odometry/global", Odometry, self.on_pose, queue_size=1),
            rospy.Subscriber("/lio/odom", Odometry, self.on_lio, queue_size=5),
            rospy.Subscriber("/scan", LaserScan, self.on_scan, queue_size=1),
            rospy.Subscriber(MOVE_BASE + "/global_costmap/costmap", OccupancyGrid, self.on_grid, queue_size=1),
            rospy.Subscriber(MOVE_BASE + "/local_costmap/costmap", OccupancyGrid, self.on_local_grid, queue_size=1),
            rospy.Subscriber(MOVE_BASE + "/DWAPlannerROS/command", PlannerVelocity, self.on_velocity,
                             queue_size=1, tcp_nodelay=True),
        ]
        self.server = actionlib.ActionServer("/ugv/navigate", NavigateToPointAction,
                                             self.on_goal, self.on_cancel, auto_start=False)
        self.calibration_server = actionlib.ActionServer(
            "/ugv/calibrate_rtk", NavigateToPointAction,
            partial(self.on_goal, calibration=True), partial(self.on_cancel, calibration=True),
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
            if (task is not None and self.admitted_goal == task.owner
                    and msg.nav_goal_id == task.authority_id and fresh(msg.header.stamp, .5)
                    and msg.reason.startswith("HARD_STOP")):
                task.guard_stop_reason = msg.reason
                self.ownership.disarm(task.owner)
            if task is not None and task.phase == Feedback.STOPPING and not self.observed_stop(task, msg)[1]:
                task.stop_observed_at = None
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
        if msg.header.frame_id != "odom" or msg.child_frame_id != "base_link":
            with self.dispatch_lock:
                self.odom = None
                if self.relative_task is not None:
                    self.relative_task.motion_issue = "Odom reference frame changed"
            return
        header = msg.header
        self.lio_stamp = header.stamp
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        valid = (all(math.isfinite(v) for v in (p.x, p.y))
                 and abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) <= .02
                 and fresh(header.stamp, .5))
        with self.dispatch_lock:
            previous = self.odom
            self.odom = (header, (p.x, p.y, yaw_of(q))) if valid else None
            task = self.relative_task
            if task is None or task.motion_issue:
                return
            try:
                if self.odom is None:
                    raise ValueError("Fresh continuous odom is required")
                if previous is not None and header.seq < previous[0].seq:
                    raise ValueError("Odom publisher sequence restarted")
                task.controller.observe(header.stamp.to_sec(), self.odom[1])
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
        if not fresh(self.lio_stamp, .5):
            return
        if not all(math.isfinite(v) for v in (msg.twist.linear.x, msg.twist.angular.z)):
            return

        def publish(owner):
            _, _, goal_id = owner
            self.velocity.publish(NavigationVelocity(header=msg.header, goal_id=goal_id, twist=msg.twist))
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
                grid = self.current_grid()
                if grid is None or not self.geo.ready:
                    return None
                target = self.geo.project(goal.latitude_deg, goal.longitude_deg, altitude)
            except GeographicUnavailable:
                return None
            except ValueError as exc:
                return Result.OUTSIDE_MAP, str(exc)
            if grid_cell(grid, target.x, target.y) is None:
                return Result.OUTSIDE_MAP, "The WGS84 target is outside the current global costmap"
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
        grid = self.current_grid()
        if grid is not None and grid_cell(grid, xyz.x, xyz.y) is None:
            return Result.OUTSIDE_MAP, "Local target is outside the current global costmap"
        return None

    def on_goal(self, handle, calibration=False, motion_kind=""):
        goal_id, goal = handle.get_goal_id().id, handle.get_goal()
        if motion_kind:
            reason = validate_motion(motion_kind, goal)
            issue = (Result.INVALID_GOAL, reason) if reason else None
            if issue is None and motion_kind == DIRECT and self.direct_outside_map(goal):
                issue = Result.OUTSIDE_MAP, "Direct target is outside the current global costmap"
        elif calibration:
            issue = None
            if goal.mode != 0 or goal.timeout.to_sec() < 0:
                issue = Result.INVALID_GOAL, "Calibration accepts the default goal mode and optional timeout"
        else:
            issue = self.validate(goal)
        if issue:
            self.reject(handle, goal_id, goal, motion_kind, *issue)
            return
        with self.dispatch_lock:
            relative = motion_kind in (GO, TURN)
            if self.relative_task is not None or (
                    relative and (self.admitted_goal is not None or self.task is not None)):
                issue = (MotionResult.BUSY if motion_kind else Result.HELD,
                         "Motion is busy with an active or pending Action")
            else:
                accepted = monotonic()
                deadline = accepted + (goal.timeout.to_sec() or self.default_timeout)
                task = Task(handle, accepted, deadline, goal_id, goal,
                            calibration=calibration, motion_kind=motion_kind)
                if motion_kind:
                    task.phase = Feedback.PREPARING
                if relative:
                    issue = self.admit_relative(task)
                elif motion_kind == DIRECT:
                    p = goal.local_target.pose.position
                    task.controller = NavigateDirect(p.x, p.y, self.return_limits, **self.direct_settings)
            if issue is None:
                self.ownership.accept(task.owner, valid=True)
                self.admitted_goal, self.admitted_handle = task.owner, handle
                handle.set_accepted()
                self.inbox.put(("goal", task))
        if issue is not None:
            self.reject(handle, goal_id, goal, motion_kind, *issue)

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
        if self.odom is None or not fresh(self.odom[0].stamp, .5):
            return Result.LOCALIZATION_UNAVAILABLE, "Fresh continuous odom is required at acceptance"
        header, pose = self.odom
        stamp = header.stamp.to_sec()
        if task.motion_kind == GO:
            task.controller = BaseGo(stamp, pose, task.goal.distance_m, task.goal.max_speed_mps,
                                     self.return_limits, **self.go_settings)
        else:
            task.controller = BaseTurn(stamp, pose, task.goal.angle_deg,
                                       self.return_limits, **self.turn_settings)
        task.motion_stamp = header.stamp
        self.relative_task = task
        return None

    def direct_outside_map(self, goal):
        grid = self.current_grid()
        p = goal.local_target.pose.position
        return grid is not None and grid_cell(grid, p.x, p.y) is None

    def on_cancel(self, handle, calibration=False, motion_kind=""):
        kind = motion_kind or ("CalibrateRTK" if calibration else "Navigate")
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
            if calibration or motion_kind or (self.task is not None and self.task.owner == owner
                                               and self.task.return_path is not None):
                self.publish_return_velocity(owner[2], 0., 0.)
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
        if grid is not None and fresh(grid.header.stamp, 1.5) and grid.header.stamp > self.grid_after:
            return grid
        return None

    def move(self, task, now):
        base = self.base
        if task.guard_stop_reason and (
                task.settling or task.phase != Feedback.STOPPING or task.stop_code == Result.SUCCESS):
            code = MotionResult.BLOCKED if task.motion_kind else Result.NO_PATH
            if task.guard_stop_reason.startswith("HARD_STOP SENSOR_STALE"):
                code = Result.LOCALIZATION_UNAVAILABLE
            self.begin_stop(task, code, task.guard_stop_reason)
            return
        if task.settling:
            self.settle(task, now, base)
            return
        if task.phase == Feedback.STOPPING:
            issue = self.control_failure(base, task)
            if task.stop_code == Result.SUCCESS and issue and issue[0] in (
                    Result.ESTOP, Result.MANUAL_OVERRIDE, Result.HELD):
                self.begin_interruption(task, *issue)
                return
            if task.preparation_trace is not None and task.stop_code == Result.SUCCESS:
                try:
                    task.preparation_trace.record(*self.return_pose())
                except ValueError as exc:
                    self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, str(exc))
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
        if task.motion_kind:
            self.drive_motion(task, now, base)
            return
        if task.phase == Feedback.VERIFYING:
            self.verify(task, now)
            return

        if task.return_path is not None:
            self.drive_return(task, now, base)
            return

        if task.preparation_trace is not None:
            task.preparation_trace.record(*self.return_pose())

        if task.calibration and self.geo.version:
            self.geographic_target(task, now)
            return

        if self.cache_refresh is not None:
            if not self.cache_refresh.done:
                return
            refresh, self.cache_refresh = self.cache_refresh, None
            if refresh.error:
                self.begin_stop(task, Result.NO_PATH, "Could not refresh costmaps after alignment")
                return
            self.grid_after = refresh.value

        pose, grid = self.current_pose(), self.current_grid()
        if not pose or grid is None or self.scan_stamp <= self.grid_after or not fresh(self.scan_stamp, .5):
            if task.move_sent or now - task.accepted > self.startup_timeout:
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Fresh localization, lidar scan and costmap are required")
            return
        geo_goal = task.calibration or task.goal.mode == Goal.WGS84
        if geo_goal and not self.geographic_target(task, now):
            return
        if task.target is None and not geo_goal:
            task.target = deepcopy(task.goal.local_target)
            if not task.requires_yaw:
                task.target.pose.orientation = pose.pose.pose.orientation

        if task.drive_target is None:
            task.drive_target = task.target
        point = task.drive_target.pose.position
        if grid_cell(grid, point.x, point.y) is None:
            self.begin_stop(task, Result.OUTSIDE_MAP, "Navigation target is outside the current global costmap")
            return
        if not task.preparation and not task.requires_yaw:
            position_error, _ = pose_error(pose.pose.pose, task.target.pose, False)
            if position_error <= self.tolerances(task, approaching=task.move_sent)[0]:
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
        if task.motion_issue or task.motion_stamp is None or not fresh(task.motion_stamp, .5):
            return None
        return task.controller

    def drive_motion(self, task, now, base):
        if task.motion_issue:
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, task.motion_issue)
            return
        if base.nav_goal_id == task.authority_id and base.reason.startswith("HARD_STOP"):
            stale = base.reason.startswith("HARD_STOP SENSOR_STALE")
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE if stale else MotionResult.BLOCKED, base.reason)
            return
        grid = self.local_grid
        if (grid is None or not fresh(grid.header.stamp, 1.5) or not fresh(self.scan_stamp, .5)
                or not base.velocity_valid or not fresh(base.velocity.header.stamp, self.stop_freshness)):
            if task.grant is not None or now - task.accepted >= self.startup_timeout:
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE,
                                "Fresh local costmap, lidar and measured velocity are required")
            return
        if task.motion_kind == DIRECT:
            self.update_direct_pose(task)
            if self.current_grid() is None:
                if task.grant is not None or now - task.accepted >= self.startup_timeout:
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
            if task.motion_kind != DIRECT or task.grant is not None or now - task.accepted >= self.startup_timeout:
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE,
                                task.motion_issue or "Fresh pose for motion is unavailable")
            return
        # Even a zero-distance goal needs the atomic grant. A zero mission
        # stream can own the mux while the public velocity source reads "zero".
        if not self.claim_motion(task, base) or base.nav_goal_id != task.authority_id:
            return
        if arrived:
            self.begin_settle(task, now, base)
            return
        try:
            with self.dispatch_lock:
                if (self.admitted_goal == task.owner and not task.guard_stop_reason
                        and self.motion_measurement(task) is not None):
                    self.publish_return_velocity(task.authority_id, *controller.command())
                    task.phase = Feedback.NAVIGATING
                    aligning = task.motion_kind == DIRECT and controller.aligning
                    task.reason = f"{task.motion_kind}: " + ("aligning to target" if aligning else "executing")
        except MotionPathError as exc:
            self.begin_stop(task, Result.NO_PATH, str(exc))

    def geographic_target(self, task, now):
        if not self.geo.operational:
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Geographic navigation is disabled")
            return False
        if task.projected is not None:
            if self.geo.ready and self.geo.version == task.projected.transform_version:
                return True
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Fresh RTK or the accepted alignment was lost")
            return False
        if self.geo.version and not self.geo.ready:
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "The current alignment needs fresh RTK observations")
            return False
        if self.geo.ready:
            if task.calibration:
                if not self.claim_motion(task, self.base):
                    return False
                task.alignment_version = self.geo.version
                self.begin_stop(task, Result.SUCCESS, "Checking measured stop for the current RTK alignment")
                return False
            goal = task.goal
            try:
                task.projected = self.geo.project(goal.latitude_deg, goal.longitude_deg,
                    goal.altitude_ellipsoid_m if goal.has_altitude else None)
            except GeographicUnavailable as exc:
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, str(exc))
                return False
            except ValueError as exc:
                self.begin_stop(task, Result.OUTSIDE_MAP, str(exc))
                return False
            target = task.projected
            task.target = map_pose(target.x, target.y, 0.0)
            task.phase, task.reason = Feedback.PLANNING, ""
            return True
        task.phase, task.reason = Feedback.PREPARING, "Collecting aligned RTK and LIO motion"
        if now - task.accepted > self.preparation_timeout:
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Geographic preparation exceeded its time limit")
            return False
        if not self.geo.can_prepare:
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "RTK or synchronized preparation poses unavailable")
            return False
        self.geo.begin_preparation()
        task.preparation = True
        if self.geo.candidate_ready():
            self.begin_stop(task, Result.SUCCESS, "Alignment candidate ready")
            return False
        if task.drive_target is None:
            return self.choose_preparation_target(task, now)
        return True

    def choose_preparation_target(self, task, now):
        grid = self.local_grid
        try:
            if grid is None or not fresh(grid.header.stamp, 1.5) or grid.header.stamp <= self.grid_after:
                raise ValueError("Fresh local costmap unavailable")
            # Query the latest common epoch of map and odom, then use it for
            # both the local footprint check and the target transformation.
            at = self.transforms.lookup_transform("map", "base_link", rospy.Time()).header.stamp
            if not fresh(at, .5):
                raise ValueError("Fresh chassis pose in map and odom unavailable")
            base = self.transforms.lookup_transform("odom", "base_link", at)
            to_map = self.transforms.lookup_transform("map", "odom", at)
        except (tf2_ros.TransformException, ValueError) as exc:
            task.reason = str(exc)
            if now - task.accepted > self.startup_timeout:
                self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE,
                                "Fresh local costmap and synchronized odom/map TF required")
            return False

        p = base.transform.translation
        pose_in_odom = Pose(position=Point(p.x, p.y, 0.0), orientation=base.transform.rotation)
        # The local footprint can clear the corridor end while the global
        # planner's circular clearance still rejects a stop there.
        candidate = preparation_candidate(grid, pose_in_odom, self.footprint, 2.0, stop_reserve=.25)
        if candidate is None:
            self.begin_stop(task, Result.ALIGNMENT_SPACE_INSUFFICIENT,
                            "No 2 m preparation corridor free of known map blockage")
            return False
        target_in_odom = map_pose(*candidate)
        target_in_odom.header = base.header
        task.drive_target = do_transform_pose(target_in_odom, to_map)
        return True

    def drive(self, task, now, base):
        if task.move_sent:
            state, reason = self.move_base.state()
            if state == GoalStatus.ACTIVE:
                if not task.velocity_armed:
                    with self.dispatch_lock:
                        if not task.guard_stop_reason:
                            task.velocity_armed = self.ownership.arm(
                                task.owner, self.move_base.sent_at, task.drive_target.header.stamp)
                if not task.preparation and self.last_velocity_goal == task.authority_id:
                    task.phase = Feedback.NAVIGATING
            elif state == GoalStatus.SUCCEEDED:
                if not task.preparation:
                    self.begin_settle(task, now, base)
                elif self.geo.candidate_ready():
                    self.begin_stop(task, Result.SUCCESS, reason or "Planner reached the target")
                else:
                    self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE,
                                    "Preparation movement yielded insufficient RTK observations")
            elif state is not None:
                self.begin_stop(task, Result.NO_PATH, reason or "The private navigation goal failed")
            return

        if not self.move_base.ready():
            if now - task.accepted > self.startup_timeout and not task.preparation:
                self.begin_stop(task, Result.NO_PATH, "move_base is unavailable or still canceling the old goal")
            return
        if task.config is None:
            if self.last_config is not None and not self.last_config.done:
                return
            xy, yaw = self.tolerances(task, approaching=True)
            task.config = self.last_config = self.services.submit(self.move_base.configure, xy, yaw, task.preparation)
        if not task.config.done:
            return
        if task.config.error:
            self.begin_stop(task, Result.NO_PATH, "Could not apply planner tolerances: " + str(task.config.error))
            return
        if not self.claim_motion(task, base):
            return
        if task.preparation:
            task.preparation_trace = OdomTrace(*self.return_pose())
        task.drive_target.header.stamp = rospy.Time.now()
        self.move_base.start(task.drive_target)
        task.move_sent = True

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
                task.grant = self.services.submit(self.claim, task.authority_id, True, task.control_epoch)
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

    def return_pose(self):
        if not fresh(self.lio_stamp, .5):
            raise ValueError("Fresh LIO is required for the RTK return path")
        try:
            sample = self.transforms.lookup_transform("odom", "base_link", rospy.Time())
        except tf2_ros.TransformException as exc:
            raise ValueError("Fresh odom to base_link TF is required for the RTK return path") from exc
        p, q = sample.transform.translation, sample.transform.rotation
        stamp = sample.header.stamp
        if (not fresh(stamp, .5) or not all(math.isfinite(value) for value in (p.x, p.y))
                or not abs(math.hypot(q.x, q.y, q.z, q.w) - 1.) <= .02):
            raise ValueError("Fresh odom to base_link TF is required for the RTK return path")
        return stamp, (p.x, p.y, yaw_of(q))

    def publish_return_velocity(self, goal_id, linear, angular):
        message = NavigationVelocity(goal_id=goal_id)
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "base_link"
        message.twist.linear.x, message.twist.angular.z = linear, angular
        self.velocity.publish(message)

    def drive_return(self, task, now, base):
        _, pose = self.return_pose()
        route = task.return_path
        grid = self.local_grid
        if (grid is None or grid.header.stamp <= self.grid_after or not fresh(grid.header.stamp, 1.5)
                or not fresh(self.scan_stamp, .5) or not base.velocity_valid
                or not fresh(base.velocity.header.stamp, self.stop_freshness)):
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE,
                            "The RTK return requires fresh lidar, local costmap and measured velocity")
            return
        if base.nav_goal_id == task.authority_id and base.reason.startswith("HARD_STOP"):
            self.begin_stop(task, Result.NO_PATH, base.reason)
            return
        if route.arrived(pose, approaching=True):
            self.begin_settle(task, now, base)
            return
        linear = base.velocity.twist.linear
        measured_speed = math.hypot(linear.x, linear.y)
        occupancy = grid_occupancy(grid)
        if occupancy is None or not math.isfinite(measured_speed):
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE,
                            "Valid local costmap and measured velocity are required for the RTK return")
            return
        try:
            command = route.command(pose, measured_speed, occupancy, self.return_limits, self.return_max)
        except ValueError as exc:
            self.begin_stop(task, Result.NO_PATH, str(exc))
            return
        position_error = math.dist(pose[:2], route.start[:2])
        if position_error <= route.approach_tolerance:
            stage, remaining = 0, abs(math.remainder(route.start[2] - pose[2], math.tau))
        else:
            stage, remaining = 1, route.distance
        if task.return_progress is None or (stage, remaining + .02) < task.return_progress[:2]:
            task.return_progress = stage, remaining, now
        elif now - task.return_progress[2] >= 4.:
            self.begin_stop(task, Result.NO_PATH, "No progress returning along the RTK preparation path")
            return
        if not self.claim_motion(task, base) or base.nav_goal_id != task.authority_id:
            return
        with self.dispatch_lock:
            if self.admitted_goal == task.owner and not task.guard_stop_reason:
                self.publish_return_velocity(task.authority_id, *command)

    @staticmethod
    def tolerances(task, *, approaching=False):
        if task.preparation:
            return .20, 3.15
        xy = task.goal.xy_tolerance_m or .20
        if approaching and task.goal.require_geographic_verification:
            # Leave room for the pose to settle before the stopped MAP and GNSS checks.
            xy *= .8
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

    def begin_settle(self, task, now, base):
        if not self.claim_motion(task, base) or base.nav_goal_id != task.authority_id:
            return
        with self.dispatch_lock:
            if self.admitted_goal != task.owner or task.guard_stop_reason:
                return
            self.ownership.disarm(task.owner)
            self.move_base.cancel()
            if task.motion_kind == TURN:
                task.controller.pause()
            self.publish_return_velocity(task.authority_id, 0., 0.)
            task.settling = True
            task.phase, task.reason = Feedback.STOPPING, "Verifying the measured stopped pose"
            task.stop_stamp = rospy.Time.now()
            task.stop_observed_at = None
            task.stop_deadline = now + self.stop_timeout

    def settle(self, task, now, base):
        issue = self.control_failure(base, task)
        if issue and issue[0] != Result.BASE_FAULT:
            self.begin_interruption(task, *issue)
            return
        if not issue and base.nav_goal_id != task.authority_id:
            self.begin_interruption(task, Result.HELD, "Navigation no longer owns base motion")
            return
        if not issue and base.reason.startswith("HARD_STOP"):
            code = MotionResult.BLOCKED if task.motion_kind else Result.NO_PATH
            if base.reason.startswith("HARD_STOP SENSOR_STALE"):
                code = Result.LOCALIZATION_UNAVAILABLE
            self.begin_stop(task, code, base.reason)
            return

        with self.dispatch_lock:
            if self.admitted_goal != task.owner:
                return
            self.publish_return_velocity(task.authority_id, 0., 0.)
            if issue or not self.observed_stop(task, self.base)[1]:
                task.stop_observed_at = None
            elif task.stop_observed_at is None:
                task.stop_observed_at = self.base.velocity.header.stamp

        if task.stop_observed_at is None:
            if now >= task.stop_deadline or now >= task.deadline:
                self.begin_stop(task, Result.STOP_NOT_CONFIRMED, "Measured stop unavailable during arrival")
            return
        stamp, arrived, reason = self.settled_pose(task)
        with self.dispatch_lock:
            base = self.base
            if (self.admitted_goal != task.owner or task.guard_stop_reason
                    or base is None or base.nav_goal_id != task.authority_id
                    or self.control_failure(base, task) or base.reason.startswith("HARD_STOP")
                    or not self.observed_stop(task, base)[1] or task.stop_observed_at is None):
                return
            pose_ready = stamp is not None and stamp >= task.stop_observed_at
            if pose_ready and not arrived and now < task.deadline:
                self.resume_settling_motion(task, now)
                return
        if pose_ready and arrived:
            self.begin_stop(task, Result.SUCCESS, "Target reached and measured stop confirmed")
        elif pose_ready:
            self.begin_stop(task, Result.NO_PATH, reason)
        elif now >= task.stop_deadline or now >= task.deadline:
            self.begin_stop(task, Result.LOCALIZATION_UNAVAILABLE, "Fresh pose at measured stop is unavailable")

    def settled_pose(self, task):
        if task.motion_kind:
            if task.motion_kind == DIRECT:
                self.update_direct_pose(task)
            with self.dispatch_lock:
                controller = self.motion_measurement(task)
                if controller is None:
                    return None, False, ""
                return task.motion_stamp, controller.arrived(), "Final stopped pose is outside the motion tolerance"
        if task.return_path is not None:
            try:
                stamp, pose = self.return_pose()
            except ValueError:
                return None, False, ""
            reason = self.return_tolerance_reason(task.return_path.errors(pose))
            return stamp, task.return_path.arrived(pose), reason
        pose = self.current_pose()
        if pose is None:
            return None, False, ""
        position, heading = pose_error(pose.pose.pose, task.target.pose, task.requires_yaw)
        xy, yaw = self.tolerances(task)
        return (pose.header.stamp, position <= xy and (heading is None or heading <= yaw),
                "Final stopped pose is outside the requested tolerance")

    @staticmethod
    def resume_settling_motion(task, now):
        if task.motion_kind == GO:
            task.controller.resume_after_stop()
        if not task.motion_kind and task.return_path is None:
            task.accepted = now
        task.phase = Feedback.NAVIGATING if task.motion_kind else Feedback.PLANNING
        task.reason = "Correcting the stopped pose under the same Action"
        task.settling = False
        task.stop_stamp = task.stop_observed_at = task.stop_code = None
        task.move_sent = task.velocity_armed = False
        task.return_progress = None
        task.return_error = None

    def begin_stop(self, task, code, reason):
        if task.external_stop:
            return
        if task.stop_code == code and task.phase == Feedback.STOPPING and not task.settling:
            return
        if task.return_path is not None or task.motion_kind:
            with self.dispatch_lock:
                if self.admitted_goal == task.owner:
                    self.publish_return_velocity(task.authority_id, 0., 0.)
        stopping = task.phase == Feedback.STOPPING
        was_settling, task.settling = task.settling, False
        self.release(task)
        task.stop_code, task.reason, task.phase = code, reason, Feedback.STOPPING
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
        if ((task.calibration or task.preparation or task.return_path is not None)
                and (base.nav_goal_id or base.active_velocity_source != "zero")):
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
        if task.motion_kind or task.preparation or task.return_path is not None:
            with self.dispatch_lock:
                base = self.base
                stopped = self.stop_confirmed(task, base)
                if not stopped:
                    task.stop_observed_at = None
                elif task.stop_observed_at is None:
                    task.stop_observed_at = base.velocity.header.stamp
                stopped_at = task.stop_observed_at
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
            if task.return_path is not None:
                try:
                    stamp, pose = self.return_pose()
                except ValueError:
                    pass
                else:
                    with self.dispatch_lock:
                        if self.rtk_stop_confirmed(task, stamp):
                            task.return_error = task.return_path.errors(pose)
            self.finish(task, task.stop_code, task.reason)
            return
        if task.motion_kind:
            self.confirm_motion(task, now)
            return
        if task.return_path is not None or task.preparation:
            with self.dispatch_lock:
                if self.admitted_goal != task.owner:
                    return
            try:
                stamp, pose = self.return_pose()
            except ValueError:
                stamp = rospy.Time()
            if stamp < stopped_at:
                if now >= task.stop_deadline:
                    self.finish(task, Result.LOCALIZATION_UNAVAILABLE, "No fresh stopped odom pose for RTK calibration")
                return
            if task.return_path is not None:
                self.confirm_return(task, stamp, pose)
            else:
                self.confirm_preparation(task, stamp, pose)
            return
        if task.calibration:
            self.confirm_calibration(task)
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

    def rtk_stop_confirmed(self, task, pose_stamp=None):
        # The caller holds dispatch_lock so base callbacks cannot invalidate the stop while it is used.
        base = self.base
        if self.admitted_goal != task.owner or not self.stop_confirmed(task, base):
            return False
        if task.stop_observed_at is None:
            task.stop_observed_at = base.velocity.header.stamp
        return pose_stamp is None or pose_stamp >= task.stop_observed_at

    def confirm_calibration(self, task):
        with self.dispatch_lock:
            if not self.rtk_stop_confirmed(task):
                return
            aligned = self.geo.ready and self.geo.version == task.alignment_version
            self.admitted_goal = None
        if aligned:
            self.finish(task, Result.SUCCESS, "Current RTK alignment retained at measured stop", confirmed_stop=True)
        else:
            self.finish(task, Result.LOCALIZATION_UNAVAILABLE, "No qualified alignment at measured stop",
                        confirmed_stop=True)

    def confirm_preparation(self, task, stamp, pose):
        trace = task.preparation_trace
        try:
            if trace is None:
                raise ValueError("No measured preparation path is available for return")
            trace.record(stamp, pose)
            route = AlignmentReturn(trace, self.return_min_clearance_m)
        except ValueError as exc:
            self.finish(task, Result.LOCALIZATION_UNAVAILABLE, str(exc))
            return
        # A callback may have queued a cancel or replacement before this tick.
        with self.dispatch_lock:
            if task.guard_stop_reason or not self.rtk_stop_confirmed(task, stamp):
                return
            aligned = self.geo.commit(True)
        if not aligned:
            self.finish(task, Result.LOCALIZATION_UNAVAILABLE, "No qualified alignment at measured stop")
            return
        task.alignment_version = self.geo.version
        task.preparation = False
        task.preparation_trace = None
        task.return_path = route
        task.phase, task.reason = Feedback.PREPARING, "Reversing along the RTK preparation path"
        rospy.loginfo("RTK return started: goal=%s path=%.2f m", task.goal_id, route.distance)
        self.reset_private_motion(task)

    def confirm_return(self, task, stamp, pose):
        arrived = task.return_path.arrived(pose)
        with self.dispatch_lock:
            if task.guard_stop_reason or not self.rtk_stop_confirmed(task, stamp):
                return
            task.return_error = task.return_path.errors(pose)
            reason = self.return_tolerance_reason(task.return_error)
            aligned = self.geo.ready and self.geo.version == task.alignment_version
            if not arrived:
                code = Result.NO_PATH
            elif not aligned:
                code = Result.LOCALIZATION_UNAVAILABLE
                reason = "Returned to the RTK preparation start, but the committed alignment is no longer ready or current"
            elif task.calibration:
                code, reason = Result.SUCCESS, "RTK alignment committed and return to start confirmed"
            else:
                self.refresh_alignment_maps()
                task.return_path = None
                task.return_progress = None
                task.return_error = None
                task.accepted = monotonic()
                task.phase, task.reason = Feedback.PLANNING, "Refreshing costmaps after alignment return"
                self.reset_private_motion(task)
                return
            self.admitted_goal = None
        self.finish(task, code, reason, confirmed_stop=True)

    @staticmethod
    def return_tolerance_reason(errors):
        xy, yaw = errors
        return f"Stopped outside tolerance (XY {xy:.3f} m, yaw {math.degrees(yaw):.1f} deg)"

    def refresh_alignment_maps(self):
        self.cache_refresh = self.services.submit(self.move_base.refresh_costmaps, self.geo.version)
        self.grid_after = rospy.Time.now()

    @staticmethod
    def reset_private_motion(task):
        task.drive_target = task.grant = task.config = task.control_epoch = None
        task.stop_call = task.stop_stamp = task.stop_code = None
        task.stop_observed_at = None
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

    def finish(self, task, code, reason, *, confirm_at=None, replacing_canceled=False, confirmed_stop=False):
        if task.return_path is not None and code != Result.SUCCESS:
            reason = f"RTK return (alignment version {task.alignment_version}): {reason}"
        with self.dispatch_lock:
            if code == Result.SUCCESS and task.guard_stop_reason:
                return
            base = self.base
            controller = self.motion_measurement(task) if task.motion_kind else None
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
        if task.preparation:
            self.geo.cancel_preparation()
        if task.return_path is not None:
            log = rospy.loginfo if code == Result.SUCCESS else rospy.logwarn
            log("RTK return finished: goal=%s code=%d stop_valid=%s stopped=%s"
                " alignment_version=%d stopped_error_xy_m_yaw_rad=%s reason=%s",
                task.goal_id, code, result.stop_valid, result.stopped,
                task.alignment_version, task.return_error, reason)
            self.refresh_alignment_maps()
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
        if task.return_error is not None:
            result.position_error_m, result.yaw_error_rad = task.return_error
            result.position_error_valid = result.yaw_error_valid = True
            result.error_source = "odom"
            return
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
            if task.calibration or task.return_path is not None:
                feedback.transform_version = task.alignment_version
            if task.return_path is not None:
                feedback.remaining_distance_m = task.return_path.distance
                feedback.remaining_distance_valid = True
            elif task.target is not None:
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
