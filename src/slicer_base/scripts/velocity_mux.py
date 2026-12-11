#!/usr/bin/env python3
"""Resident ROS command arbiter with a fail-closed costmap and odometry Guard."""

from math import isfinite
from pathlib import Path
from threading import Lock
import time

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rospy
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion
import tf2_ros
import yaml

from slicer_interfaces.msg import NavigationVelocity, UgvStatus
from slicer_interfaces.srv import Control, ControlResponse, NavigationAuthority, NavigationAuthorityResponse
from slicer_base.guard_debug import GuardDebug
from slicer_base.motion_guard import MotionGuard, MotionLimits, RecentFreeCells, body_twist_between
from slicer_base.velocity_mux import VelocityMux, ZERO


def yaw_of(quaternion):
    values = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    if not all(isfinite(value) for value in values) or not any(values):
        raise ValueError("invalid quaternion")
    return euler_from_quaternion(values)[2]


def age_valid(received, stamp, now, ros_now, limit):
    return not stamp.is_zero() and 0 <= now - received <= limit and 0 <= (ros_now - stamp).to_sec() <= limit


def is_latched(message):
    return (getattr(message, "_connection_header", {}) or {}).get("latching", "0") != "0"


class Guard:
    def __init__(self, limits, trace_previous=False):
        self.motion = MotionGuard(limits)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.lock = Lock()
        self.grid = None
        self.previous = None
        self.trace_previous = trace_previous
        self.previous_diagnostic = ('no_previous_observation', None)
        self.generation = None
        self.generation_start = None
        self.grid_freshness_s = float(rospy.get_param("~grid_freshness_s", 1.5))
        if not isfinite(self.grid_freshness_s) or self.grid_freshness_s <= 0:
            raise ValueError("grid_freshness_s must be finite and positive")
        self.lio = None
        self.clock_stamp = None
        self.grid_sub = rospy.Subscriber(rospy.get_param("~costmap_topic"), OccupancyGrid, self.costmap, queue_size=1)
        self.lio_sub = rospy.Subscriber(rospy.get_param("~lio_topic"), Odometry, self.odometry, queue_size=1)

    def sample_clock(self):
        now, stamp = time.monotonic(), rospy.Time.now()
        if self.clock_stamp is not None and stamp < self.clock_stamp:
            self.grid = self.lio = self.previous = None
            self.generation_start = now, stamp
            self.previous_diagnostic = ('clock_reset', None)
        self.clock_stamp = stamp
        return now, stamp

    def start_generation(self, token):
        if self.motion.limits.use_previous_free:
            with self.lock:
                if self.generation != token:
                    self.generation = token
                    self.generation_start = self.sample_clock()
                    self.previous = None
                    self.previous_diagnostic = ('generation_changed', None)

    def costmap(self, message):
        info = message.info
        if (is_latched(message) or message.header.stamp.is_zero() or not message.header.frame_id
                or not .001 <= info.resolution <= 1
                or not info.width or not info.height or len(message.data) != info.width * info.height):
            return
        position = info.origin.position
        try:
            origin = position.x, position.y, yaw_of(info.origin.orientation)
            if not all(isfinite(value) for value in origin):
                return
        except ValueError:
            return
        grid = dict(origin=origin, width=info.width, height=info.height, resolution=info.resolution,
                    sequence=message.header.seq, data=message.data)
        with self.lock:
            received, now = self.sample_clock()
            if (age_valid(received, message.header.stamp, received, now, self.grid_freshness_s)
                    and (self.grid is None or message.header.stamp > self.grid[1])):
                self.previous = None
                if self.motion.limits.use_previous_free and self.grid and self.generation_start:
                    old_recv, old_stamp, old_frame, old = self.grid
                    if old_recv < self.generation_start[0] or old_stamp < self.generation_start[1]:
                        self.previous_diagnostic = ('generation_changed', None)
                    elif old_frame != message.header.frame_id or any(
                            old[k] != grid[k] for k in ('origin','width','height','resolution')):
                        self.previous_diagnostic = ('map_changed', None)
                    elif (grid['sequence'] - old['sequence']) % 2**32 != 1:
                        self.previous_diagnostic = ('sequence_gap', self.grid if self.trace_previous else None)
                    else:
                        self.previous = self.grid
                        self.previous_diagnostic = ('eligible_pair', self.grid if self.trace_previous else None)
                self.grid = received, message.header.stamp, message.header.frame_id, grid

    def odometry(self, message):
        if is_latched(message) or message.header.stamp.is_zero() or not message.header.frame_id:
            return
        stamp = message.header.stamp
        pose = message.pose.pose
        try:
            xy_yaw = pose.position.x, pose.position.y, yaw_of(pose.orientation)
            if not all(isfinite(value) for value in xy_yaw):
                return
        except ValueError:
            return
        with self.lock:
            received, now = self.sample_clock()
            if not age_valid(received, stamp, received, now, .5):
                return
            observed = None
            if self.lio is not None:
                before, previous, frame, previous_pose, _ = self.lio
                dt = (stamp - previous).to_sec()
                if dt <= 0:
                    return
                if 0 < received - before <= .5 and dt <= .5 and frame == message.header.frame_id:
                    observed = body_twist_between(previous_pose, xy_yaw, dt)
                    if (not all(isfinite(value) for value in observed)
                            or abs(observed[0]) > 3 or abs(observed[1]) > 3 or abs(observed[2]) > 6):
                        observed = None
            self.lio = received, stamp, message.header.frame_id, xy_yaw, observed

    def command(self, requested, previous, dt, trace=None, retry_update=True):
        with self.lock:
            now, ros_now = self.sample_clock()
            grid_sample, lio_sample, previous_grid = self.grid, self.lio, self.previous
            diagnostic = self.previous_diagnostic
        if (lio_sample is None or lio_sample[-1] is None
                or not age_valid(*lio_sample[:2], now, ros_now, .5)):
            return self.motion.sensor_stale("Guard requires fresh advancing LIO odometry")
        if grid_sample is None or not age_valid(*grid_sample[:2], now, ros_now, self.grid_freshness_s):
            return self.motion.sensor_stale("Guard requires a fresh local costmap")
        _, grid_stamp, frame, grid = grid_sample
        try:
            transform = self.buffer.lookup_transform(frame, "base_link", rospy.Time())
            if not age_valid(now, transform.header.stamp, now, rospy.Time.now(), .5):
                return self.motion.sensor_stale("Guard requires fresh base TF")
            translation = transform.transform.translation
            pose = translation.x, translation.y, yaw_of(transform.transform.rotation)
            if not all(isfinite(value) for value in pose):
                raise ValueError("invalid TF")
        except (tf2_ros.TransformException, ValueError):
            return self.motion.sensor_stale("Guard requires base TF in the local costmap frame")
        if trace is not None:
            trace.frame, trace.grid_stamp = frame, grid_stamp
        prior_limit = min(.25, self.grid_freshness_s)
        exclusion = 'prior_expired' if previous_grid else diagnostic[0]
        def finish(result, view=None):
            if self.trace_previous and trace is not None and trace.collision_cell:
                x, y, _ = trace.collision_cell
                k = y * grid['width'] + x
                prior = previous_grid or diagnostic[1]
                trace.prior_free = dict(reason=view.reason(k) if view else exclusion,
                                        current_seq=grid['sequence'], previous_seq=None, raw_value=None,
                                        stamp_age_s=None, receipt_age_s=None)
                if prior:
                    recv, stamp, _, old = prior
                    trace.prior_free.update(previous_seq=old['sequence'], raw_value=old['data'][k],
                                            stamp_age_s=(ros_now-stamp).to_sec(), receipt_age_s=now-recv)
            return result
        if previous_grid and age_valid(*previous_grid[:2], now, ros_now, prior_limit):
            exclusion = 'prior_transform_unavailable'
            try:
                laser = self.buffer.lookup_transform(frame, 'laser_link', grid_stamp).transform.translation
                old_tf = self.buffer.lookup_transform(frame, 'base_link', previous_grid[1]).transform
                old_pose = old_tf.translation.x, old_tf.translation.y, yaw_of(old_tf.rotation)
                if all(isfinite(v) for v in (laser.x, laser.y, *old_pose)):
                    cells = RecentFreeCells(grid, previous_grid[3], (laser.x,laser.y), old_pose,
                                            self.motion.limits.footprint)
                    result = self.motion.command(requested, previous, dt, pose, lio_sample[-1],
                                                 dict(grid, data=cells), grid_stamp, trace)
                    if result[0] == ZERO or not cells.used:
                        return finish(result,cells)
                    with self.lock:
                        checked_at, checked_stamp = self.sample_clock()
                        same_observations = self.grid is grid_sample and self.previous is previous_grid
                    if same_observations and age_valid(*previous_grid[:2], checked_at, checked_stamp, prior_limit):
                        return finish(result,cells)
                    if trace is not None:
                        trace.checks.clear()
                        trace.trigger = ''
                    if not same_observations:
                        if retry_update:
                            return self.command(requested, previous, dt, trace, retry_update=False)
                        return self.motion.sensor_stale("Guard observations changed during evaluation")
                    if not age_valid(*grid_sample[:2], checked_at, checked_stamp, self.grid_freshness_s):
                        return self.motion.sensor_stale("Guard requires a fresh local costmap")
                    exclusion = 'prior_expired_during_evaluation'
            except (tf2_ros.TransformException, ValueError):
                pass  # Without both stamped transforms, use only the current raw map.
        return finish(self.motion.command(requested, previous, dt, pose, lio_sample[-1], grid, grid_stamp, trace))


class MuxNode:
    def __init__(self, config, motion):
        self.period = 1 / config["publish_hz"]
        self.timeout = config["command_timeout_s"]
        self.status_timeout = motion["stop_freshness_s"]
        self.policy = VelocityMux(self.timeout)
        marker = rospy.get_param("~estop_marker", "")
        self.estop_marker = Path(marker) if marker else None
        if rospy.get_param("~start_held", False) or (self.estop_marker is not None and self.estop_marker.exists()):
            # Apply Hold before advertising any motion or authority endpoint.
            self.policy.hold(time.monotonic(), rospy.Time.now().to_sec())
        self.limits = MotionLimits(motion)
        self.unguarded_authority = None
        self.allow_unguarded_relative = rospy.get_param("~allow_unguarded_relative", True)
        self.guard = Guard(self.limits)
        self.guard_debug = GuardDebug()
        self.lock = Lock()
        self.driver = None
        self.output = ZERO
        self.output_time = time.monotonic()
        self.command_pub = rospy.Publisher("/ugv/internal/body_velocity", TwistStamped, queue_size=1, tcp_nodelay=True)
        self.status_pub = rospy.Publisher("/ugv/internal/base_status", UgvStatus, queue_size=1)
        self.subscriptions = [
            rospy.Subscriber("/ugv/internal/driver_status", UgvStatus, self.driver_status, queue_size=1),
            rospy.Subscriber("/ugv/internal/nav_velocity", NavigationVelocity, self.command, "nav", queue_size=1),
            rospy.Subscriber("/ugv/cmd_vel/mission", TwistStamped, self.command, "mission", queue_size=1),
            rospy.Subscriber("/teleop/cmd_vel", Twist, self.command, "teleop", queue_size=1),
            rospy.Subscriber("/ugv/internal/manual_override", Bool, self.takeover, queue_size=1),
            rospy.Subscriber("/cup_nav/emergency_stop", Bool, self.emergency, queue_size=1),
        ]
        self.services = [
            rospy.Service("/ugv/control/hold", Control, self.hold),
            rospy.Service("/ugv/control/release", Control, self.release),
            rospy.Service("/ugv/internal/nav_authority", NavigationAuthority, self.authority),
            rospy.Service("/ugv/internal/relative_motion_authority", NavigationAuthority, self.authority_relative),
        ]

    def set_output(self, velocity, now, stamp):
        self.output, self.output_time = velocity, now
        message = TwistStamped()
        message.header.stamp, message.header.frame_id = stamp, "base_link"
        message.twist.linear.x, message.twist.angular.z = velocity
        self.command_pub.publish(message)

    def driver_status(self, status):
        source = (getattr(status, "_connection_header", {}) or {}).get("callerid")
        if source != "/slicer_base_driver" or is_latched(status) or status.header.stamp.is_zero():
            return
        with self.lock:
            now, stamp = time.monotonic(), rospy.Time.now()
            self.observe_clock(now, stamp)
            if self.driver is not None and status.header.stamp <= self.driver[1].header.stamp:
                return
            age = (stamp - status.header.stamp).to_sec()
            if not 0 <= age <= self.status_timeout:
                return
            self.driver = now, status
            previous = self.policy.online
            self.policy.set_online(status.base_online, now, stamp.to_sec())
            if previous and not status.base_online:
                self.set_output(ZERO, now, stamp)

    def command(self, message, source):
        if is_latched(message):
            return
        received = time.monotonic()
        if source != "teleop" and message.header.frame_id not in ("", "base_link"):
            return
        with self.lock:
            now, now_ros = time.monotonic(), rospy.Time.now()
            self.observe_clock(now, now_ros)
            twist, stamp = ((message, now_ros) if source == "teleop"
                            else (message.twist, message.header.stamp))
            old_goal = self.policy.goal_id
            self.policy.command(source, (twist.linear.x, twist.angular.z), received, now,
                                stamp.to_sec(), now_ros.to_sec(), getattr(message, "goal_id", ""))
            if old_goal and not self.policy.goal_id:
                self.set_output(ZERO, now, now_ros)

    def takeover(self, message):
        if not message.data or is_latched(message):
            return
        with self.lock:
            now, stamp = time.monotonic(), rospy.Time.now()
            previous = self.policy.epoch
            self.policy.takeover(now, stamp.to_sec())
            if self.policy.epoch != previous:
                self.set_output(ZERO, now, stamp)

    def emergency(self, message):
        if not message.data:
            return
        with self.lock:
            now, stamp = time.monotonic(), rospy.Time.now()
            newly_latched = not self.policy.estop
            self.policy.emergency(True, now, stamp.to_sec())
            self.set_output(ZERO, now, stamp)
            if newly_latched and self.estop_marker is not None:
                try:
                    self.estop_marker.touch(exist_ok=True)
                except OSError as error:
                    rospy.logerr("Cannot persist emergency stop to %s: %s", self.estop_marker, error)

    def hold(self, _request):
        with self.lock:
            now, stamp = time.monotonic(), rospy.Time.now()
            response = self.policy.hold(now, stamp.to_sec())
            if not self.policy.manual:
                self.set_output(ZERO, now, stamp)
            return ControlResponse(*response)

    def release(self, _request):
        with self.lock:
            now, stamp = time.monotonic(), rospy.Time.now()
            self.refresh_driver(now, stamp)
            accepted, reason = self.policy.release(now, stamp.to_sec())
            if accepted and self.estop_marker is not None:
                try:
                    self.estop_marker.unlink(missing_ok=True)
                except OSError as error:
                    self.policy.hold(now, stamp.to_sec())
                    rospy.logerr("Cannot clear restart Hold marker %s: %s", self.estop_marker, error)
                    return ControlResponse(False, "could not clear restart Hold marker")
            return ControlResponse(accepted, reason)

    def authority_relative(self, request):
        if request.enable and not self.allow_unguarded_relative:
            return NavigationAuthorityResponse(False, "unguarded relative motion is disabled")
        return self.authority(request, unguarded=True)

    def authority(self, request, unguarded=False):
        with self.lock:
            now, stamp = time.monotonic(), rospy.Time.now()
            self.refresh_driver(now, stamp)
            previous = self.policy.goal_id
            result = self.policy.authorize(request.goal_id, request.enable, request.control_epoch, now, stamp.to_sec())
            if result[0]:
                self.unguarded_authority = ((self.policy.epoch, self.policy.goal_id)
                                           if unguarded and request.enable else None)
                if previous and previous != self.policy.goal_id:
                    self.set_output(ZERO, now, stamp)
            return NavigationAuthorityResponse(*result)

    def observe_clock(self, now, stamp):
        if self.policy.observe_clock(now, stamp.to_sec()):
            self.driver = None
            self.set_output(ZERO, now, stamp)

    def refresh_driver(self, now, stamp):
        self.observe_clock(now, stamp)
        fresh = self.driver is not None and age_valid(
            self.driver[0], self.driver[1].header.stamp, now, stamp, self.status_timeout)
        if not fresh:
            self.policy.set_online(False, now, stamp.to_sec())
        return fresh

    def tick(self):
        with self.lock:
            now, stamp = time.monotonic(), rospy.Time.now()
            self.refresh_driver(now, stamp)
            source, requested = self.policy.select(now)
            expires = self.policy.slots[source][0] if source != "zero" else now
            epoch, goal_id = self.policy.epoch, self.policy.goal_id
            unguarded = source == "nav" and self.unguarded_authority == (epoch, goal_id)
            previous = self.output
            dt = min(self.period, max(0., now - self.output_time))
        reason = ""
        self.guard.start_generation((epoch, goal_id, source))
        trace = self.guard_debug.new_trace()
        selected_source = source
        if source == "zero" or requested == previous == ZERO or (source == "teleop" and requested == ZERO):
            output = ZERO
        elif source == "teleop" or unguarded:
            output = self.limits.output(requested, previous, dt)
        else:
            started = time.perf_counter() if trace is not None else None
            output, reason = self.guard.command(requested, previous, dt, trace)
            if trace is not None:
                trace.phase = "evaluated"
                trace.elapsed_ms = 1000. * (time.perf_counter() - started)
            if reason.startswith("HARD_STOP"):
                rospy.logwarn_throttle(1., reason)
        with self.lock:
            now, stamp = time.monotonic(), rospy.Time.now()
            fresh = self.refresh_driver(now, stamp)
            # A fresh sample from the same owner can wait one tick. Only publish
            # the output checked using the original, still-fresh command.
            latest_source = self.policy.select(now)[0]
            same_owner = (epoch, goal_id, source) == (self.policy.epoch, self.policy.goal_id, latest_source)
            if unguarded and self.unguarded_authority != (epoch, goal_id):
                same_owner = False
            if not same_owner or now >= expires:
                if trace is not None and trace.phase == "evaluated":
                    trace.phase = "discarded"
                source, output = "zero", ZERO
                if not same_owner or not reason.startswith("HARD_STOP"):
                    reason = ""
            self.set_output(output, now, stamp)
            status = UgvStatus()
            status.header.stamp = stamp
            status.base_online = self.policy.online
            status.estop = self.policy.estop
            status.manual_override = self.policy.manual
            status.hold = self.policy.held
            status.active_velocity_source = source if output != ZERO else "zero"
            status.control_epoch = self.policy.epoch
            status.nav_goal_id = self.policy.goal_id
            if self.driver is not None:
                data = self.driver[1]
                status.velocity = data.velocity
                measurement_fresh = (fresh and not data.velocity.header.stamp.is_zero()
                                     and 0 <= (stamp - data.velocity.header.stamp).to_sec() <= self.status_timeout)
                status.velocity_valid = measurement_fresh and data.velocity_valid
                status.stop_valid = measurement_fresh and data.stop_valid
                status.stopped = status.stop_valid and data.stopped
            if self.policy.estop:
                status.reason = "emergency stop is latched"
            elif not self.policy.online:
                status.reason = self.driver[1].reason if fresh else "base driver status unavailable"
            elif self.policy.manual:
                status.reason = "manual takeover held"
            elif self.policy.held:
                status.reason = "autonomous and mission motion held"
            else:
                status.reason = reason or ("awaiting a fresh command" if source == "zero" else "")
            self.status_pub.publish(status)
        if trace is not None:
            self.guard_debug.publish(stamp, trace, selected_source, requested, output, status.reason,
                                     self.limits.footprint)

    def run(self):
        try:
            while not rospy.is_shutdown():
                started = time.monotonic()
                self.tick()
                time.sleep(max(0., self.period - (time.monotonic() - started)))
        finally:
            self.set_output(ZERO, time.monotonic(), rospy.Time.now())


def main():
    rospy.init_node("slicer_velocity_mux")
    with open(rospy.get_param("~hardware_config"), encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    MuxNode(config, rospy.get_param("/ugv/motion")).run()


if __name__ == "__main__":
    main()
