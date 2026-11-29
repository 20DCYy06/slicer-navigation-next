"""Bounded, per-goal access to the public Slicer ROS interfaces."""

from dataclasses import dataclass
from math import cos, isfinite, sin
from threading import Event, Lock
import time

import actionlib
from actionlib.action_client import CommState
import rospy
from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointGoal, UgvStatus

try:
    from slicer_visual_grasp.msg import GraspAction, GraspGoal
except ImportError:
    GraspAction = GraspGoal = None


class UgvClientError(RuntimeError):
    """A requested action could not be sent or its terminal state is unknown."""


@dataclass(frozen=True)
class Outcome:
    state: int
    result: object


class GoalCall:
    def __init__(self):
        self.started = time.monotonic()
        self._terminal = Event()
        self._lock = Lock()
        self._handle = None
        self.outcome = None

    @property
    def done(self):
        return self._terminal.is_set()

    def cancel(self):
        if self.done or self._handle is None:
            return False
        self._handle.cancel()
        return True

    def wait(self, timeout):
        if not self._terminal.wait(timeout):
            raise UgvClientError("Action terminal result not received before deadline")
        return self.outcome

    def _transition(self, handle, callback):
        if handle.get_comm_state() != CommState.DONE:
            return
        with self._lock:
            if self.done:
                return
            self.outcome = Outcome(handle.get_goal_status(), handle.get_result())
            self._terminal.set()
        if callback is not None:
            callback(self.outcome.state, self.outcome.result)


class ActionChannel:
    def __init__(self, name, action, server_timeout):
        self.name = name
        self.action_client = actionlib.ActionClient(name, action)
        self._lock = Lock()
        self._current = None
        self._server_timeout = server_timeout

    def ready(self):
        client = self.action_client
        status = client.last_status_msg
        if status is None or status.header.stamp.is_zero():
            return False
        age = (rospy.Time.now() - status.header.stamp).to_sec()
        return 0 <= age <= 1.5 and all(link.get_num_connections() for link in (
            client.pub_goal, client.pub_cancel, client.result_sub, client.feedback_sub,
        ))

    def send_goal(self, goal, done_cb=None, feedback_cb=None):
        deadline = time.monotonic() + self._server_timeout
        while not self.ready():
            if rospy.is_shutdown() or time.monotonic() >= deadline:
                raise UgvClientError(f"{self.name} Action Server unavailable")
            time.sleep(.025)
        with self._lock:
            call = GoalCall()
            try:
                call._handle = self.action_client.send_goal(
                    goal, lambda handle: call._transition(handle, done_cb),
                    (lambda _handle, feedback: feedback_cb(feedback)) if feedback_cb else None,
                )
            except (OSError, rospy.ROSException) as error:
                raise UgvClientError(f"{self.name}: {error}") from error
            self._current = call
            return call

    def current(self):
        with self._lock:
            return self._current

    def cancel_goal(self):
        call = self.current()
        return call is not None and call.cancel()


def _finite(*values):
    if not all(isfinite(value) for value in values):
        raise ValueError("Coordinates and angles must be finite")


class UgvClient:
    def __init__(self, server_timeout=3., result_timeout=125., status_timeout=.5, status_cb=None):
        self._result_timeout = result_timeout
        self._status_timeout = status_timeout
        self._status_lock = Lock()
        self._status = None
        self.navigation = ActionChannel("/ugv/navigate", NavigateToPointAction, server_timeout)
        self.calibration = ActionChannel("/ugv/calibrate_rtk", NavigateToPointAction, server_timeout)
        self.grasp = ActionChannel("/ugv/grasp", GraspAction, server_timeout) if GraspAction else None
        self._subscription = rospy.Subscriber(
            "/ugv/status", UgvStatus, self._cache_status, callback_args=status_cb, queue_size=1,
        )

    def _cache_status(self, status, status_cb=None):
        with self._status_lock:
            self._status = status, time.monotonic()
        if status_cb is not None:
            status_cb(status)

    def get_status(self):
        with self._status_lock:
            cached = self._status
        if cached is None:
            return None
        status, received_at = cached
        age = (rospy.Time.now() - status.header.stamp).to_sec()
        limit = self._status_timeout
        if status.header.stamp.is_zero() or not 0 <= age <= limit or time.monotonic() - received_at > limit:
            return None
        return status

    def _send(self, channel, goal, wait, done_cb=None, feedback_cb=None):
        if channel is None:
            raise UgvClientError("Load the compatible slicer_visual_grasp overlay")
        call = channel.send_goal(goal, done_cb=done_cb, feedback_cb=feedback_cb)
        if not wait:
            return call
        try:
            return call.wait(self._result_timeout)
        except (KeyboardInterrupt, UgvClientError):
            call.cancel()
            raise

    def navigate_goal(self, goal, wait=False, **callbacks):
        """Send a fully specified existing NavigateToPointGoal."""
        return self._send(self.navigation, goal, wait, **callbacks)

    def navigate_map(self, x, y, yaw=None, wait=False, *, timeout=None, **callbacks):
        _finite(x, y, *(() if yaw is None else (yaw,)))
        goal = NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE)
        goal.local_target.header.frame_id = "map"
        pose = goal.local_target.pose
        pose.position.x, pose.position.y = x, y
        goal.has_yaw = yaw is not None
        heading = 0. if yaw is None else yaw
        pose.orientation.z, pose.orientation.w = sin(heading / 2), cos(heading / 2)
        if timeout is not None:
            goal.timeout = rospy.Duration.from_sec(timeout)
        return self.navigate_goal(goal, wait, **callbacks)

    def navigate_wgs84(self, lat, lon, wait=False, *, verify=False, **callbacks):
        _finite(lat, lon)
        if not -90 <= lat <= 90 or not -180 <= lon <= 180:
            raise ValueError("Invalid WGS84 latitude or longitude")
        goal = NavigateToPointGoal(mode=NavigateToPointGoal.WGS84, latitude_deg=lat, longitude_deg=lon,
                                   require_geographic_verification=verify)
        return self.navigate_goal(goal, wait, **callbacks)

    def calibrate_rtk(self, wait=False, *, goal=None, **callbacks):
        return self._send(self.calibration, goal if goal is not None else NavigateToPointGoal(),
                          wait, **callbacks)

    def pick(self, wait=False, **callbacks):
        return self._send(self.grasp, GraspGoal(command=GraspGoal.PICK) if GraspGoal else None, wait, **callbacks)

    def release(self, wait=False, **callbacks):
        return self._send(self.grasp, GraspGoal(command=GraspGoal.RELEASE) if GraspGoal else None, wait, **callbacks)

    def cancel_current(self):
        channels = (self.navigation, self.calibration, self.grasp)
        calls = [channel.current() for channel in channels if channel is not None]
        pending = [call for call in calls if call is not None and not call.done]
        return bool(pending) and max(pending, key=lambda call: call.started).cancel()
