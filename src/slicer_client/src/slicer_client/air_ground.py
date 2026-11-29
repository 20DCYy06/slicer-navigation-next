"""Translate the aircraft's typed V2 goals into public Slicer actions."""

import copy
import fcntl
from urllib.parse import urlparse
from pathlib import Path
from threading import Lock
from math import isfinite

import rospy
import rosgraph
from actionlib_msgs.msg import GoalStatus
from slicer_interfaces.msg import NavigateToPointResult, UgvStatus
from slicer_air_ground_msgs.msg import V2Command, V2Receipt, V2RoutePoint, V2State
from std_srvs.srv import Trigger, TriggerResponse

from .client import UgvClient, UgvClientError


class AirGroundBridge:
    def __init__(self, client):
        self._client = client
        self._lock = Lock()
        self._state = V2State(version=2, vehicle_id="ugv", phase="IDLE")
        self._goal = None
        self._sequence = 0
        self._closing = False
        self._state_pub = rospy.Publisher("/air_ground/v2/state", V2State, queue_size=1, latch=True)
        self._base_pub = rospy.Publisher("/air_ground/v2/ugv_status", UgvStatus, queue_size=1)
        self._command_sub = rospy.Subscriber("/air_ground/v2/command", V2Command, self.receive, queue_size=8)
        self._timer = rospy.Timer(rospy.Duration(.5), self.publish)
        self._stop = rospy.Service("~stop", Trigger, self.stop)
        rospy.on_shutdown(self.close)
        self.publish()

    def receive(self, command):
        header = getattr(command, "_connection_header", {}) or {}
        if header.get("latching", "0") != "0":
            rospy.logwarn_throttle(2., "Ignoring latched aircraft command")
            return
        now = rospy.Time.now().to_sec()
        with self._lock:
            if self._closing:
                return
            self._update_result()
            if command.version != 2 or command.seq <= self._sequence:
                return
            self._sequence = command.seq
            try:
                reason = self._dispatch(command)
                accepted = True
            except (ValueError, UgvClientError) as error:
                reason, accepted = str(error), False
            self._state.last_command = V2Receipt(
                task_id=command.task_id, seq=command.seq, op=command.op,
                sent_at=command.sent_at, received_at=now,
                processed=True, accepted=accepted, reason=reason,
            )
        self.publish()

    def _dispatch(self, command):
        if not command.task_id.strip() or not isfinite(command.sent_at):
            raise ValueError("Invalid task ID or timestamp")
        if command.op == "STOP":
            if self._goal is None or command.task_id != self._state.task_id:
                raise ValueError("No matching aircraft navigation goal")
            if not self._goal.cancel():
                raise ValueError("Navigation goal already finished")
            self._state.phase = "STOPPING"
            return "Cancellation requested"
        if command.op != "SET_TARGET":
            raise ValueError("Supported operations are SET_TARGET and STOP")
        if not command.has_target:
            raise ValueError("Missing WGS84 target")
        base = self._client.get_status()
        if (base is None or not base.base_online or base.hold or base.estop or base.manual_override):
            raise ValueError("Vehicle status unavailable or vehicle is held")
        if (self._goal is not None or base.goal_id or base.nav_goal_id
                or base.phase != UgvStatus.IDLE or base.active_velocity_source != "zero"):
            raise ValueError("Vehicle already has an active motion owner")
        self._goal = self._client.navigate_wgs84(command.target.lat, command.target.lon, verify=True)
        self._state.task_id = command.task_id
        self._state.has_target = True
        self._state.target = command.target
        self._state.active_point = V2RoutePoint(kind="TARGET", lat=command.target.lat, lon=command.target.lon)
        self._state.phase, self._state.reason = "EXECUTING", ""
        return "Navigation goal sent"

    def _update_result(self):
        if self._goal is None or not self._goal.done:
            return
        outcome, self._goal = self._goal.outcome, None
        result = outcome.result
        stopped = result is not None and result.stop_valid and result.stopped
        if stopped and outcome.state == GoalStatus.SUCCEEDED and result.code == NavigateToPointResult.SUCCESS:
            phase = "COMPLETED"
        elif stopped and result.code == NavigateToPointResult.CANCELED:
            phase = "STOPPED"
            self._state.has_target = False
        else:
            phase = "BLOCKED"
        self._state.phase = phase
        self._state.reason = (result.reason or f"Navigation code {result.code}") if result else "Terminal result unavailable"
        self._state.active_point = V2RoutePoint()

    def publish(self, _event=None):
        base = self._client.get_status()
        with self._lock:
            if self._closing:
                return
            now = rospy.Time.now()
            self._update_result()
            state = copy.deepcopy(self._state)
            state.updated_at = now.to_sec()
            if base is not None:
                position = state.vehicle_position
                age = (now - base.wgs84_stamp).to_sec()
                position.valid = base.wgs84_valid and not base.wgs84_stamp.is_zero() and 0 <= age <= 2.5
                if position.valid:
                    position.lat, position.lon = base.wgs84_latitude_deg, base.wgs84_longitude_deg
                    position.measured_at = base.wgs84_stamp.to_sec()
                self._base_pub.publish(base)
            self._state_pub.publish(state)

    def stop(self, _request):
        self.close()
        rospy.Timer(rospy.Duration(.1), lambda _event: rospy.signal_shutdown("Stopped by operator"), oneshot=True)
        return TriggerResponse(True, "Air-ground bridge stopping")

    def close(self):
        with self._lock:
            if self._closing:
                return
            self._closing = True
            self._timer.shutdown()
            if self._goal is not None:
                self._goal.cancel()


def main():
    master_uri = rosgraph.get_master_uri()
    master = rosgraph.Master("/slicer_air_ground_bridge_launcher", master_uri=master_uri)
    try:
        identity = f"{urlparse(master_uri).port}-{master.getPid()}"
    except (OSError, rosgraph.MasterException) as error:
        rospy.logerr("Air-ground bridge cannot reach %s: %s", master_uri, error)
        return 1
    folder = Path.home() / ".ros"
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / f"slicer-air-ground-{identity}.lock").open("a") as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return 2
        rospy.init_node("slicer_air_ground_bridge")
        AirGroundBridge(UgvClient(server_timeout=0.))
        rospy.spin()
    return 0
