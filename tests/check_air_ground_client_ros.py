#!/usr/bin/env python3
"""Exercise the installed SDK and typed V2 bridge against the isolated ROS mock."""
from threading import Condition
import time

from actionlib_msgs.msg import GoalStatus
import rospy
from slicer_air_ground_msgs.msg import V2Command, V2Point, V2State
from slicer_client import UgvClient
from slicer_interfaces.msg import NavigateToPointResult, UgvStatus


def wait_for(check, timeout=8.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = check()
        if result:
            return result
        time.sleep(.03)
    raise AssertionError(f"Timed out: {check}")


def main():
    rospy.init_node("air_ground_client_test", anonymous=True)
    client = UgvClient(result_timeout=12.)
    wait_for(client.get_status)
    result = client.navigate_map(1., .5, wait=True)
    assert result.state == GoalStatus.SUCCEEDED
    assert result.result.code == NavigateToPointResult.SUCCESS and result.result.stopped
    wait_for(lambda: (client.get_status() and client.get_status().active_velocity_source == "zero"))
    assert client.pick(wait=True).result.success
    assert client.release(wait=True).result.success
    call = client.navigate_map(5., 0.)
    wait_for(lambda: client.get_status() and client.get_status().goal_id)
    assert client.cancel_current()
    assert call.wait(6.).result.code == NavigateToPointResult.CANCELED

    states = []
    condition = Condition()
    def save(state):
        with condition:
            states[:] = [state]
    rospy.Subscriber("/air_ground/v2/state", V2State, save, queue_size=1)
    publisher = rospy.Publisher("/air_ground/v2/command", V2Command, queue_size=1)
    wait_for(lambda: publisher.get_num_connections() > 0)
    mirrored = rospy.wait_for_message("/air_ground/v2/ugv_status", UgvStatus, timeout=4.)
    assert mirrored.base_online
    def state_where(predicate):
        with condition:
            return states[0] if states and predicate(states[0]) else None
    def command(seq, op, task):
        publisher.publish(V2Command(version=2, seq=seq, sent_at=rospy.Time.now().to_sec(),
                                    task_id=task, op=op, has_target=op == "SET_TARGET",
                                    target=V2Point(lat=31.9, lon=118.8)))
    wait_for(lambda: client.get_status() and not client.get_status().goal_id)
    command(1, "SET_TARGET", "flight-final")
    state = wait_for(lambda: state_where(lambda s: s.task_id == "flight-final" and s.phase == "COMPLETED"))
    assert state.last_command.processed and state.last_command.accepted

    command(2, "SET_TARGET", "flight-stop")
    wait_for(lambda: state_where(lambda s: s.task_id == "flight-stop" and s.phase == "EXECUTING"))
    command(3, "STOP", "flight-stop")
    stopped = wait_for(lambda: state_where(lambda s: s.task_id == "flight-stop" and s.phase == "STOPPED"))
    assert stopped.last_command.accepted and stopped.last_command.seq == 3
    command(4, "INSERT_MVP", "flight-stop")
    rejected = wait_for(lambda: state_where(lambda s: s.last_command.seq == 4))
    assert rejected.last_command.processed and not rejected.last_command.accepted
    print("SDK status/map/pick/release/cancel, V2 WGS84/STOP/receipt/status passed")


if __name__ == "__main__":
    main()
