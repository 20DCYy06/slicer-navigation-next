#!/usr/bin/env python3
"""Check software e-stop recovery using only a mock C30D on an isolated Master."""

from contextlib import contextmanager
from pathlib import Path
from signal import SIGINT
from subprocess import Popen
from tempfile import TemporaryDirectory
import time
from urllib.parse import urlparse

import rosgraph
import rospkg
import rospy
from std_msgs.msg import Bool
import yaml

from slicer_interfaces.msg import UgvStatus
from slicer_interfaces.srv import Control, NavigationAuthority


@contextmanager
def mock_base(marker):
    with Popen(["roslaunch", "slicer_base", "base.launch", "driver_mock:=true",
                "gamepad_enabled:=false", f"estop_marker:={marker}"]) as launch:
        try:
            rospy.wait_for_service("/ugv/control/release", timeout=10)
            yield
        finally:
            if launch.poll() is None:
                launch.send_signal(SIGINT)
                launch.wait(timeout=12)


def read_status(check):
    deadline = time.monotonic() + 6
    while time.monotonic() < deadline:
        status = rospy.wait_for_message("/ugv/internal/base_status", UgvStatus, timeout=3)
        if check(status):
            return status
    raise AssertionError(f"Unexpected base status: {status}")


def main():
    master = urlparse(rosgraph.get_master_uri())
    assert master.hostname == "127.0.0.1" and master.port != 11311, "Use an isolated local ROS Master"
    state = rosgraph.Master("/estop_restart_test").getSystemState()
    nodes = {node for entries in state for _name, publishers in entries for node in publishers}
    assert nodes <= {"/rosout"}, "Use an empty ROS Master"
    rospy.init_node("estop_restart_test")
    config = Path(rospkg.RosPack().get_path("slicer_bringup")) / "config/motion_c30d_v110_field.yaml"
    rospy.set_param("/ugv/motion", yaml.safe_load(config.read_text()))
    release = rospy.ServiceProxy("/ugv/control/release", Control)
    authority = rospy.ServiceProxy("/ugv/internal/nav_authority", NavigationAuthority)

    with TemporaryDirectory() as state_dir:
        marker = Path(state_dir) / "estop"
        with mock_base(marker):
            before = read_status(lambda status: status.base_online)
            assert not before.estop and not before.hold
            assert authority("old-goal", True, before.control_epoch).accepted
            trigger = rospy.Publisher("/cup_nav/emergency_stop", Bool, queue_size=1, latch=True)
            try:
                trigger.publish(Bool(data=True))
                read_status(lambda status: status.estop)
                assert not release().accepted, "Release must reject an active e-stop"
                assert marker.exists()
            finally:
                trigger.unregister()

        with mock_base(marker):
            restarted = read_status(lambda status: status.base_online)
            assert not restarted.estop, "A previous software e-stop must not survive restart"
            assert restarted.hold, "Restart after e-stop must preserve parking Hold"
            assert restarted.active_velocity_source == "zero" and not restarted.nav_goal_id
            assert not authority("old-goal", True, before.control_epoch).accepted
            assert not authority("new-goal", True, restarted.control_epoch).accepted
            assert release().accepted
            released = read_status(lambda status: not status.hold)
            assert released.active_velocity_source == "zero" and not released.nav_goal_id
            assert not marker.exists(), "Explicit Release must clear the restart Hold marker"

        with mock_base(marker):
            normal = read_status(lambda status: status.base_online)
            assert not normal.estop and not normal.hold


if __name__ == "__main__":
    main()
