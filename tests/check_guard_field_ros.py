#!/usr/bin/env python3
"""Exercise guard_field.launch with its mock driver on an isolated ROS Master."""

from collections import deque
import os
import subprocess
from urllib.parse import urlsplit

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
import rosnode
import rospy
from slicer_interfaces.msg import UgvStatus
from slicer_interfaces.srv import Control
from visualization_msgs.msg import MarkerArray

from check_local_ros import Plant, wait_for


GRID = "/ugv/internal/move_base/local_costmap/costmap"
MISSION = "/ugv/cmd_vel/mission"


def main():
    uri = urlsplit(os.environ.get("ROS_MASTER_URI", ""))
    if uri.hostname != "127.0.0.1" or uri.port in (11311, None):
        raise SystemExit("Use a dedicated loopback ROS Master")
    rospy.init_node("isolated_guard_field_check")
    wait_for(lambda: rospy.has_param("/slicer_base_driver/mock"))
    assert rospy.get_param("/slicer_base_driver/mock") is True
    plant = Plant()
    grid = rospy.wait_for_message(GRID, OccupancyGrid, timeout=12)
    assert grid.header.frame_id == "odom" and grid.info.width == 320
    assert "/ugv/internal/move_base" not in rosnode.get_node_names()
    assert "/ugv/internal/slicer_navigate" not in rosnode.get_node_names()

    statuses, commands = deque(maxlen=1), []
    traces, sweeps = deque(maxlen=100), deque(maxlen=100)
    subscriptions = (
        rospy.Subscriber("/ugv/internal/base_status", UgvStatus, statuses.append, queue_size=1),
        rospy.Subscriber(MISSION, TwistStamped, commands.append, queue_size=30),
        rospy.Subscriber("/ugv/internal/guard_debug", DiagnosticArray, traces.append, queue_size=10),
        rospy.Subscriber("/ugv/internal/guard_sweep", MarkerArray, sweeps.append, queue_size=10),
    )
    wait_for(lambda: statuses and statuses[-1].base_online and statuses[-1].stopped
             and all(subscription.get_num_connections() for subscription in subscriptions[2:]))
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    subprocess.run(["rosrun", "slicer_bringup", "guard_pulse.py", ".12", "0", "1"],
                   check=True, timeout=8)
    wait_for(lambda: commands and commands[-1].twist.linear.x == 0)
    requested = [command for command in commands if command.twist.linear.x != 0]
    assert len(requested) >= 10 and all(command.twist.linear.x == .12 for command in requested)
    assert all(command.header.frame_id == "base_link" for command in commands)
    assert all(before.header.stamp < after.header.stamp for before, after in zip(commands, commands[1:]))
    assert not any(command._connection_header.get("latching") == "1" for command in commands)
    assert plant.motion_count > 0, statuses[-1].reason
    wait_for(lambda: statuses[-1].stopped and statuses[-1].active_velocity_source == "zero")
    values = [dict((pair.key, pair.value) for pair in msg.status[0].values) for msg in list(traces)]
    assert any(row.get("phase") == "evaluated" and row.get("requested_v_mps") == "0.12"
               and float(row["output_v_mps"]) > 0. and row.get("output_check_motion_type") == "straight"
               and float(row["elapsed_ms"]) >= 0. for row in values)
    assert any(marker.header.frame_id == "odom" and marker.ns == "output" and marker.points
               for message in list(sweeps) for marker in message.markers)
    print("Standalone costmap, ROS mission pulse, Guard diagnostics and sweep, and measured mock stop verified")
    for subscription in subscriptions:
        subscription.unregister()


if __name__ == "__main__":
    main()
