#!/usr/bin/env python3
"""Send one timed (v, w) pulse through the mission Mux in guard_field.launch."""

import argparse
from math import isfinite
import sys
import time

from geometry_msgs.msg import TwistStamped
import rosgraph
import rospy
from slicer_interfaces.msg import UgvStatus


MISSION = "/ugv/cmd_vel/mission"
GRID = "/ugv/internal/move_base/local_costmap/costmap"
PERIOD = .05


def publish_for(publisher, linear, angular, duration):
    message = TwistStamped()
    message.header.frame_id = "base_link"
    message.twist.linear.x, message.twist.angular.z = linear, angular
    end = time.monotonic() + duration
    while not rospy.is_shutdown() and time.monotonic() < end:
        message.header.stamp = rospy.Time.now()
        publisher.publish(message)
        time.sleep(max(0., min(PERIOD, end - time.monotonic())))


def check_ready(publisher):
    master = rosgraph.Master(rospy.get_name())
    publishers, subscribers, _services = master.getSystemState()
    sources = dict(publishers)
    if sources.get(GRID) != ["/ugv/internal/guard_costmap"]:
        raise RuntimeError("start the standalone guard_field.launch first")
    if set(sources.get(MISSION, ())) - {rospy.get_name()}:
        raise RuntimeError("another mission velocity publisher is active")
    if "/slicer_velocity_mux" not in dict(subscribers).get(MISSION, ()):
        raise RuntimeError("the velocity Mux is unavailable")
    deadline = time.monotonic() + 2.
    while not rospy.is_shutdown() and publisher.get_num_connections() == 0:
        if time.monotonic() >= deadline:
            raise RuntimeError("mission velocity has no subscriber")
        time.sleep(PERIOD)
    status = rospy.wait_for_message("/ugv/internal/base_status", UgvStatus, timeout=2.)
    if (not status.base_online or status.estop or status.hold or status.manual_override
            or status.nav_goal_id or status.active_velocity_source != "zero"):
        raise RuntimeError(status.reason or "base is not available for a mission pulse")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("v", type=float, help="linear velocity in m/s")
    parser.add_argument("w", type=float, help="angular velocity in rad/s")
    parser.add_argument("seconds", type=float, help="pulse duration in seconds")
    args = parser.parse_args(rospy.myargv()[1:])
    if not all(isfinite(value) for value in (args.v, args.w, args.seconds)) or args.seconds <= 0:
        parser.error("v and w must be finite and duration must be positive and finite")

    rospy.init_node("slicer_guard_pulse", anonymous=True, disable_signals=True)
    publisher = rospy.Publisher(MISSION, TwistStamped, queue_size=1, tcp_nodelay=True)
    try:
        check_ready(publisher)
        try:
            publish_for(publisher, args.v, args.w, args.seconds)
        finally:
            publish_for(publisher, 0., 0., .20)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, rospy.ROSException) as error:
        print(f"Guard pulse: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
