#!/usr/bin/env python3
"""Send one Slicer motion or calibration action from the selected ROS install."""

import argparse
import json
import math
import time

from actionlib_msgs.msg import GoalStatus
import rosgraph
import rospy
from slicer_client import UgvClient, UgvClientError


def finite(text):
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError("expected a finite number")
    return value


def connect_goal_recorders(channel):
    """Give existing rosbag subscribers time to connect to this one-shot publisher."""
    publisher = channel.action_client.pub_goal
    try:
        _, subscribers, _ = rosgraph.Master(rospy.get_name()).getSystemState()
    except (OSError, rosgraph.MasterException):
        return
    recorders = [
        node for topic, nodes in subscribers if topic == publisher.resolved_name
        for node in nodes if node.rsplit("/", 1)[-1].startswith("record_")
    ]
    deadline = time.monotonic() + 1.
    # Noetic actionlib checks the server transport with the same topic implementation.
    while recorders and not rospy.is_shutdown():
        if all(publisher.impl.has_connection(node) for node in recorders):
            return
        if time.monotonic() >= deadline:
            rospy.logwarn("Recording subscriber has not connected to %s", publisher.resolved_name)
            return
        time.sleep(.025)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=finite, default=0., help="execution seconds; zero uses the server default")
    modes = parser.add_subparsers(dest="mode", required=True)
    go = modes.add_parser("go", help="relative distance in metres and positive speed limit in m/s")
    go.add_argument("distance_m", type=finite)
    go.add_argument("max_speed_mps", type=finite)
    turn = modes.add_parser("turn", help="relative angle in degrees, clockwise positive")
    turn.add_argument("angle_deg", type=finite)
    direct = modes.add_parser("direct", help="absolute x and y in map, in metres")
    direct.add_argument("x_m", type=finite)
    direct.add_argument("y_m", type=finite)
    modes.add_parser("calibrate", help="prepare RTK alignment and return when a new alignment is needed")
    args = parser.parse_args(rospy.myargv()[1:])
    if args.timeout < 0.:
        parser.error("--timeout must be non-negative")
    if args.mode == "go" and args.max_speed_mps <= 0.:
        parser.error("max_speed_mps must be positive")

    rospy.init_node("slicer_bt_motion_example", anonymous=True, disable_signals=True)
    client = UgvClient(server_timeout=5.)
    channels = {"go": client.base_go_channel, "turn": client.base_turn_channel,
                "direct": client.direct_navigation, "calibrate": client.calibration}
    connect_goal_recorders(channels[args.mode])

    def feedback(status):
        rospy.loginfo_throttle(.5, "feedback\n%s", status)

    options = {"timeout": args.timeout, "feedback_cb": feedback}
    canceled = False
    try:
        if args.mode == "go":
            call = client.base_go(args.distance_m, args.max_speed_mps, **options)
        elif args.mode == "turn":
            call = client.base_turn(args.angle_deg, **options)
        elif args.mode == "direct":
            call = client.navigate_direct(args.x_m, args.y_m, **options)
        else:
            call = client.calibrate_rtk(**options)

        try:
            result_deadline = time.monotonic() + (args.timeout or 120.) + 10.
            while not call.done and not rospy.is_shutdown() and time.monotonic() < result_deadline:
                time.sleep(.05)
        except KeyboardInterrupt:
            canceled = True
        if not call.done:
            call.cancel()
            outcome = call.wait(5.)
        else:
            outcome = call.outcome
    except UgvClientError as error:
        rospy.logerr("%s. Check fresh /ugv/status before continuing.", error)
        return 1

    result = outcome.result
    if result is None:
        rospy.logerr("Missing action result. Check fresh /ugv/status before continuing.")
        return 1
    details = {}
    for field in ("traveled_m", "error_m", "turned_deg", "error_deg", "position_error_m"):
        if hasattr(result, field):
            value = getattr(result, field)
            valid = getattr(result, "position_error_valid", True) if field == "position_error_m" else True
            details[field] = value if valid and math.isfinite(value) else None
    print(json.dumps({"action_status": outcome.state, "code": result.code, "reason": result.reason,
                      "stop_valid": result.stop_valid, "stopped": result.stopped, **details}, ensure_ascii=False))
    if result.stop_valid and result.stopped:
        if outcome.state == GoalStatus.SUCCEEDED and result.code == result.SUCCESS:
            return 0
        if canceled and outcome.state == GoalStatus.PREEMPTED and result.code == result.CANCELED:
            return 130
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
