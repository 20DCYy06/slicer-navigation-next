#!/usr/bin/env python3
"""Populate planner startup parameters from the single motion configuration."""
import math
import os
import sys

import rosgraph
from rosgraph.names import get_ros_namespace, load_mappings, ns_join
from roslib.packages import find_node

from slicer_navigation.move_base_adapter import planner_speed


def shared_limits(master):
    limits = master.getParam("/ugv/motion")
    names = {
        "max_vel_theta": "max_angular_rps",
        "acc_lim_x": "linear_acceleration_mps2",
        "acc_lim_theta": "angular_acceleration_rps2",
    }
    params = {key: float(limits[value]) for key, value in names.items()}
    for key, value in params.items():
        if not math.isfinite(value) or value <= 0:
            raise ValueError("invalid shared motion limit {}: {}".format(names[key], value))

    params["max_vel_x"] = planner_speed(limits)
    footprint = limits["footprint"]
    if (len(footprint) < 3 or any(len(point) != 2 for point in footprint)
            or not all(math.isfinite(value) for point in footprint for value in point)):
        raise ValueError("invalid shared motion footprint")
    return params, footprint


def main():
    prefix = ns_join(get_ros_namespace(), load_mappings(sys.argv).get("__name", "move_base"))
    master = rosgraph.Master(prefix)
    planner, footprint = shared_limits(master)
    planner_prefix = prefix + "/TebLocalPlannerROS/"
    limits = {
        **{planner_prefix + key: value for key, value in planner.items()},
        planner_prefix + "footprint_model/vertices": footprint,
        prefix + "/local_costmap/footprint": footprint,
        prefix + "/global_costmap/footprint": footprint,
    }
    for param, value in limits.items():
        if master.hasParam(param) and master.getParam(param) != value:
            raise ValueError("{} conflicts with /ugv/motion; expected {}".format(param, value))
        master.setParam(param, value)
    executable = find_node("move_base", "move_base")[0]
    os.execv(executable, [executable, *sys.argv[1:]])


if __name__ == "__main__":
    main()
