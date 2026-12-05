#!/usr/bin/env python3
"""Run the stock ROS local costmap with the shared Slicer field configuration."""

import os
import sys

import rosgraph
from rosgraph.names import get_ros_namespace, load_mappings, ns_join
from roslib.packages import find_node


def main():
    prefix = ns_join(get_ros_namespace(), load_mappings(sys.argv).get("__name", "guard_costmap"))
    master = rosgraph.Master(prefix)
    local = master.getParam(prefix + "/costmaps/local_costmap")
    local["footprint"] = master.getParam("/ugv/motion/footprint")
    master.deleteParam(prefix + "/costmaps")
    master.setParam(prefix + "/costmap", local)
    executable = find_node("costmap_2d", "costmap_2d_node")[0]
    os.execv(executable, [executable, *sys.argv[1:]])


if __name__ == "__main__":
    main()
