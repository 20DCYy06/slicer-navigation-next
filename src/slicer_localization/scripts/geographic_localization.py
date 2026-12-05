#!/usr/bin/env python3
"""Run geographic localization independently of navigation Actions."""

import rospy

from slicer_localization.geographic_node import RosGeographicSession


if __name__ == "__main__":
    rospy.init_node("slicer_geographic_localization")
    session = RosGeographicSession()
    rospy.spin()
