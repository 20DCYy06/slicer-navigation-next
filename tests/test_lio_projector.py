"""Stalled LIO can deliver an entire old turn after the chassis has stopped."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from nav_msgs.msg import Odometry

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_localization/scripts"))
from lio_projector import LioProjector


class ProjectionTest(unittest.TestCase):
    def test_delayed_motion_is_not_integrated_twice(self):
        p = LioProjector.__new__(LioProjector)
        p.imu_to_base, p.origin = np.eye(4), None
        p.last_stamp, p.last_planar_pose = rospy.Time(), None
        p.variances = [.0025] * 3
        p.local, p.map_reference, p.base_attitude, p.global_motion = (Mock() for _ in range(4))
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = "camera_init", "body"
        msg.pose.pose.orientation.w = 1.

        def deliver(stamp, x, now):
            msg.header.stamp = rospy.Time.from_sec(stamp)
            msg.pose.pose.position.x = x
            with patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(now)):
                p.project(msg)

        deliver(1., 10., 1.1)
        deliver(1.1, 10.05, 9.)
        deliver(1.2, 10.10, 9.03)
        deliver(9., 10.6, 9.1)
        self.assertEqual(p.local.publish.call_count, 2)
        self.assertAlmostEqual(p.local.publish.call_args.args[0].pose.pose.position.x, .6)
        p.global_motion.publish.assert_not_called()
        deliver(9.1, 10.62, 9.2)
        p.global_motion.publish.assert_called_once()
        observed = p.global_motion.publish.call_args.args[0]
        self.assertAlmostEqual(observed.twist.twist.linear.x, .2)
        self.assertAlmostEqual(observed.header.stamp.to_sec(), 9.05)
