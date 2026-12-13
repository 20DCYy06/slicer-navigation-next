"""Offline checks for the research owner. Run with Noetic and built project messages."""
from pathlib import Path
import sys
import unittest

from slicer_interfaces.msg import NavigateToPointGoal as Goal

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "research/mature_navigation/indoor"))
from ros1_bridge import IndoorServer, NavigationServer
from navigate_server import Task


class Arrival(unittest.TestCase):
    def test_position_approach_leaves_room_for_stopped_pose(self):
        goal = Goal(mode=Goal.LOCAL_POSE, xy_tolerance_m=.08)
        task = Task(None, 0., 120., "indoor", goal)
        # Both private goal configuration and the active ROS1 distance check use approaching=True.
        self.assertAlmostEqual(IndoorServer.tolerances(task, approaching=True)[0], .07)
        self.assertEqual(IndoorServer.tolerances(task), (.08, 3.15))
        goal.xy_tolerance_m = .01
        self.assertGreaterEqual(IndoorServer.tolerances(task, approaching=True)[0], .008)
        self.assertEqual(IndoorServer.tolerances(task)[0], .01)

    def test_pose_and_geographic_contracts_unchanged(self):
        for goal in (Goal(mode=Goal.LOCAL_POSE, has_yaw=True, xy_tolerance_m=.08),
                     Goal(mode=Goal.WGS84), Goal(mode=Goal.WGS84, require_geographic_verification=True)):
            task = Task(None, 0., 120., "indoor", goal)
            for active in (True, False):
                self.assertEqual(IndoorServer.tolerances(task, approaching=active),
                                 NavigationServer.tolerances(task, approaching=active))


if __name__ == "__main__":
    unittest.main()
