"""Offline checks for the research owner. Run with Noetic and built project messages."""
from io import BytesIO
from pathlib import Path
from threading import Lock, RLock
import sys
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

import rospy
from nav_msgs.msg import Odometry, OccupancyGrid
from rospy.numpy_msg import numpy_msg
from slicer_interfaces.msg import NavigateToPointGoal as Goal

RESEARCH = Path(__file__).resolve().parents[1] / "research/mature_navigation"
sys.path[:0] = [str(RESEARCH/'indoor'), str(RESEARCH)]
from ros1_bridge import Bridge, IndoorServer, NavigationServer, lower_cost_point
from navigate_server import GoalOwnership, Task


class GrowingMap(unittest.TestCase):
    @unittest.skipUnless((RESEARCH/'build/libfrontiers.so').is_file(),
                         'build the explore_lite adapter to check native route ranking')
    def test_goals_outside_the_scan_window(self):
        import numpy as np
        from mission import FrontierTargets
        search = FrontierTargets()
        grid = np.zeros((200, 200), dtype=np.int8)

        def approaches(goal):
            return search.candidates(grid, .05, -5., -5., (0., 0., 0.), goal, 0., 'route')

        for axis in (0, 1):
            for sign in (-1, 1):
                goal = [0., 0.]
                goal[axis] = sign * 1000.
                first = approaches(goal)[0]
                self.assertGreater(sign * first[axis], 4.)
                self.assertLess(max(map(abs, first[:2])), 5.)
        self.assertFalse(grid.any())
        grid[:4, :] = grid[-4:, :] = grid[:, :4] = grid[:, -4:] = 100
        self.assertEqual(approaches((10., 0.)), [])


class PairedGrids(unittest.TestCase):
    @patch.object(rospy.Time, "now", return_value=rospy.Time(10))
    def test_numpy_preserves_unknown_and_distinct_local_hits(self, _):
        b = Bridge.__new__(Bridge)
        b.lock, b.last_grid_ns, b.shadow, b.send = RLock(), 0, False, Mock()
        b.costmap_pubs = {'global': Mock(), 'local': Mock()}

        def decoded(frame, cells):
            raw = OccupancyGrid()
            raw.header.stamp, raw.header.frame_id = rospy.Time(10), frame
            raw.info.resolution, raw.info.width, raw.info.height = .05, 3, 1
            raw.info.origin.orientation.w, raw.data = 1., cells
            buf = BytesIO()
            raw.serialize(buf)
            return numpy_msg(OccupancyGrid)().deserialize(buf.getvalue())
        b.on_grid(decoded('map', [-1, 0, 100]), decoded('odom', [100, 0, -1]))
        msg, = b.send.call_args.args
        for pub, payload, expected in [('global', msg, [-1, 0, 100]), ('local', msg['local'], [100, 0, -1])]:
            b.native_grid(dict(payload, stamp_ns=msg['stamp_ns'], which=pub))
            buf = BytesIO()
            b.costmap_pubs[pub].publish.call_args.args[0].serialize(buf)
            self.assertEqual(list(OccupancyGrid().deserialize(buf.getvalue()).data), expected)


class InputGap(unittest.TestCase):
    def setUp(self):
        s = self.server = IndoorServer.__new__(IndoorServer)
        b = s.move_base = Bridge.__new__(Bridge)
        t = self.task = Task(None, 0., 120., "indoor", Goal(mode=Goal.LOCAL_POSE))
        t.move_sent = t.velocity_armed = True
        s.ownership, s.admitted_goal, s.dispatch_lock = GoalOwnership(), t.owner, Lock()
        s.ownership.accept(t.owner, valid=True)
        s.ownership.arm(t.owner, rospy.Time(7), rospy.Time(6))
        s.begin_stop, s.publish_motion_velocity = Mock(), Mock()
        s.pose, s.grid = Odometry(), OccupancyGrid()
        s.pose.header.stamp = s.lio_stamp = s.grid.header.stamp = rospy.Time(10)
        s.scan_stamp = rospy.Time.from_sec(9.4)
        b.lock, b.record, b.active, b.sent_at = RLock(), Mock(), 1, rospy.Time(7)
        b.last_state_ns = b.last_grid_ns = 10_000_000_000

    @patch.object(rospy.Time, "now", return_value=rospy.Time(10))
    def test_gap_stops_then_rejects_queued_velocities(self, _):
        s, t = self.server, self.task
        self.assertIsNone(s.navigation_pose(t, 0.))
        s.begin_stop.assert_not_called()
        s.publish_motion_velocity.assert_called_once_with(t.authority_id, 0., 0.)
        self.assertFalse(t.velocity_armed)
        self.assertIsNone(s.ownership.route(rospy.Time(10), str, rospy.Time(6)))
        s.scan_stamp = rospy.Time(10)
        self.assertIs(s.navigation_pose(t, .1), s.pose)
        self.assertTrue(s.ownership.arm(t.owner, s.move_base.sent_at, rospy.Time(6)))
        self.assertIsNone(s.ownership.route(rospy.Time(10), str, rospy.Time(6)))
        self.assertEqual(s.ownership.route(rospy.Time(10, 1), str, rospy.Time(6)), str(t.owner))

    @patch.object(rospy.Time, "now", return_value=rospy.Time(10))
    def test_private_state_expiry_and_geographic_goals_still_stop(self, _):
        s, t = self.server, self.task
        s.move_base.last_state_ns = 8_999_999_999
        self.assertIsNone(s.navigation_pose(t, 0.))
        s.begin_stop.assert_called_once()
        s.begin_stop.reset_mock()
        s.move_base.last_state_ns = 10_000_000_000
        t.goal.mode = Goal.WGS84
        self.assertIsNone(s.navigation_pose(t, .1))
        s.begin_stop.assert_called_once()


class Arrival(unittest.TestCase):
    def test_a_larger_search_area_keeps_the_nominal_approach(self):
        goal = Goal(mode=Goal.LOCAL_POSE, xy_tolerance_m=.20)
        task = Task(None, 0., 120., "regional", goal)
        self.assertAlmostEqual(IndoorServer.tolerances(task, approaching=True)[0], .07)
        # A 16 cm click in a clear room should still cause an approach.
        self.assertEqual(IndoorServer.tolerances(task)[0], .08)
        task.planning_target = goal.local_target
        self.assertAlmostEqual(IndoorServer.tolerances(task, approaching=True)[0], .07)
        self.assertEqual(IndoorServer.tolerances(task)[0], .20)

    def test_propose_only_strictly_better_known_cells_inside_the_budget(self):
        info = SimpleNamespace(width=7, height=1, resolution=.05,
                               origin=SimpleNamespace(position=SimpleNamespace(x=0., y=0.)))
        grid = SimpleNamespace(info=info, data=[0, -1, 99, 100, 60, 40, 0])
        target = SimpleNamespace(x=.175, y=.025)
        self.assertAlmostEqual(lower_cost_point(grid, target, .12)[0], .275)
        self.assertIsNone(lower_cost_point(grid, target, .04))
        target.x = .17
        self.assertAlmostEqual(lower_cost_point(grid, target, .12)[0], .27)
        grid.data[3] = 35
        self.assertIsNone(lower_cost_point(grid, target, .12))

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
