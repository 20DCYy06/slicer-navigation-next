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
from slicer_interfaces.msg import NavigateToPointGoal as Goal, NavigateToPointResult as Result

RESEARCH = Path(__file__).resolve().parents[1] / "research/mature_navigation"
sys.path[:0] = [str(RESEARCH/'indoor'), str(RESEARCH)]
from ros1_bridge import Bridge, IndoorServer, NavigationServer, lower_cost_point
from navigate_server import GoalOwnership, Task


class GrowingMap(unittest.TestCase):
    def test_only_walls_enclosing_a_component_rule_out_unseen_detours(self):
        import numpy as np
        from mission import separated
        grid = np.full((80, 80), -1, dtype=np.int8)
        grid[:, 32:35] = 100
        self.assertFalse(separated(grid, (16, 40), (60, 40), 2.1))
        grid[10:70, 5] = grid[10:70, 30] = 100
        grid[10, 5:31] = grid[69, 5:31] = 100
        self.assertTrue(separated(grid, (16, 40), (100, -1), 2.1))
        grid[10, 10:23] = -1
        self.assertFalse(separated(grid, (16, 40), (100, -1), 2.1))

    def test_approach_ranking_copies_only_current_hits_at_translated_cells(self):
        import numpy as np
        from mission import planning_cells
        global_map = OccupancyGrid()
        global_map.info.width, global_map.info.height = 8, 6
        global_map.info.resolution = .05
        global_map.info.origin.position.x = -1.
        global_map.data = np.full(48, -1, dtype=np.int8)
        window = OccupancyGrid()
        window.info.width, window.info.height = 2, 2
        window.info.resolution = .05
        window.info.origin.position.x = -.75
        window.info.origin.position.y = .1
        window.data = np.array([50, 0, 100, -1], dtype=np.int8)
        rank = planning_cells(global_map, window)
        self.assertEqual(np.argwhere(rank != -1).tolist(), [[3, 5]])
        self.assertEqual(rank[3, 5], 100)
        self.assertTrue((global_map.data == -1).all())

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


class PositionTask(unittest.TestCase):
    def setUp(self):
        self.server = s = IndoorServer.__new__(IndoorServer)
        self.task = t = Task(None, 0., 120., 'approaches', Goal(mode=Goal.LOCAL_POSE))
        t.target = t.goal.local_target
        t.target.pose.position.x = 12.
        t.move_sent = True
        s.route_for, s.refusal = t, rospy.Time(10)
        s.move_base = Mock(native_result={'no_progress': True}, last_candidate=(.12, 0.))

    def test_stalled_turn_can_propose_one_observed_approach(self):
        import math
        import numpy as np
        import yaml
        from slicer_base.motion_guard import MotionLimits
        s = self.server
        s.lookahead = .5
        s.move_base.limits = MotionLimits(yaml.safe_load((RESEARCH/'indoor/motion.yaml').read_text()))
        m = OccupancyGrid()
        m.info.origin.position.x = m.info.origin.position.y = -1.
        m.info.height = m.info.width = 40
        m.info.resolution = .05
        m.data = np.zeros(1600, dtype='i1')
        # Frozen synthetic stop. The rejected turn would sweep across the
        # left boundary. A straight approach uses a different part of the grid.
        p = (.14039041306481834, -.02022560076203991, -.2853535870619863)
        turn = (.052, -.133)
        side = 22*40 + 23
        m.data[side] = -1
        before = m.data.copy()
        kind, point = s.reassess(m, p, turn, True)
        self.assertEqual(kind, 'observe')
        self.assertAlmostEqual(point[0], p[0] + s.lookahead*math.cos(p[2]))
        self.assertAlmostEqual(point[1], p[1] + s.lookahead*math.sin(p[2]))
        np.testing.assert_array_equal(m.data, before)
        self.assertEqual(s.reassess(m, p, turn, False), ('blocked', None))
        for value in (-1, 50, 100):
            # Include the outside edge of the 36 cm strip, away from its center.
            m.data[20*40 + 30] = value
            self.assertEqual(s.reassess(m, p, turn, True), ('blocked', None))
        m.data[20*40 + 30] = 0
        m.data[side] = 100
        self.assertEqual(s.reassess(m, p, turn, True), ('blocked', None))
        m.data[side] = 0
        self.assertIsNone(s.reassess(m, p, turn, True))
        s.move_base.start.assert_not_called()
        s.move_base.command.assert_not_called()

    @patch.object(rospy.Time, 'now', return_value=rospy.Time(10))
    def test_observation_approach_is_not_immediately_undone_by_the_same_route(self, _):
        s, t = self.server, self.task
        s.lookahead = .5
        s.ranking = (OccupancyGrid(), OccupancyGrid())
        s.ranking[0].header.stamp = rospy.Time(10)
        s.query_stamp = rospy.Time(9)
        s.pending, s.select = None, Mock()
        t.start_plan = SimpleNamespace(value=('observe', (.5, 0., 0.)))
        t.planning_target = type(t.target)()
        t.planning_target.pose.position.x = .5
        s.move_base.origin_pose = (.02, 0., 0.)
        s.watch_tracking(t)
        s.select.assert_not_called()
        s.move_base.origin_pose = (.28, 0., 0.)
        s.watch_tracking(t)
        s.select.assert_called_once()
        self.assertEqual(s.select.call_args.args[-1], (.5, 0.))
        self.assertEqual(t.target.pose.position.x, 12.)

    @patch.object(rospy.Time, 'now', return_value=rospy.Time(10))
    @patch.object(NavigationServer, 'retry_navigation', return_value=True)
    def test_progress_retry_needs_a_recent_refusal_and_the_standard_stop_checks(self, retry, _):
        s, t = self.server, self.task
        s.refusal = rospy.Time(8)
        self.assertFalse(s.retry_navigation(t, Result.NO_PATH, 'Nav2 105', None))
        retry.assert_not_called()
        s.refusal = rospy.Time(10)
        retry.return_value = False
        self.assertFalse(s.retry_navigation(t, Result.NO_PATH, 'Nav2 105', None))
        retry.return_value = True
        self.assertTrue(s.retry_navigation(t, Result.NO_PATH, 'Nav2 105', None))
        self.assertEqual(s.probe, (.12, 0.))
        s.move_base.start.assert_not_called()
        s.move_base.command.assert_not_called()

    def test_reaching_a_private_goal_does_not_replace_the_original_target(self):
        from navigate_server import map_pose
        s, t = self.server, self.task
        s.frontiers = Mock()
        t.start_plan = Mock()
        t.planning_target = map_pose(2., 0., 0.)
        s.resume_settling_motion(t, 12.)
        self.assertIsNone(t.planning_target)
        self.assertFalse(t.move_sent)
        self.assertEqual(t.target.pose.position.x, 12.)
        s.frontiers.exclude.assert_called_once()


class StoppedGoal(unittest.TestCase):
    @patch.object(rospy.Time, "now", return_value=rospy.Time(10))
    def test_transient_stop_verifies_arrival_without_restart(self, _):
        from slicer_interfaces.msg import UgvStatus
        s = IndoorServer.__new__(IndoorServer)
        goal = Goal(mode=Goal.LOCAL_POSE, xy_tolerance_m=.08)
        t = Task(None, 0., 120., 'stopping', goal, target=goal.local_target)
        s.dispatch_lock, s.admitted_goal = Lock(), t.owner
        s.move_base, s.finish = Mock(), Mock()
        s.move_base.limits.footprint = [(-.175, -.18), (.105, -.18), (.105, .18), (-.175, .18)]
        t.stop_stamp, t.stop_deadline = rospy.Time(9), 12.
        t.stop_call = SimpleNamespace(done=True, error=None, value=SimpleNamespace(accepted=True))
        b = s.base = UgvStatus(base_online=True, velocity_valid=True, stop_valid=True,
                               stopped=True, active_velocity_source="zero")
        s.stop_freshness = .5
        s.pose = Odometry()
        s.pose.pose.pose.orientation.w = 1.
        b.header.stamp = b.velocity.header.stamp = s.pose.header.stamp = rospy.Time(10)
        m = OccupancyGrid()
        m.info.origin.position.x = m.info.origin.position.y = -1.
        m.info.height = m.info.width = 40
        m.info.resolution = .05
        m.data = [0]*1600
        s.ranking = (m, m)
        missing = "HARD_STOP d_free=0.000 m cap=0.000 m/s (CLOSE_OBSTACLE observed braking sweep: unknown)"
        for reason, x, cell, held, expect in [
                (missing, .0689, 0, False, True), ("HARD_STOP SENSOR_STALE", .06, 0, False, True),
                (missing, .081, 0, False, False), (missing, .04, 100, False, False),
                (missing, .05, 0, True, False), (missing.replace("unknown", "occupied"), .05, 0, False, False)]:
            with self.subTest(reason=reason, error=x, cell=cell, held=held):
                b.hold, m.data[820], s.pose.pose.pose.position.x = held, cell, x
                m.header.stamp = s.scan_stamp = s.lio_stamp = rospy.Time(10)
                t.stop_observed_at = None
                t.settle_guard_reason = t.reason = reason
                t.stop_code = Result.LOCALIZATION_UNAVAILABLE if "STALE" in reason else Result.NO_PATH
                s.finish.reset_mock()
                s.confirm_stop(t, 10.)
                self.assertEqual(s.finish.call_count, 1)
                self.assertEqual(s.finish.call_args.args[1] == Result.SUCCESS, expect)
        t.stop_code, t.settle_guard_reason, t.reason = Result.NO_PATH, missing, missing
        s.finish.reset_mock()
        m.header.stamp = rospy.Time(9)
        s.confirm_stop(t, 10.)
        s.finish.assert_not_called()
        s.confirm_stop(t, t.stop_deadline)
        self.assertEqual(s.finish.call_args.args[1], Result.NO_PATH)
        m.header.stamp = rospy.Time(10)
        goal.has_yaw, goal.yaw_tolerance_rad = True, .2
        goal.local_target.pose.orientation.z = 1.
        s.confirm_stop(t, 10.)
        self.assertEqual(s.finish.call_args.args[1], Result.NO_PATH)
        s.move_base.start.assert_not_called()
        s.move_base.command.assert_not_called()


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
