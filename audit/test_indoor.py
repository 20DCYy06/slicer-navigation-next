"""Offline checks for the research owner. Run with Noetic and built project messages."""
from io import BytesIO
from pathlib import Path
from threading import Lock, RLock
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import Mock, patch

import rospy
from nav_msgs.msg import Odometry, OccupancyGrid
from rospy.numpy_msg import numpy_msg
from slicer_interfaces.msg import NavigateToPointGoal as Goal, UgvStatus

RESEARCH = Path(__file__).resolve().parents[1] / "research/mature_navigation"
sys.path[:0] = [str(RESEARCH/'indoor'), str(RESEARCH)]
from ros1_bridge import Bridge, IndoorServer, NavigationServer
from navigate_server import Feedback, GoalOwnership, Result, Task, NAVIGATION_INPUT_ERROR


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


class StoppedLocalGoal(unittest.TestCase):
    def setUp(self):
        s = self.server = IndoorServer.__new__(IndoorServer)
        s.ownership, s.dispatch_lock = GoalOwnership(), Lock()
        s.move_base, s.publish_motion_velocity = Mock(), Mock()
        s.move_base.limits.footprint = [(-.175, -.18), (.105, -.18), (.105, .18), (-.175, .18)]
        s.relative_task, s.stop_freshness = None, .5
        g = Goal(mode=Goal.LOCAL_POSE, xy_tolerance_m=.08)
        reason = "HARD_STOP d_free=0.000 m cap=0.000 m/s (CLOSE_OBSTACLE output braking sweep: unknown)"
        t = self.task = s.task = Task(Mock(), 0., 90., 'goal', g, target=g.local_target,
            phase=Feedback.STOPPING, control_epoch=5, stop_code=Result.NO_PATH,
            reason=reason, settle_guard_reason=reason, stop_stamp=rospy.Time(9), stop_deadline=12.)
        t.stop_call = SimpleNamespace(done=True, error=None, value=SimpleNamespace(accepted=True))
        s.ownership.accept(t.owner, valid=True)
        s.admitted_goal, s.admitted_handle = t.owner, t.handle
        b = s.base = UgvStatus(base_online=True, control_epoch=5, velocity_valid=True,
                              stop_valid=True, stopped=True, active_velocity_source='zero')
        b.header.stamp = b.velocity.header.stamp = rospy.Time(10)
        s.pose = Odometry()
        s.pose.header.stamp = s.lio_stamp = s.scan_stamp = rospy.Time(10)
        s.pose.pose.pose.orientation.w = 1.
        s.pose.pose.pose.position.x = .067
        m = s.observation = OccupancyGrid()
        m.header.stamp, m.header.frame_id = rospy.Time.from_sec(9.91), 'map'
        m.info.resolution, m.info.width, m.info.height = .05, 20, 20
        m.info.origin.position.x = m.info.origin.position.y = -.5
        m.data = [-1]*400

    @patch.object(rospy.Time, 'now', return_value=rospy.Time(10))
    @patch('navigate_server.monotonic', return_value=10.)
    def test_lost_inputs_only_retry_the_same_active_local_task_once(self, *_):
        s, t, b = self.server, self.task, self.server.base
        t.stop_code, t.reason, t.settle_guard_reason = Result.LOCALIZATION_UNAVAILABLE, NAVIGATION_INPUT_ERROR, ''
        t.move_sent = True
        s.move_base.error = None
        def retry():
            return s.retry_navigation(t, Result.LOCALIZATION_UNAVAILABLE, NAVIGATION_INPUT_ERROR, b)
        for obj, key, value in [(t, 'move_sent', False), (t.goal, 'mode', Goal.WGS84),
                                (t, 'retries', 1), (b, 'control_epoch', 6), (b, 'stop_valid', False),
                                (b, 'nav_goal_id', 'other'), (b, 'hold', True), (t, 'stop_call', None),
                                (t, 'external_stop', True), (t, 'deadline', 10.1)]:
            with self.subTest(key=key), patch.object(obj, key, value):
                self.assertFalse(retry())
        self.assertFalse(s.retry_navigation(t, Result.NO_PATH, 'Nav2 208', b))
        self.assertFalse(s.retry_navigation(t, Result.LOCALIZATION_UNAVAILABLE, 'reference changed', b))
        target = t.target
        self.assertTrue(retry())
        self.assertEqual((t.phase, t.control_epoch, t.retries), (Feedback.PLANNING, 5, 1))
        self.assertFalse(t.move_sent or t.velocity_armed)
        self.assertIs(t.target, target)
        self.assertGreater(t.retry_at, 10.)
        self.assertFalse(retry())
        s.publish_motion_velocity.assert_not_called()
        s.move_base.start.assert_not_called()

    def check(self, success):
        s, t = self.server, self.task
        with patch.object(rospy.Time, "now", return_value=rospy.Time(10)), patch('time.monotonic', return_value=10.):
            s.move(t, 10.)
        self.assertEqual(t.handle.set_succeeded.called, success)
        s.publish_motion_velocity.assert_not_called()
        s.move_base.start.assert_not_called()

    def test_wait_for_final_pose_without_rearming(self):
        self.server.pose.header.stamp = rospy.Time.from_sec(9.99)
        self.check(False)
        self.assertIs(self.server.task, self.task)
        self.server.pose.header.stamp = rospy.Time(10)
        self.check(True)
        result = self.task.handle.set_succeeded.call_args.args[0]
        self.assertTrue(result.stopped and result.stop_valid and result.stop_commanded)
        self.assertAlmostEqual(result.position_error_m, .067)

    def test_do_not_reclassify_blocked_or_unverified_arrival(self):
        for case in ('owner', 'canceled', 'moving', 'rejected', 'occupied', 'uncertain',
                     'contact', 'old_map', 'outside', 'pose_goal', 'held', 'epoch', 'timeout'):
            with self.subTest(case=case):
                self.setUp()
                s, t = self.server, self.task
                if case == 'owner': s.base.nav_goal_id = 'someone'
                if case == 'canceled': s.admitted_goal = None
                if case == 'moving': s.base.stopped = False
                if case == 'rejected': t.stop_call.done = False
                if case == 'occupied': s.observation.data[210] = 100
                if case == 'uncertain': s.observation.data[210] = 50
                if case == 'contact': t.reason = t.settle_guard_reason = t.reason.replace('unknown', 'occupied')
                if case == 'old_map': s.observation.header.stamp = rospy.Time(9)
                if case == 'outside': s.pose.pose.pose.position.x = .081
                if case == 'pose_goal': t.goal.has_yaw = True
                if case == 'held': s.base.hold = True
                if case == 'epoch': s.base.control_epoch += 1
                if case == 'timeout': t.deadline = 10.
                self.check(False)


class Arrival(unittest.TestCase):
    def configured(self, task):
        server = IndoorServer.__new__(IndoorServer)
        server.last_config = None
        server.move_base, server.planning_services = Mock(), Mock()
        server.planning_services.submit.return_value.done = False
        server.planning_ready_expired = lambda *_: False
        server.drive(task, 0., None)
        return server.planning_services.submit.call_args[0][1:]

    def test_position_approach_leaves_room_for_stopped_pose(self):
        goal = Goal(mode=Goal.LOCAL_POSE, xy_tolerance_m=.08)
        task = Task(None, 0., 120., "indoor", goal)
        # Native 5 cm lattice endpoints in the mock room missed the request
        # by 26 and 59 mm, even with a nominal 40 mm planner tolerance.
        xy, yaw = self.configured(task)
        self.assertGreater(xy, 0.)
        self.assertLessEqual(.059 + xy, .07)
        self.assertEqual(yaw, 3.15)
        self.assertAlmostEqual(IndoorServer.tolerances(task, approaching=True)[0], .07)
        self.assertEqual(IndoorServer.tolerances(task), (.08, 3.15))
        goal.xy_tolerance_m = .01
        self.assertLessEqual(self.configured(Task(None, 0., 120., "indoor", goal))[0], .008)
        self.assertGreaterEqual(IndoorServer.tolerances(task, approaching=True)[0], .008)
        self.assertEqual(IndoorServer.tolerances(task)[0], .01)

    def test_pose_and_geographic_contracts_unchanged(self):
        for goal in (Goal(mode=Goal.LOCAL_POSE, has_yaw=True, xy_tolerance_m=.08),
                     Goal(mode=Goal.WGS84), Goal(mode=Goal.WGS84, require_geographic_verification=True)):
            task = Task(None, 0., 120., "indoor", goal)
            self.assertEqual(self.configured(task), NavigationServer.tolerances(task, approaching=True))
            for active in (True, False):
                self.assertEqual(IndoorServer.tolerances(task, approaching=active),
                                 NavigationServer.tolerances(task, approaching=active))


if __name__ == "__main__":
    unittest.main()
