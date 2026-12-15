"""Exercise the public goal vs the private move_base goal with actual ROS messages."""
import math
from pathlib import Path
import sys
from threading import RLock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry, Path as Plan
from nav_msgs.srv import GetPlanResponse
from slicer_interfaces.msg import NavigateToPointGoal as Goal, NavigateToPointResult as Result, UgvStatus

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_navigation/scripts"))
from navigate_server import NavigationServer, Task, map_pose


class InitialPlanTest(unittest.TestCase):
    def setUp(self):
        self.server = s = NavigationServer.__new__(NavigationServer)
        s.start_heading_tolerance = math.radians(10.)
        s.stop_freshness, s.startup_timeout, s.last_config = .5, 3., None
        now = rospy.Time.from_sec(100.)
        clock = patch("navigate_server.rospy.Time.now", return_value=now)
        clock.start()
        self.addCleanup(clock.stop)
        self.base = UgvStatus(stop_valid=True, stopped=True, velocity_valid=True)
        self.base.velocity.header.stamp = now
        self.pose = Odometry()
        self.pose.header.frame_id = "map"
        self.pose.pose.pose = map_pose(.25, .25, 0.).pose
        s.current_pose = Mock(return_value=self.pose)
        s.grid = grid = OccupancyGrid()
        grid.header.stamp = now
        grid.info.width, grid.info.height, grid.info.resolution = 30, 10, .1
        grid.data = [0] * 300
        grid.data[2 * 30 + 20] = 99
        s.move_base, s.begin_stop, s.claim_motion = Mock(), Mock(), Mock(return_value=True)
        s.planning_services = Mock()
        def submit(fn, *args):
            try:
                return SimpleNamespace(done=True, error=None, value=fn(*args))
            except Exception as exc:
                return SimpleNamespace(done=True, error=exc, value=None)
        s.planning_services.submit.side_effect = submit
        self.task = Task(None, 0., 100., "test", Goal(mode=Goal.WGS84, latitude_deg=31., longitude_deg=120.))
        self.task.target = map_pose(2.04, .25, 0.)

    def drive(self):
        for _ in range(6):
            self.server.drive(self.task, 1., self.base)
            if self.server.begin_stop.called or self.server.move_base.start.called:
                break

    def test_forward_departure_uses_teb_only_after_measured_stop(self):
        s, task = self.server, self.task
        s.dispatch_lock, s.admitted_goal = RLock(), task.owner
        s.odom = None
        s.move_base.plan.return_value = GetPlanResponse(Plan(poses=[
            map_pose(.25, .25, 0.), map_pose(.65, .53, 0.), task.target]))
        self.base.stopped = False
        self.assertFalse(s.align_start_heading(task, 1., self.base))
        s.move_base.plan.assert_not_called()
        self.base.stopped = True
        self.assertTrue(s.align_start_heading(task, 1., self.base))
        self.assertIsNone(task.start_turn)
        self.assertTrue(task.start_heading_done)

    def test_navigation_turn_follows_lio_not_integrated_gyro_drift(self):
        s, task = self.server, self.task
        s.task, s.relative_task = task, None
        s.dispatch_lock, s.admitted_goal = RLock(), task.owner
        s.odom = s.relative_odom = None
        s.motion_limits = SimpleNamespace(max_linear_mps=.55, max_angular_rps=1., angular_acceleration_rps2=1.)
        s.relative_inputs_fresh = Mock(return_value=True)
        s.drive_start_turn = Mock(return_value=False)
        s.start_turn_rate = .6
        s.stop_timeout = 3.
        s.move_base.plan.return_value = GetPlanResponse(Plan(poses=[
            map_pose(.25, .25, 0.), map_pose(.25, 1., 0.)]))

        def sample(stamp, yaw):
            msg = Odometry(child_frame_id="base_link")
            msg.header.frame_id = "odom"
            msg.header.stamp = rospy.Time.from_sec(stamp)
            msg.pose.pose = map_pose(0., 0., yaw).pose
            return msg

        s.on_lio(sample(99.7, .5))
        s.on_relative_odom(sample(99.7, -.5))
        s.align_start_heading(task, 1., self.base)
        self.assertIsNotNone(task.start_turn)
        s.on_relative_odom(sample(99.8, -.494))
        self.assertEqual(task.start_turn.turned, 0.)
        s.on_lio(sample(99.8, .55))
        self.assertAlmostEqual(task.start_turn.turned, .05)
        s.on_lio(sample(99.9, 1.5))
        self.assertIn("jumped", task.motion_issue)

    def test_retry_dispatches_reachable_point_but_verifies_original(self):
        s = self.server
        def plan(start, target, tolerance):
            points = [] if target.pose.position.x == 2.04 else [start, target]
            return GetPlanResponse(Plan(poses=points))
        s.move_base.plan.side_effect = plan
        self.drive()
        s.begin_stop.assert_called_once()
        self.assertIn("empty", s.begin_stop.call_args.args[2].lower())
        s.begin_stop.reset_mock()
        self.task.retries = 1
        self.task.start_plan = None
        self.drive()
        sent = s.move_base.start.call_args.args[0]
        self.assertAlmostEqual(sent.pose.position.x, 1.59)
        self.assertEqual(sent.header.stamp, self.task.target.header.stamp)
        self.assertEqual(self.task.target.pose.position.x, 2.04)
        self.assertAlmostEqual(s.move_base.configure.call_args.args[0], .05)
        self.pose.pose.pose.position.x = 1.53
        self.assertFalse(s.settled_pose(self.task)[1])
        self.pose.pose.pose.position.x = 1.55
        self.assertTrue(s.settled_pose(self.task)[1])

    def test_empty_path_to_unblocked_or_unknown_target_keeps_original(self):
        self.task.retries = 1
        self.server.move_base.plan.return_value = GetPlanResponse()
        for value in (0, -1, 98):
            self.server.grid.data[2 * 30 + 20] = value
            self.server.move_base.plan.reset_mock()
            self.server.begin_stop.reset_mock()
            self.task.start_plan = None
            self.drive()
            self.assertEqual(self.server.move_base.plan.call_count, 1)
            self.assertIsNone(self.task.approach_target)

    def test_offset_reserves_stopping_distance_even_with_verification(self):
        self.task.goal.require_geographic_verification = True
        self.task.approach_target = map_pose(1.58, .25, 0.)
        self.assertLessEqual(self.server.tolerances(self.task, approaching=True)[0], .04)
        self.assertEqual(self.server.tolerances(self.task)[0], .50)

    def test_no_candidate_outside_remaining_tolerance_or_in_occupied_cell(self):
        self.task.retries = 1
        self.task.goal.xy_tolerance_m = .10
        self.server.grid.data = [100] * 300
        self.server.grid.data[3 * 30 + 21] = 0
        self.server.move_base.plan.return_value = GetPlanResponse()
        self.drive()
        self.assertEqual(self.server.move_base.plan.call_count, 1)
        self.server.move_base.start.assert_not_called()

    def test_rolling_edge_does_not_replace_far_goal(self):
        self.task.target = map_pose(100., .25, 0.)
        self.task.retries = 1
        self.server.move_base.plan.return_value = GetPlanResponse(Plan(
            poses=[map_pose(.25, .25, 0.), map_pose(2.5, .25, 0.)]))
        self.drive()
        self.assertEqual(self.server.move_base.start.call_args.args[0].pose.position.x, 100.)

    def test_rpc_error_and_short_path_are_distinct(self):
        for result, keyword in [(RuntimeError("socket closed"), "socket closed"),
                                (GetPlanResponse(Plan(poses=[self.task.target])), "tangent")]:
            with self.subTest(keyword=keyword):
                self.task.start_plan = None
                self.server.begin_stop.reset_mock()
                self.server.move_base.plan.side_effect = [result]
                self.drive()
                _, code, reason = self.server.begin_stop.call_args.args
                self.assertEqual(code, Result.NO_PATH)
                self.assertIn(keyword, reason)
