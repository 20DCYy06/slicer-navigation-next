"""Check the generated public action and source/terminal stamp contract."""
import math
from pathlib import Path
import sys
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from unittest.mock import patch

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from slicer_interfaces.msg import NavigateToPointFeedback, NavigateToPointGoal
from slicer_interfaces.msg import NavigateToPointResult, UgvStatus
from slicer_interfaces.srv import ControlResponse, NavigationAuthorityResponse, ServoResponse

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_navigation/scripts"))
from navigate_server import GoalOwnership, MotionLimits, NavigationServer, PlannerVelocity, Task, map_pose


class PublicContract(unittest.TestCase):
    def test_navigation_cruise_applies_at_startup_and_on_each_goal_only(self):
        from run_move_base import shared_limits
        from slicer_navigation.move_base_adapter import MoveBaseAdapter

        motion = dict(max_linear_mps=.55, max_angular_rps=1., linear_acceleration_mps2=.45,
                      angular_acceleration_rps2=1., footprint=[[-.165, -.18], [.115, -.18],
                                                             [.115, .18], [-.165, .18]])
        master = Mock()
        master.getParam.return_value = motion
        with patch("slicer_navigation.move_base_adapter.ActionClient"), \
                patch("slicer_navigation.move_base_adapter.rospy.ServiceProxy"):
            for setting, expected in ((.45, .45), (None, .55), (.60, .55)):
                if setting is None:
                    motion.pop("navigation_cruise_mps")
                else:
                    motion["navigation_cruise_mps"] = setting
                self.assertEqual(shared_limits(master)[0]["max_vel_x"], expected)
                self.assertEqual(MoveBaseAdapter(motion).max_linear, expected)
            self.assertEqual(motion["max_linear_mps"], .55)
            motion["navigation_cruise_mps"] = float("nan")
            with self.assertRaises(ValueError):
                shared_limits(master)

    def test_target_modes_and_distinct_results(self):
        self.assertNotEqual(NavigateToPointGoal.LOCAL_POSE, NavigateToPointGoal.WGS84)
        self.assertIsInstance(NavigateToPointGoal().local_target, PoseStamped)
        self.assertEqual(len({
            NavigateToPointResult.CANCELED, NavigateToPointResult.REPLACED,
            NavigateToPointResult.INVALID_GOAL, NavigateToPointResult.STOP_NOT_CONFIRMED,
        }), 4)

    def test_planned_goal_outside_the_current_window_is_admitted(self):
        server = NavigationServer.__new__(NavigationServer)
        grid = OccupancyGrid()
        grid.info.resolution = .1
        grid.info.width = grid.info.height = 100
        server.current_grid = Mock(return_value=grid)
        goal = NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE, local_target=map_pose(15., 0., 0.))
        self.assertIsNone(server.validate(goal))

    def test_status_and_feedback_publish_validity_separately(self):
        status = UgvStatus()
        feedback = NavigateToPointFeedback()
        self.assertFalse(status.gnss_valid)
        self.assertFalse(status.stop_valid)
        self.assertFalse(status.last_result_valid)
        self.assertFalse(feedback.projected_target_valid)
        self.assertIsInstance(feedback.velocity, TwistStamped)
        self.assertFalse(ControlResponse().accepted)
        self.assertFalse(ServoResponse().acknowledged)


class PlannedArrivalSpeed(unittest.TestCase):
    def setUp(self):
        server = self.server = NavigationServer.__new__(NavigationServer)
        server.motion_limits = MotionLimits(dict(
            max_linear_mps=.55, max_angular_rps=1., linear_acceleration_mps2=.45,
            angular_acceleration_rps2=1., linear_braking_mps2=.30, guard_reaction_sec=.25,
            footprint=[[-.165, -.18], [.115, -.18], [.115, .18], [-.165, .18]]))
        task = server.task = Task(None, 0., 30., "requested", NavigateToPointGoal())
        task.target = map_pose(4., 0., 0.)
        task.target.header.stamp = rospy.Time(2)
        server.ownership, server.velocity = GoalOwnership(), Mock()
        server.ownership.accept(task.owner, True)
        server.ownership.arm(task.owner, rospy.Time(3), task.target.header.stamp)
        server.pose = Odometry()
        server.pose.header.stamp = server.lio_stamp = rospy.Time(4)
        self.command = PlannerVelocity(target_stamp=task.target.header.stamp)
        self.command.header.frame_id = "base_link"
        self.command.header.stamp = rospy.Time(4)
        clock = patch("navigate_server.rospy.Time.now", return_value=rospy.Time(4))
        clock.start()
        self.addCleanup(clock.stop)

    def send(self, v, w):
        msg = self.command
        msg.twist.linear.x, msg.twist.angular.z = v, w
        self.server.velocity.reset_mock()
        self.server.on_velocity(msg)
        self.assertEqual((msg.twist.linear.x, msg.twist.angular.z), (v, w))
        self.server.velocity.publish.assert_called_once()
        out, = self.server.velocity.publish.call_args.args
        self.assertEqual(out.goal_id, self.server.task.authority_id)
        self.assertEqual(out.header, msg.header)
        return out.twist.linear.x, out.twist.angular.z

    def test_brake_for_the_active_approach_preserving_curvature(self):
        self.assertEqual(self.send(.45, -.6), (.45, -.6))
        self.server.task.approach_target = map_pose(0., .12, 0.)
        v, w = self.send(.45, -.6)
        self.assertAlmostEqual(self.server.motion_limits.braking_distance(v), .12)
        self.assertAlmostEqual(w / v, -.6 / .45)
        self.server.task.approach_target = None
        self.server.pose.pose.pose.position.x = 3.88
        self.assertEqual(self.send(.10, .2), (.10, .2))
        self.assertAlmostEqual(self.send(.45, 0.)[0], v)
        self.server.pose.pose.pose.position.x = 4.
        for pair in [(0., .3), (0., 0.), (-.10, -.2)]:
            self.assertEqual(self.send(*pair), pair)

    def test_no_stale_speed_when_pose_goal_or_authority_changes(self):
        server = self.server
        self.command.twist.linear.x = .4
        self.command.target_stamp = rospy.Time(1)
        server.on_velocity(self.command)
        self.command.target_stamp = server.task.target.header.stamp
        server.pose.header.stamp = rospy.Time(3)
        server.on_velocity(self.command)
        server.pose.header.stamp = rospy.Time(4)
        server.ownership.cancel(server.task.owner)
        server.on_velocity(self.command)
        server.velocity.publish.assert_not_called()

    def test_planner_stop_still_reaches_the_mux_if_map_pose_expires(self):
        self.server.pose.header.stamp = rospy.Time(3)
        self.assertEqual(self.send(0., 0.), (0., 0.))


class VerifiedArrivalContract(unittest.TestCase):
    def setUp(self):
        self.server = NavigationServer.__new__(NavigationServer)

    def task(self, mode=NavigateToPointGoal.WGS84, verify=True, xy=0.0):
        goal = NavigateToPointGoal(mode=mode, require_geographic_verification=verify,
                                   xy_tolerance_m=xy, has_yaw=True, yaw_tolerance_rad=0.24)
        return Task(None, 0.0, 10.0, "arrival", goal)

    def test_verified_geographic_goal_configures_an_approach_margin_without_yaw(self):
        task = self.task()
        task.start_heading_done = True
        self.server.last_config = None
        self.server.move_base = Mock()
        self.server.startup_timeout = 3.
        self.server.planning_services = Mock()
        self.server.planning_services.submit.return_value.done = False
        self.server.drive(task, 1.0, None)

        self.server.planning_services.submit.assert_called_once()
        configure, xy, yaw = self.server.planning_services.submit.call_args.args
        self.assertIs(configure, self.server.move_base.configure)
        self.assertAlmostEqual(xy, 0.08)
        self.assertEqual(self.server.tolerances(task)[0], 0.50)
        self.assertEqual(yaw, 3.15)

    def test_initial_turn_and_measured_stop_do_not_consume_the_planner_rpc_timeout(self):
        task = self.task(mode=NavigateToPointGoal.LOCAL_POSE, verify=False)
        task.start_turn = Mock()
        task.start_turn.command.return_value = 0.
        task.start_turn.aligned.return_value = True
        task.start_turn_deadline = 8.
        task.start_turn_stop_stamp = rospy.Time(4)
        task.motion_stamp = rospy.Time(5)
        base = UgvStatus(nav_goal_id=task.authority_id, velocity_valid=True,
                         stop_valid=True, stopped=True)
        base.velocity.header.stamp = task.motion_stamp
        server = self.server
        server.base, server.admitted_goal = base, task.owner
        server.stop_freshness, server.startup_timeout = .5, 3.
        server.dispatch_lock = Lock()
        server.claim_motion = Mock(return_value=True)
        server.relative_inputs_fresh = Mock(return_value=True)
        server.publish_motion_velocity, server.begin_stop = Mock(), Mock()
        server.last_config, server.move_base, server.planning_services = None, Mock(), Mock()
        server.planning_services.submit.return_value.done = False

        with patch("navigate_server.rospy.Time.now", return_value=rospy.Time(5)):
            server.drive(task, 5., base)
        server.planning_services.submit.assert_called_once()
        server.begin_stop.assert_not_called()
        self.assertEqual(task.deadline, 10.)
        server.drive(task, 8.1, base)
        server.begin_stop.assert_called_once_with(
            task, NavigateToPointResult.NO_PATH, "Planner configuration timed out")

    def test_a_pending_previous_planner_rpc_does_not_block_until_the_goal_deadline(self):
        task = self.task()
        task.start_heading_done = True
        self.server.startup_timeout = 3.
        self.server.last_config = Mock(done=False)
        self.server.move_base = Mock()
        self.server.begin_stop = Mock()
        self.server.drive(task, 3.1, None)
        self.server.begin_stop.assert_called_once_with(
            task, NavigateToPointResult.NO_PATH, "The previous planner configuration timed out")

    def test_explicit_tolerances_for_local_yaw_and_geographic_xy(self):
        local = self.task(mode=NavigateToPointGoal.LOCAL_POSE, verify=False, xy=0.12)
        self.assertEqual(self.server.tolerances(local), (0.12, 0.24))
        geographic = self.task(verify=False, xy=0.12)
        self.assertEqual(self.server.tolerances(geographic), (0.12, 3.15))

    def test_stationary_geographic_gate_checks_xy_even_with_opposite_yaw(self):
        self.server.stop_confirmed = Mock(return_value=True)
        self.server.finish = Mock()
        pose = Odometry()
        self.server.current_pose = Mock(return_value=pose)

        task = self.task()
        task.stop_code = NavigateToPointResult.SUCCESS
        task.target = map_pose(0.0, 0.0, 0.0)
        pose.pose.pose = map_pose(0.50, 0.0, math.pi).pose
        self.server.confirm_stop(task, 1.0)
        self.assertEqual(task.phase, NavigateToPointFeedback.VERIFYING)
        self.server.finish.assert_not_called()

        task = self.task()
        task.stop_code = NavigateToPointResult.SUCCESS
        task.target = map_pose(0.0, 0.0, 0.0)
        pose.pose.pose = map_pose(0.501, 0.0, 0.0).pose
        self.server.confirm_stop(task, 1.0)
        self.server.finish.assert_called_once_with(
            task, NavigateToPointResult.NO_PATH, "Final stopped pose is outside the requested tolerance")

    def test_explicit_local_yaw_is_checked_at_the_measured_stop(self):
        self.server.stop_confirmed = Mock(return_value=True)
        self.server.finish = Mock()
        pose = Odometry()
        pose.pose.pose = map_pose(0.0, 0.0, math.pi).pose
        self.server.current_pose = Mock(return_value=pose)
        task = self.task(mode=NavigateToPointGoal.LOCAL_POSE, verify=False)
        task.stop_code = NavigateToPointResult.SUCCESS
        task.target = map_pose(0.0, 0.0, 0.0)

        self.server.confirm_stop(task, 1.0)

        self.server.finish.assert_called_once_with(
            task, NavigateToPointResult.NO_PATH, "Final stopped pose is outside the requested tolerance")


class PositionOnlyArrivalContract(unittest.TestCase):
    def test_boundary_stops_without_waiting_for_planner_and_requires_new_stop_feedback(self):
        server = NavigationServer.__new__(NavigationServer)
        server.base = UgvStatus(base_online=True, stop_valid=True, stopped=True, velocity_valid=True)
        server.stop_freshness, server.stop_timeout = 0.5, 3.0
        server.dispatch_lock = Lock()
        server.admitted_goal = server.admitted_handle = server.relative_task = None
        server.scan_stamp = rospy.Time.from_sec(9.9)
        server.base.header.stamp = server.base.velocity.header.stamp = server.scan_stamp
        server.ownership = Mock()
        server.move_base = Mock()
        server.velocity = Mock()
        server.services = Mock()
        server.claim = Mock()
        server.move_base.ready.return_value = False
        server.startup_timeout = 3.0
        pose = Odometry()
        pose.pose.pose = map_pose(0.0, 0.0, 0.0).pose
        server.current_pose = Mock(return_value=pose)
        grid = OccupancyGrid()
        grid.info.resolution = 0.05
        grid.info.width = grid.info.height = 100
        grid.info.origin.orientation.w = 1.0
        server.current_grid = Mock(return_value=grid)
        goal = NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE,
                                   local_target=map_pose(0.20, 0.0, math.pi))
        task = Task(Mock(), 0.0, 10.0, "nearby", goal)
        server.task, server.admitted_goal, server.admitted_handle = task, task.owner, task.handle
        server.base.nav_goal_id = task.authority_id
        task.grant = SimpleNamespace(done=True, error=None, value=NavigationAuthorityResponse(accepted=True))
        server.services.submit.return_value = task.grant

        with patch("navigate_server.rospy.Time.now", return_value=rospy.Time.from_sec(10.0)):
            server.move(task, 1.0)
            self.assertEqual(task.phase, NavigateToPointFeedback.STOPPING)
            server.move(task, 1.1)
            task.handle.set_succeeded.assert_not_called()
            server.services.submit.assert_not_called()

        server.base.header.stamp = server.base.velocity.header.stamp = rospy.Time.from_sec(10.1)
        pose.header.stamp = rospy.Time.from_sec(10.15)
        with patch("navigate_server.rospy.Time.now", return_value=rospy.Time.from_sec(10.2)):
            server.move(task, 1.2)
        task.handle.set_succeeded.assert_not_called()
        server.services.submit.assert_called_once_with(server.claim, task.authority_id, False, task.control_epoch)
        server.base.nav_goal_id = ""
        server.base.header.stamp = server.base.velocity.header.stamp = rospy.Time.from_sec(10.25)
        pose.header.stamp = rospy.Time.from_sec(10.26)
        with patch("navigate_server.rospy.Time.now", return_value=rospy.Time.from_sec(10.3)):
            server.move(task, task.stop_deadline - 0.1)
        server.move_base.ready.assert_not_called()
        result, _ = task.handle.set_succeeded.call_args.args
        self.assertTrue(result.stop_valid and result.stopped)
        self.assertFalse(result.yaw_error_valid)
        self.assertEqual(result.position_error_m, 0.20)


class InterruptedActionContract(unittest.TestCase):
    def setUp(self):
        self.server = NavigationServer.__new__(NavigationServer)
        self.server.stop_freshness = .5
        self.server.stop_timeout = 3.
        self.server.dispatch_lock = Lock()
        self.server.admitted_goal = self.server.admitted_handle = self.server.relative_task = None
        self.server.current_pose = Mock(return_value=None)
        self.server.release = Mock()
        self.server.ownership = Mock()
        now = patch("navigate_server.rospy.Time.now", return_value=rospy.Time.from_sec(10.))
        now.start()
        self.addCleanup(now.stop)

    def test_an_external_estop_is_specific_even_with_base_disabled(self):
        base = UgvStatus(estop=True, base_online=False)
        base.header.stamp = rospy.Time.from_sec(9.9)
        self.assertEqual(self.server.control_failure(base)[0], NavigateToPointResult.ESTOP)

    def test_mission_blocks_navigation_even_before_the_goal_has_a_grant(self):
        base = UgvStatus(base_online=True, active_velocity_source="mission")
        base.header.stamp = rospy.Time.from_sec(9.9)
        self.assertEqual(self.server.control_failure(base)[0], NavigateToPointResult.HELD)

    def test_external_hold_does_not_credit_the_last_pre_hold_stop(self):
        result = NavigateToPointResult
        handle = Mock()
        task = Task(handle, 1., 120., "old", NavigateToPointGoal())
        base = UgvStatus(base_online=True, hold=True, stop_valid=True,
                         stopped=True, velocity_valid=True)
        base.header.stamp = base.velocity.header.stamp = rospy.Time.from_sec(9.9)
        self.server.base = base
        self.server.begin_interruption(task, result.HELD, "held externally")
        self.server.confirm_stop(task, task.stop_deadline - .1)
        handle.set_aborted.assert_not_called()

        with patch("navigate_server.rospy.Time.now", return_value=rospy.Time.from_sec(10.2)):
            base.header.stamp = base.velocity.header.stamp = rospy.Time.from_sec(10.1)
            self.server.confirm_stop(task, task.stop_deadline - .1)
        terminal, _ = handle.set_aborted.call_args.args
        self.assertEqual(terminal.code, result.HELD)
        self.assertFalse(terminal.stop_commanded)
        self.assertTrue(terminal.stop_valid and terminal.stopped)

    def test_manual_takeover_finishes_with_fresh_nonstop_feedback(self):
        result = NavigateToPointResult
        handle = Mock()
        task = Task(handle, 1., 120., "old", NavigateToPointGoal())
        self.server.begin_interruption(task, result.MANUAL_OVERRIDE, "manual takeover")
        base = UgvStatus(base_online=True, manual_override=True, stop_valid=True,
                         stopped=False, velocity_valid=True)
        base.header.stamp = base.velocity.header.stamp = rospy.Time.from_sec(10.1)
        self.server.base = base
        with patch("navigate_server.rospy.Time.now", return_value=rospy.Time.from_sec(10.2)):
            self.server.confirm_stop(task, task.stop_deadline - .1)
        terminal, _ = handle.set_aborted.call_args.args
        self.assertEqual(terminal.code, result.MANUAL_OVERRIDE)
        self.assertFalse(terminal.stop_commanded)
        self.assertTrue(terminal.stop_valid)
        self.assertFalse(terminal.stopped)


if __name__ == "__main__":
    unittest.main()
