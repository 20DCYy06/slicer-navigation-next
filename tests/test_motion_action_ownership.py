"""Public motion admission, scoped authority and measured terminal results."""
from importlib.util import module_from_spec, spec_from_file_location
import math
from pathlib import Path
from queue import SimpleQueue
import sys
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
from actionlib_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid, Odometry
from slicer_base.motion_guard import MotionLimits
from slicer_interfaces.msg import (
    BaseGoGoal, BaseGoResult, BaseTurnGoal, NavigateDirectGoal,
    NavigateToPointGoal, NavigateToPointResult, UgvStatus,
)
from slicer_interfaces.srv import NavigationAuthorityResponse

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_navigation/scripts"))
from navigate_server import NavigationServer, map_pose
from slicer_navigation.goal_ownership import GoalOwnership
from slicer_navigation.motion_actions import DIRECT, GO, TURN


class MuxGuardOwnership(unittest.TestCase):
    def test_hard_stop_follows_owner_across_command_updates(self):
        script = Path(__file__).resolve().parents[1] / "src/slicer_base/scripts/velocity_mux.py"
        spec = spec_from_file_location("slicer_mux_node", script)
        module = module_from_spec(spec)
        spec.loader.exec_module(module)
        for owner_changes, expires in ((False, 10.25), (False, 9.99), (True, 10.25)):
            with self.subTest(owner_changes=owner_changes, expires=expires):
                node = module.MuxNode.__new__(module.MuxNode)
                node.lock = Lock()
                node.driver = None
                node.refresh_driver = Mock(return_value=True)
                node.set_output = Mock()
                node.guard_debug = Mock()
                node.guard_debug.new_trace.return_value = None
                node.status_pub = Mock()
                node.output = (0., 0.)
                node.output_time, node.period = 9.95, .05
                node.policy = SimpleNamespace(
                    epoch=7, goal_id="old", online=True, held=False, manual=False, estop=False,
                    braking_since=None, brake_navigation=Mock(),
                    slots={"nav": (expires, (.20, 0.))},
                    select=Mock(side_effect=[("nav", (.20, 0.)), ("nav", (.19, 0.))]),
                )

                def guard_command(*_):
                    if owner_changes:
                        node.policy.goal_id = "new"
                    return (0., 0.), "HARD_STOP obstacle"

                node.unguarded_authority = None
                node.guard = SimpleNamespace(motion=Mock(), command=guard_command)
                with patch.object(module.rospy.Time, "now", return_value=rospy.Time.from_sec(10.)), \
                        patch.object(module.time, "monotonic", side_effect=(9.98, 10.)):
                    node.tick()
                status = node.status_pub.publish.call_args.args[0]
                self.assertEqual(node.set_output.call_args.args[0], (0., 0.))
                self.assertEqual(status.reason.startswith("HARD_STOP"), not owner_changes)
                if owner_changes:
                    node.policy.brake_navigation.assert_not_called()
                else:
                    node.policy.brake_navigation.assert_called_once_with(10.)


class MotionActionOwnership(unittest.TestCase):
    def setUp(self):
        self.server = server = NavigationServer.__new__(NavigationServer)
        server.task = server.relative_task = server.admitted_goal = server.admitted_handle = None
        server.latest_navigation_at = float("-inf")
        server.odom = server.relative_odom = server.pose = None
        server.inbox = SimpleQueue()
        server.ownership = GoalOwnership()
        server.dispatch_lock = Lock()
        server.default_timeout = 120.
        server.startup_timeout = server.stop_timeout = 3.
        server.stop_freshness = .5
        server.last_disable = server.last_disable_args = None
        server.move_base = Mock()
        server.services = Mock()
        server.claim = Mock()
        server.velocity = Mock()
        server.motion_limits = MotionLimits(dict(
            max_linear_mps=.5, max_angular_rps=.6, linear_acceleration_mps2=.5,
            angular_acceleration_rps2=.5, linear_braking_mps2=.5,
            footprint=[[-.3, -.2], [.3, -.2], [.3, .2], [-.3, .2]],
        ))
        server.go_settings = server.turn_settings = server.direct_settings = {}
        server.current_grid = Mock(return_value=None)
        server.current_pose = Mock(return_value=None)
        server.base = UgvStatus(base_online=True, stop_valid=True, stopped=True, velocity_valid=True,
                                active_velocity_source="zero")
        self.now = rospy.Time.from_sec(10.)
        clock = patch("navigate_server.rospy.Time.now", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.measure_stop(9.9)
        self.odom(9.9, 2.)
        server.scan_stamp = self.now
        server.local_grid = SimpleNamespace(header=SimpleNamespace(stamp=self.now))

    def measure_stop(self, stamp, stopped=True):
        self.server.base.header.stamp = self.server.base.velocity.header.stamp = rospy.Time.from_sec(stamp)
        self.server.base.stopped = stopped

    def odom(self, stamp, x, seq=0, yaw=0.):
        sample = Odometry(child_frame_id="base_link")
        sample.header.frame_id = "odom"
        sample.header.stamp = rospy.Time.from_sec(stamp)
        sample.header.seq = seq
        sample.pose.pose.position.x = x
        sample.pose.pose.orientation.z = math.sin(yaw / 2)
        sample.pose.pose.orientation.w = math.cos(yaw / 2)
        self.server.relative_imu_stamp = self.server.relative_wheel_stamp = sample.header.stamp
        self.server.on_lio(sample)
        self.server.on_relative_odom(sample)

    @staticmethod
    def handle(goal):
        handle = Mock()
        handle.get_goal_id.return_value = SimpleNamespace(id="same-id")
        handle.get_goal.return_value = goal
        return handle

    @staticmethod
    def direct_goal():
        return NavigateDirectGoal(mode=NavigateDirectGoal.LOCAL_POSE, local_target=map_pose(.3, 0., 0.))

    def start_go(self):
        handle = self.handle(BaseGoGoal(distance_m=.30, max_speed_mps=.1))
        self.server.on_goal(handle, motion_kind=GO)
        self.server.receive_events()
        return self.server.task, handle

    def test_relative_reserves_admission_and_freezes_origin_before_worker_activates(self):
        go = self.handle(BaseGoGoal(distance_m=.30, max_speed_mps=.1))
        turn = self.handle(BaseTurnGoal(angle_deg=45.))
        direct = self.handle(self.direct_goal())
        calibrate = self.handle(NavigateToPointGoal())
        self.server.on_goal(go, motion_kind=GO)
        self.odom(10., 2.04, seq=1)
        self.server.on_goal(turn, motion_kind=TURN)
        self.server.on_goal(direct, motion_kind=DIRECT)
        self.server.on_calibration_goal(calibrate)
        self.server.receive_events()
        task = self.server.task
        self.assertIs(task.handle, go)
        self.assertEqual(task.controller.start, (2., 0., 0.))
        self.assertAlmostEqual(task.controller.progress, .04)
        for handle in (turn, direct):
            self.assertEqual(handle.set_rejected.call_args.args[0].code, BaseGoResult.BUSY)
        self.assertEqual(calibrate.set_rejected.call_args.args[0].code, NavigateToPointResult.INVALID_GOAL)
        self.server.on_cancel(turn, motion_kind=TURN)
        self.assertEqual(self.server.admitted_goal, task.owner)

    def test_invalid_goal_cannot_replace_previous_valid_goal(self):
        task, go = self.start_go()
        invalid = self.handle(BaseTurnGoal(angle_deg=math.inf))
        self.server.on_goal(invalid, motion_kind=TURN)
        rejected = invalid.set_rejected.call_args.args[0]
        self.assertEqual(rejected.code, BaseGoResult.INVALID_GOAL)
        self.assertTrue(math.isnan(rejected.turned_deg))
        self.assertEqual(self.server.admitted_goal, task.owner)
        go.set_canceled.assert_not_called()

    def test_large_finite_direct_coordinate_is_rejected_as_outside_map(self):
        grid = OccupancyGrid()
        grid.info.resolution = .05
        grid.info.width = grid.info.height = 100
        self.server.current_grid.return_value = grid
        goal = self.direct_goal()
        goal.local_target.pose.position.x = 1e308
        handle = self.handle(goal)
        self.server.on_goal(handle, motion_kind=DIRECT)
        result = handle.set_rejected.call_args.args[0]
        self.assertEqual(result.code, BaseGoResult.OUTSIDE_MAP)

    def test_admission_rejects_old_stopped_measurement(self):
        self.measure_stop(9.)
        handle = self.handle(BaseGoGoal(distance_m=.30, max_speed_mps=.1))
        self.server.on_goal(handle, motion_kind=GO)
        result = handle.set_rejected.call_args.args[0]
        self.assertEqual(result.code, BaseGoResult.BASE_FAULT)
        self.assertTrue(math.isnan(result.traveled_m))

    def test_replacement_waits_for_revoke_and_old_cancel_cannot_target_new_action(self):
        navigation = self.handle(NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE,
                                                     local_target=map_pose(.3, 0., 0.)))
        direct = self.handle(self.direct_goal())
        self.server.on_goal(navigation)
        self.server.receive_events()
        old = self.server.task
        old.grant = SimpleNamespace(done=False)
        self.server.on_goal(direct, motion_kind=DIRECT)
        self.server.on_cancel(navigation)
        self.server.receive_events()
        new = self.server.task
        self.assertNotEqual(old.authority_id, new.authority_id)
        self.assertEqual(old.goal_id, new.goal_id)
        self.assertEqual(navigation.set_canceled.call_args.args[0].code, BaseGoResult.REPLACED)
        self.assertFalse(navigation.set_canceled.call_args.args[0].stopped)
        self.assertEqual(self.server.admitted_goal, new.owner)
        revoke = self.server.services.submit.return_value
        revoke.done = False
        self.assertFalse(self.server.claim_motion(new, self.server.base))
        self.server.services.submit.assert_called_once_with(self.server.claim, old.authority_id, False, None)
        revoke.done = True
        revoke.error = None
        revoke.value = NavigationAuthorityResponse(accepted=True)
        self.assertFalse(self.server.claim_motion(new, self.server.base))
        self.server.services.submit.assert_called_with(self.server.claim, new.authority_id, True, 0)

    def test_canceled_direct_gets_terminal_result_when_replaced(self):
        direct = self.handle(self.direct_goal())
        successor = self.handle(self.direct_goal())
        self.server.on_goal(direct, motion_kind=DIRECT)
        self.server.receive_events()
        self.server.on_cancel(direct, motion_kind=DIRECT)
        self.server.receive_events()
        self.now = rospy.Time.from_sec(10.2)
        self.measure_stop(10.1)
        self.server.on_goal(successor, motion_kind=DIRECT)
        with patch.object(self.server, "stop_confirmed", side_effect=[True, False]) as stop:
            self.server.receive_events()
        stop.assert_called_once()
        self.assertEqual(direct.set_canceled.call_args.args[0].code, BaseGoResult.CANCELED)
        self.assertIs(self.server.task.handle, successor)

    def test_old_pose_reference_failure_does_not_report_distance(self):
        task, handle = self.start_go()
        self.odom(9.8, 2.)
        self.server.move(task, task.accepted + .1)
        self.now = rospy.Time.from_sec(10.2)
        self.measure_stop(10.1)
        self.server.confirm_stop(task, task.stop_deadline - .1)
        result = handle.set_aborted.call_args.args[0]
        self.assertEqual(result.code, BaseGoResult.LOCALIZATION_UNAVAILABLE)
        self.assertTrue(math.isnan(result.traveled_m))

    def check_blocked(self, reason, confirm_stop, code):
        task, handle = self.start_go()
        self.server.base.reason = reason
        self.server.base.nav_goal_id = task.authority_id
        self.server.drive_motion(task, task.accepted + .1, self.server.base)
        self.server.confirm_stop(task, task.stop_deadline - .1)
        handle.set_aborted.assert_not_called()
        self.now = rospy.Time.from_sec(10.2)
        self.server.base.nav_goal_id = ""
        if confirm_stop:
            self.measure_stop(10.1)
        self.server.confirm_stop(task, task.stop_deadline + .1)
        result = handle.set_aborted.call_args.args[0]
        self.assertEqual(result.code, code)
        self.assertIn(reason, result.reason)
        self.assertEqual(result.stopped, confirm_stop)

    def test_guard_disabled_go_claims_without_scan_or_map(self):
        handle = self.handle(SimpleNamespace(distance_m=.30, max_speed_mps=.1,
                                             timeout=rospy.Duration(), disable_guard=True))
        self.server.on_goal(handle, motion_kind=GO)
        self.server.receive_events()
        task = self.server.task
        self.server.claim_relative = Mock()
        self.server.local_grid = None
        self.server.scan_stamp = rospy.Time()
        self.server.drive_motion(task, task.accepted + .1, self.server.base)
        self.server.services.submit.assert_called_once_with(
            self.server.claim_relative, task.authority_id, True, 0)
        self.assertIsNone(task.stop_code)

    def test_lio_jump_does_not_change_relative_progress(self):
        task, _ = self.start_go()
        lio = Odometry(child_frame_id="base_link")
        lio.header.frame_id = "odom"
        lio.header.stamp = self.now
        lio.pose.pose.position.x = 100.
        lio.pose.pose.orientation.w = 1.
        self.server.on_lio(lio)
        self.assertEqual(task.controller.progress, 0.)
        self.assertFalse(task.motion_issue)

    def test_guard_enabled_go_still_claims_normal_authority(self):
        task, _ = self.start_go()
        self.server.drive_motion(task, task.accepted + .1, self.server.base)
        self.server.services.submit.assert_called_once_with(self.server.claim, task.authority_id, True, 0)

    def test_obstacle_requires_post_stop_measurement(self):
        self.check_blocked("HARD_STOP close obstacle", True, BaseGoResult.BLOCKED)

    def test_zero_output_without_measured_stop_is_not_blocked_result(self):
        self.check_blocked("HARD_STOP close obstacle", False, BaseGoResult.STOP_NOT_CONFIRMED)

    def test_stale_sensor_guard_failure_is_localization_unavailable(self):
        self.check_blocked("HARD_STOP SENSOR_STALE LIO", True, BaseGoResult.LOCALIZATION_UNAVAILABLE)

    def test_arrival_waits_for_pose_at_measured_stop_then_rechecks_tolerance(self):
        handle = self.handle(self.direct_goal())
        self.server.on_goal(handle, motion_kind=DIRECT)
        self.server.receive_events()
        task = self.server.task
        self.server.begin_stop(task, BaseGoResult.SUCCESS, "Ready for measured stop")
        pose = Odometry()
        pose.pose.pose = task.goal.local_target.pose
        pose.header.stamp = rospy.Time.from_sec(10.1)
        self.server.current_pose.return_value = pose
        self.now = rospy.Time.from_sec(10.25)
        self.measure_stop(10.2)
        self.server.confirm_stop(task, task.stop_deadline - .1)
        handle.set_succeeded.assert_not_called()
        handle.set_aborted.assert_not_called()
        pose.pose.pose = map_pose(.5, 0., 0.).pose
        pose.header.stamp = rospy.Time.from_sec(10.3)
        self.now = rospy.Time.from_sec(10.35)
        self.measure_stop(10.32)
        self.server.confirm_stop(task, task.stop_deadline - .1)
        handle.set_aborted.assert_not_called()
        self.assertEqual(task.retries, 1)
        self.assertEqual(task.goal.local_target.pose.position.x, .3)
        self.assertFalse(task.move_sent)
        self.assertIs(task, self.server.task)

    def test_stopped_map_retry_rechecks_departure_after_path_switch(self):
        server = self.server
        goal = NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE,
                                   local_target=map_pose(0., 0., 0.))
        handle = self.handle(goal)
        server.on_goal(handle)
        server.receive_events()
        task = server.task
        deadline = task.deadline
        task.start_heading_done = True
        server.begin_stop(task, NavigateToPointResult.NO_PATH, "No valid control after turn")
        self.now += rospy.Duration(.1)
        self.measure_stop(10.09)
        server.confirm_stop(task, task.stop_deadline - .1)
        self.assertIs(server.task, task)
        self.assertEqual(task.retries, 1)
        self.assertEqual(task.deadline, deadline)
        self.assertFalse(task.start_heading_done)
        self.assertIsNone(task.start_plan)
        server.move_base.start.assert_not_called()

    def test_retry_requires_measured_stop_and_is_bounded(self):
        server = self.server
        handle = self.handle(self.direct_goal())
        server.on_goal(handle, motion_kind=DIRECT)
        server.receive_events()
        task = server.task
        for attempt in range(4):
            server.begin_stop(task, BaseGoResult.NO_PATH, "temporary planner failure")
            server.confirm_stop(task, task.stop_deadline - .1)
            self.assertEqual(task.retries, attempt)
            self.now += rospy.Duration(.1)
            self.measure_stop(self.now.to_sec() - .01)
            server.confirm_stop(task, task.stop_deadline - .1)
            if attempt < 3:
                handle.set_aborted.assert_not_called()
                self.assertEqual(task.retries, attempt + 1)
        self.assertEqual(handle.set_aborted.call_args.args[0].code, BaseGoResult.NO_PATH)
        self.assertIsNone(server.task)

    def test_new_wgs84_goal_supersedes_direct_retry(self):
        server = self.server
        server.geo = Mock()
        old = self.handle(self.direct_goal())
        server.on_goal(old, motion_kind=DIRECT)
        server.receive_events()
        task = server.task
        server.begin_stop(task, BaseGoResult.NO_PATH, "temporary obstacle")
        self.now += rospy.Duration(.1)
        self.measure_stop(self.now.to_sec() - .01)
        server.confirm_stop(task, task.stop_deadline - .1)
        self.assertEqual(task.retries, 1)
        new = self.handle(NavigateToPointGoal(mode=NavigateToPointGoal.WGS84, latitude_deg=31.9))
        server.on_goal(new)
        server.receive_events()
        self.assertEqual(old.set_canceled.call_args.args[0].code, NavigateToPointResult.REPLACED)
        self.assertIs(server.task.handle, new)
        self.assertEqual(server.task.retries, 0)
        server.on_cancel(old, motion_kind=DIRECT)
        self.assertEqual(server.admitted_goal, server.task.owner)

    def test_slow_wgs84_validation_cannot_supersede_newer_received_direct_goal(self):
        server = self.server
        older = self.handle(NavigateToPointGoal(mode=NavigateToPointGoal.WGS84, latitude_deg=31.9))
        newer = self.handle(self.direct_goal())
        server.geo = Mock()
        server.geo.validate_site.side_effect = lambda *_args: server.on_goal(newer, motion_kind=DIRECT)
        server.on_goal(older)
        server.receive_events()
        self.assertIs(server.task.handle, newer)
        self.assertEqual(older.set_rejected.call_args.args[0].code, NavigateToPointResult.REPLACED)

    def test_cancel_target_stops_and_never_calls_hold(self):
        task, handle = self.start_go()
        self.server.on_cancel(handle, motion_kind=GO)
        velocity = self.server.velocity.publish.call_args.args[0]
        self.assertEqual(velocity.goal_id, task.authority_id)
        self.assertEqual(velocity.twist.linear.x, 0.)
        self.server.receive_events()
        self.now = rospy.Time.from_sec(10.2)
        self.measure_stop(10.1)
        self.server.confirm_stop(task, task.stop_deadline - .1)
        result = handle.set_canceled.call_args.args[0]
        self.assertEqual(result.code, BaseGoResult.CANCELED)
        self.assertTrue(result.stopped)
        self.server.claim.assert_not_called()

    def test_timeout_begins_stopping_even_while_base_feedback_is_missing(self):
        task, _ = self.start_go()
        self.server.base = None
        self.server.move(task, task.deadline)
        self.assertEqual(task.stop_code, BaseGoResult.TIMEOUT)

    def test_hold_interrupts_current_owner_without_overwriting_held_reason(self):
        task, handle = self.start_go()
        self.server.base.hold = True
        self.server.on_base(self.server.base)
        self.server.receive_events()
        self.now = rospy.Time.from_sec(10.2)
        self.measure_stop(10.1)
        self.server.confirm_stop(task, task.stop_deadline - .1)
        self.assertEqual(handle.set_aborted.call_args.args[0].code, BaseGoResult.HELD)

    def grant_motion(self, task):
        self.server.base.nav_goal_id = task.authority_id
        task.control_epoch = self.server.base.control_epoch
        task.grant = SimpleNamespace(done=True, error=None, value=NavigationAuthorityResponse(accepted=True))

    def map_sample(self, stamp, x):
        pose = Odometry()
        pose.header.stamp = rospy.Time.from_sec(stamp)
        pose.pose.pose = map_pose(x, 0., 0.).pose
        self.server.current_pose.return_value = pose

    def test_planned_arrival_correction_keeps_goal_authority_and_deadline(self):
        server = self.server
        handle = self.handle(NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE,
                                                local_target=map_pose(.30, 0., 0.)))
        server.on_goal(handle)
        server.receive_events()
        task = server.task
        self.grant_motion(task)
        task.target = task.goal.local_target
        target, accepted, deadline, authority = task.target, task.accepted, task.deadline, task.authority_id
        task.move_sent = True
        server.move_base.state.return_value = GoalStatus.SUCCEEDED, ''
        server.drive(task, accepted + 5., server.base)
        server.services.submit.assert_not_called()

        self.now = rospy.Time.from_sec(10.2)
        self.measure_stop(10.15)
        self.map_sample(10.10, .60)
        server.move(task, accepted + 5.2)
        self.assertTrue(task.settling)
        self.map_sample(10.18, .60)
        server.move(task, accepted + 5.3)
        self.assertFalse(task.settling)
        self.assertFalse(task.move_sent)
        self.assertIs(task.target, target)
        self.assertIs(task.handle, handle)
        self.assertEqual((task.accepted, task.deadline, task.authority_id), (accepted, deadline, authority))
        server.services.submit.assert_not_called()
        handle.set_aborted.assert_not_called()
        server.move_base.ready.return_value = False
        server.drive(task, accepted + 5.4, server.base)
        self.assertIsNone(task.stop_code)

    def test_base_go_overshoot_corrects_along_original_accepted_line(self):
        server = self.server
        task, handle = self.start_go()
        self.grant_motion(task)
        self.now = rospy.Time.from_sec(10.40)
        self.measure_stop(10.39, stopped=False)
        self.odom(10.38, 2.29)
        server.drive_motion(task, task.accepted + .4, server.base)
        self.assertTrue(task.settling)

        self.now = rospy.Time.from_sec(10.56)
        self.measure_stop(10.51)
        self.odom(10.55, 2.35)
        server.move(task, task.accepted + .56)
        self.assertFalse(task.settling)
        self.assertEqual(task.controller.start, (2., 0., 0.))
        self.assertGreater(task.controller.distance, 0.)
        self.assertLess(task.controller.command()[0], 0.)
        self.assertIs(task.handle, handle)
        server.services.submit.assert_not_called()

    def test_base_turn_correction_restarts_from_zero_angular_command(self):
        server = self.server
        handle = self.handle(BaseTurnGoal(angle_deg=15.))
        server.on_goal(handle, motion_kind=TURN)
        server.receive_events()
        task = server.task
        self.grant_motion(task)
        self.now = rospy.Time.from_sec(10.10)
        self.odom(10.08, 2., yaw=-.11)
        self.assertLess(task.controller.command()[1], 0.)
        self.now = rospy.Time.from_sec(10.30)
        self.measure_stop(10.28, stopped=False)
        self.odom(10.29, 2., yaw=-.26)
        server.drive_motion(task, task.accepted + .3, server.base)
        self.assertTrue(task.settling)

        self.now = rospy.Time.from_sec(10.46)
        self.measure_stop(10.41)
        self.odom(10.45, 2., yaw=-.35)
        server.move(task, task.accepted + .46)
        self.assertFalse(task.settling)
        self.assertAlmostEqual(task.controller.start[2], 0.)
        self.assertEqual(task.controller.angle, 15.)
        self.assertGreater(task.controller.command()[1], 0.)
        server.services.submit.assert_not_called()

    def start_direct_settle(self):
        server = self.server
        handle = self.handle(self.direct_goal())
        server.on_goal(handle, motion_kind=DIRECT)
        server.receive_events()
        task = server.task
        self.grant_motion(task)
        server.begin_settle(task, task.accepted + .1, server.base)
        return task, handle

    def test_direct_correction_stops_at_the_original_absolute_deadline(self):
        server = self.server
        task, handle = self.start_direct_settle()
        self.now = rospy.Time.from_sec(10.3)
        self.measure_stop(10.2)
        self.map_sample(10.25, .50)
        server.move(task, task.deadline)
        self.assertEqual(task.stop_code, BaseGoResult.TIMEOUT)
        server.services.submit.assert_called_once_with(server.claim, task.authority_id, False, task.control_epoch)
        self.assertTrue(all(command.args[0].twist.linear.x == 0.
                            for command in server.velocity.publish.call_args_list))
        handle.set_succeeded.assert_not_called()

    def test_late_outside_pose_cannot_restart_motion_after_settle_window(self):
        server = self.server
        task, _ = self.start_direct_settle()
        self.assertLess(task.stop_deadline, task.deadline)
        self.now = rospy.Time.from_sec(13.3)
        self.measure_stop(13.2)
        self.map_sample(13.25, .50)
        server.move(task, task.stop_deadline + .10)
        self.assertEqual(task.stop_code, BaseGoResult.NO_PATH)
        self.assertFalse(task.settling)
        server.services.submit.assert_called_once_with(server.claim, task.authority_id, False, task.control_epoch)

    def test_settle_window_expires_without_a_pose_at_the_measured_stop(self):
        server = self.server
        task, _ = self.start_direct_settle()
        self.now = rospy.Time.from_sec(13.3)
        self.measure_stop(13.2)
        self.map_sample(13.1, .30)
        server.move(task, task.stop_deadline)
        self.assertEqual(task.stop_code, BaseGoResult.LOCALIZATION_UNAVAILABLE)
        self.assertIn('Fresh pose at measured stop is unavailable', task.reason)
        server.services.submit.assert_called_once_with(server.claim, task.authority_id, False, task.control_epoch)

    def test_direct_correction_keeps_position_only_target(self):
        server = self.server
        task, handle = self.start_direct_settle()
        self.now = rospy.Time.from_sec(10.3)
        self.measure_stop(10.2)
        self.map_sample(10.25, .5)
        server.move(task, task.accepted + .3)
        self.assertFalse(task.settling)
        self.assertEqual(task.controller.target, (.3, 0.))
        self.assertGreater(abs(task.controller.command()[1]), 0.)
        self.assertIs(task.handle, handle)
        server.services.submit.assert_not_called()

    def test_guard_stop_while_settling_prevents_correction_after_it_clears(self):
        server = self.server
        task, _ = self.start_direct_settle()
        self.now = rospy.Time.from_sec(10.3)
        self.measure_stop(10.2)
        self.map_sample(10.25, .55)
        server.base.reason = 'HARD_STOP close obstacle'
        server.on_base(server.base)
        server.base.reason = ''
        server.move(task, task.accepted + .3)
        self.assertEqual(task.stop_code, BaseGoResult.BLOCKED)
        self.assertFalse(task.settling)


if __name__ == "__main__":
    unittest.main()
