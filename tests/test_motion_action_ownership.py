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
                    slots={"nav": (expires, (.20, 0.))},
                    select=Mock(side_effect=[("nav", (.20, 0.)), ("nav", (.19, 0.))]),
                )

                def guard_command(*_):
                    if owner_changes:
                        node.policy.goal_id = "new"
                    return (0., 0.), "HARD_STOP obstacle"

                node.guard = SimpleNamespace(motion=Mock(), command=guard_command)
                with patch.object(module.rospy.Time, "now", return_value=rospy.Time.from_sec(10.)), \
                        patch.object(module.time, "monotonic", side_effect=(9.98, 10.)):
                    node.tick()
                status = node.status_pub.publish.call_args.args[0]
                self.assertEqual(node.set_output.call_args.args[0], (0., 0.))
                self.assertEqual(status.reason.startswith("HARD_STOP"), not owner_changes)


class MotionActionOwnership(unittest.TestCase):
    def setUp(self):
        self.server = server = NavigationServer.__new__(NavigationServer)
        server.task = server.relative_task = server.admitted_goal = server.admitted_handle = None
        server.odom = server.pose = None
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
        server.return_limits = MotionLimits(dict(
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
        sample.pose.pose.orientation.z = math.sin(yaw / 2.)
        sample.pose.pose.orientation.w = math.cos(yaw / 2.)
        self.server.on_lio(sample)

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

    def approach_turn(self, direction):
        handle = self.handle(BaseTurnGoal(angle_deg=direction * 180.))
        self.server.on_goal(handle, motion_kind=TURN)
        self.server.receive_events()
        task = self.server.task
        task.grant = SimpleNamespace(done=True, error=None, value=SimpleNamespace(accepted=True))
        task.control_epoch = self.server.base.control_epoch
        self.server.base.nav_goal_id = task.authority_id
        self.feed_turn(9.9, 0., direction * 178., stopped=False)
        self.server.drive_motion(task, task.accepted + 8., self.server.base)
        return task, handle

    def feed_turn(self, start, old_angle, new_angle, *, stopped):
        steps = max(1, math.ceil(abs(new_angle - old_angle) / 3.))
        for step in range(1, steps + 1):
            stamp = start + step * .1
            angle = old_angle + (new_angle - old_angle) * step / steps
            self.now = rospy.Time.from_sec(stamp + .02)
            self.odom(stamp, 2., yaw=math.remainder(-math.radians(angle), math.tau))
        self.measure_stop(stamp - .01, stopped)
        self.server.local_grid.header.stamp = self.server.scan_stamp = self.now
        return stamp

    def test_clockwise_half_turn_settles_with_same_owner(self):
        self.check_half_turn(1.)

    def test_counterclockwise_half_turn_settles_with_same_owner(self):
        self.check_half_turn(-1.)

    def check_half_turn(self, direction):
        task, handle = self.approach_turn(direction)
        owner = task.owner
        self.server.services.submit.assert_not_called()
        self.assertEqual(self.server.velocity.publish.call_args.args[0].twist.angular.z, 0.)
        at = task.motion_stamp.to_sec()
        at = self.feed_turn(at, direction * 178., direction * 184., stopped=False)
        self.server.move(task, task.accepted + 8.4)
        self.assertEqual(self.server.velocity.publish.call_args.args[0].twist.angular.z, 0.)
        self.measure_stop(at - .01)
        self.server.move(task, task.accepted + 8.5)
        self.assertEqual(task.owner, owner)
        handle.set_succeeded.assert_not_called()
        handle.set_aborted.assert_not_called()
        at = self.feed_turn(at, direction * 184., direction * 184., stopped=True)
        self.server.move(task, task.accepted + 8.6)
        corrective = self.server.velocity.publish.call_args.args[0]
        self.assertEqual(corrective.goal_id, task.authority_id)
        self.assertGreater(direction * corrective.twist.angular.z, 0.)
        self.server.services.submit.assert_not_called()

        at = self.feed_turn(at, direction * 184., direction * 181., stopped=False)
        self.server.move(task, task.accepted + 9.)
        self.assertEqual(self.server.velocity.publish.call_args.args[0].twist.angular.z, 0.)
        self.server.services.submit.return_value = SimpleNamespace(
            done=True, error=None, value=SimpleNamespace(accepted=True))
        at = self.feed_turn(at, direction * 181., direction * 181., stopped=True)
        self.server.move(task, task.accepted + 9.1)
        self.server.services.submit.assert_called_once_with(
            self.server.claim, task.authority_id, False, task.control_epoch)
        self.server.base.nav_goal_id = ""
        self.feed_turn(at, direction * 181., direction * 181., stopped=True)
        self.server.move(task, task.accepted + 9.2)
        result = handle.set_succeeded.call_args.args[0]
        self.assertTrue(result.stop_valid and result.stopped)
        self.assertAlmostEqual(result.turned_deg, direction * 181.)
        self.assertLessEqual(abs(result.error_deg), 3.)

    def test_settle_needs_fresh_stopped_measurement_and_pose_before_release(self):
        task, handle = self.approach_turn(1.)
        at = task.motion_stamp.to_sec()
        # Observation during the original approach, even if marked stopped,
        # cannot be used as a stop after this goal's zero command.
        self.measure_stop(at)
        self.server.move(task, task.accepted + 8.2)
        self.assertTrue(task.settling)
        self.server.services.submit.assert_not_called()

        at = self.feed_turn(at, 178., 178., stopped=True)
        self.measure_stop(at + .01)
        self.server.move(task, task.accepted + 8.3)
        self.assertTrue(task.settling)
        # A new movement sample breaks the stop before the delayed pose arrives.
        self.measure_stop(at + .02, False)
        self.server.on_base(self.server.base)
        at = self.feed_turn(at, 178., 178., stopped=False)
        self.server.move(task, task.accepted + 8.4)
        self.server.services.submit.assert_not_called()
        handle.set_succeeded.assert_not_called()

        self.server.services.submit.return_value = SimpleNamespace(
            done=True, error=None, value=SimpleNamespace(accepted=True))
        at = self.feed_turn(at, 178., 178., stopped=True)
        # An already converged stop can be confirmed after the motion
        # deadline. No correction may be started beyond that deadline.
        self.server.move(task, task.deadline + .01)
        self.server.services.submit.assert_called_once()
        self.server.base.nav_goal_id = ""
        self.feed_turn(at, 178., 178., stopped=True)
        self.server.move(task, task.deadline + .02)
        self.assertEqual(handle.set_succeeded.call_args.args[0].code, BaseGoResult.SUCCESS)

    def test_settled_turn_outside_tolerance_cannot_correct_past_deadline(self):
        task, handle = self.approach_turn(1.)
        self.server.services.submit.return_value = SimpleNamespace(
            done=True, error=None, value=SimpleNamespace(accepted=True))
        at = self.feed_turn(task.motion_stamp.to_sec(), 178., 184., stopped=True)
        self.server.move(task, task.deadline + .01)
        self.assertEqual(self.server.velocity.publish.call_args.args[0].twist.angular.z, 0.)
        self.server.base.nav_goal_id = ""
        self.feed_turn(at, 184., 184., stopped=True)
        self.server.move(task, task.deadline + .02)
        result = handle.set_aborted.call_args.args[0]
        self.assertEqual(result.code, BaseGoResult.NO_PATH)
        self.assertTrue(result.stop_valid and result.stopped)
        self.assertAlmostEqual(result.error_deg, -4.)

    def test_cancel_and_busy_replacement_cannot_continue_a_settling_turn(self):
        task, handle = self.approach_turn(1.)
        successor = self.handle(BaseGoGoal(distance_m=.30, max_speed_mps=.1))
        self.server.on_goal(successor, motion_kind=GO)
        self.assertEqual(successor.set_rejected.call_args.args[0].code, BaseGoResult.BUSY)
        self.server.on_cancel(handle, motion_kind=TURN)
        self.server.services.submit.return_value = SimpleNamespace(
            done=True, error=None, value=SimpleNamespace(accepted=True))
        self.server.receive_events()
        self.server.base.nav_goal_id = ""
        self.feed_turn(task.motion_stamp.to_sec(), 178., 184., stopped=True)
        self.server.move(task, task.accepted + 8.5)
        self.assertTrue(all(call.args[0].twist.angular.z == 0.
                            for call in self.server.velocity.publish.call_args_list))
        result = handle.set_canceled.call_args.args[0]
        self.assertEqual(result.code, BaseGoResult.CANCELED)
        self.assertTrue(result.stop_valid and result.stopped)

    def test_hold_during_settle_prevents_correction_after_release(self):
        task, handle = self.approach_turn(1.)
        self.server.base.hold = True
        self.server.on_base(self.server.base)
        self.server.base.hold = False
        self.server.receive_events()
        self.server.base.nav_goal_id = ""
        self.feed_turn(task.motion_stamp.to_sec(), 178., 184., stopped=True)
        self.server.move(task, task.accepted + 8.5)
        result = handle.set_aborted.call_args.args[0]
        self.assertEqual(result.code, BaseGoResult.HELD)
        self.assertTrue(result.stop_valid and result.stopped)
        self.assertTrue(all(call.args[0].twist.angular.z == 0.
                            for call in self.server.velocity.publish.call_args_list))

    def test_relative_reserves_admission_and_freezes_origin_before_worker_activates(self):
        go = self.handle(BaseGoGoal(distance_m=.30, max_speed_mps=.1))
        turn = self.handle(BaseTurnGoal(angle_deg=45.))
        direct = self.handle(self.direct_goal())
        calibrate = self.handle(NavigateToPointGoal())
        self.server.on_goal(go, motion_kind=GO)
        self.odom(10., 2.04, seq=1)
        self.server.on_goal(turn, motion_kind=TURN)
        self.server.on_goal(direct, motion_kind=DIRECT)
        self.server.on_goal(calibrate, calibration=True)
        self.server.receive_events()
        task = self.server.task
        self.assertIs(task.handle, go)
        self.assertEqual(task.controller.start, (2., 0., 0.))
        self.assertAlmostEqual(task.controller.progress, .04)
        for handle in (turn, direct):
            self.assertEqual(handle.set_rejected.call_args.args[0].code, BaseGoResult.BUSY)
        self.assertEqual(calibrate.set_rejected.call_args.args[0].code, NavigateToPointResult.HELD)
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
        calibration = self.handle(NavigateToPointGoal())
        direct = self.handle(self.direct_goal())
        self.server.on_goal(calibration, calibration=True)
        self.server.receive_events()
        old = self.server.task
        old.grant = SimpleNamespace(done=False)
        self.server.on_goal(direct, motion_kind=DIRECT)
        self.server.on_cancel(calibration, calibration=True)
        self.server.receive_events()
        new = self.server.task
        self.assertNotEqual(old.authority_id, new.authority_id)
        self.assertEqual(old.goal_id, new.goal_id)
        self.assertEqual(calibration.set_canceled.call_args.args[0].code, BaseGoResult.REPLACED)
        self.assertFalse(calibration.set_canceled.call_args.args[0].stopped)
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
        result = handle.set_aborted.call_args.args[0]
        self.assertEqual(result.code, BaseGoResult.NO_PATH)
        self.assertTrue(result.stop_valid and result.stopped)
        self.assertAlmostEqual(result.position_error_m, .2)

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


if __name__ == "__main__":
    unittest.main()
