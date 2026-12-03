"""Test RTK calibration's shared motion and fresh-stop contract."""
from pathlib import Path
from queue import SimpleQueue
import sys
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
from nav_msgs.msg import OccupancyGrid
from slicer_interfaces.msg import NavigateToPointGoal, NavigateToPointResult, UgvStatus

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_navigation/scripts"))
from navigate_server import NavigationServer
from slicer_base.motion_guard import MotionLimits
from slicer_base.velocity_mux import VelocityMux, ZERO
from slicer_navigation.goal_ownership import GoalOwnership


class RtkCalibrationContract(unittest.TestCase):
    def setUp(self):
        self.server = NavigationServer.__new__(NavigationServer)
        self.server.task = self.server.pose = self.server.grid = None
        self.server.inbox = SimpleQueue()
        self.server.ownership = GoalOwnership()
        self.server.dispatch_lock = Lock()
        self.server.admitted_goal = None
        self.server.admitted_handle = self.server.relative_task = None
        self.server.default_timeout = 120.0
        self.server.stop_timeout = 3.0
        self.server.stop_freshness = 0.5
        self.server.return_min_clearance_m = .15
        self.server.move_base = Mock()
        self.server.services = Mock()
        self.server.velocity = Mock()
        self.server.last_disable = self.server.last_disable_args = None
        self.mux = VelocityMux(.4)
        self.mux.set_online(True, 9., 9.)
        self.server.claim = Mock(side_effect=self.authorize)
        self.server.services.submit.side_effect = self.submit_service
        self.server.geo = Mock(operational=True, ready=True, version=4)
        self.server.base = UgvStatus(base_online=True, stop_valid=True, stopped=True, velocity_valid=True,
                                     active_velocity_source="zero", control_epoch=self.mux.epoch)
        self.now = rospy.Time.from_sec(10.0)
        self.update_measurement(9.9)
        clock = patch("navigate_server.rospy.Time.now", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)

    def update_measurement(self, stamp):
        measurement = rospy.Time.from_sec(stamp)
        self.server.base.header.stamp = self.server.base.velocity.header.stamp = measurement

    def authorize(self, goal_id, enable, epoch):
        stamp = self.now.to_sec()
        accepted, reason = self.mux.authorize(goal_id, enable, epoch, stamp, stamp)
        return SimpleNamespace(accepted=accepted, reason=reason)

    def submit_service(self, operation, *args):
        if operation is self.server.claim:
            return SimpleNamespace(done=True, error=None, value=operation(*args))
        return Mock()

    def start_calibration(self, *, wgs84=False):
        handle = Mock()
        handle.get_goal_id.return_value = SimpleNamespace(id="calibration")
        handle.get_goal.return_value = (
            NavigateToPointGoal(mode=NavigateToPointGoal.WGS84) if wgs84 else NavigateToPointGoal()
        )
        self.server.on_goal(handle, calibration=not wgs84)
        self.server.receive_events()
        return self.server.task, handle

    def test_ready_alignment_is_reused_only_after_fresh_measured_stop(self):
        task, handle = self.start_calibration()
        self.server.move(task, task.accepted + 0.1)
        self.server.move(task, task.accepted + 0.2)
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        handle.set_succeeded.assert_not_called()

        self.now = rospy.Time.from_sec(10.2)
        self.update_measurement(10.1)
        self.server.base.nav_goal_id = "previous-navigation-goal"
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        handle.set_succeeded.assert_not_called()

        self.server.base.nav_goal_id = ""
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        result, _ = handle.set_succeeded.call_args.args
        self.assertEqual(result.code, NavigateToPointResult.SUCCESS)
        self.assertTrue(result.stop_valid and result.stopped)
        self.assertFalse(result.position_error_valid)
        self.server.geo.commit.assert_not_called()
        self.server.move_base.start.assert_not_called()
        self.server.velocity.publish.assert_not_called()

    def test_ready_alignment_cannot_succeed_while_zero_mission_owns_motion(self):
        self.assertTrue(self.mux.command("mission", ZERO, 10., 10., 10., 10.))
        task, handle = self.start_calibration()
        self.server.move(task, task.accepted + .1)
        self.server.move(task, task.accepted + .2)
        self.now = rospy.Time.from_sec(10.2)
        self.update_measurement(10.1)
        self.server.confirm_stop(task, task.stop_deadline - .1)

        result, _ = handle.set_aborted.call_args.args
        self.assertEqual(result.code, NavigateToPointResult.HELD)
        handle.set_succeeded.assert_not_called()
        self.server.velocity.publish.assert_not_called()

    def start_preparation_stop(self, *, wgs84=False):
        from slicer_navigation.rtk_return import OdomTrace

        task, handle = self.start_calibration(wgs84=wgs84)
        self.server.geo.ready = False
        self.server.geo.version = 0
        task.preparation = True
        self.server.return_pose = Mock(return_value=(self.now, (1.2, 0.0, 0.0)))
        task.preparation_trace = OdomTrace(rospy.Time.from_sec(8.0), (0.0, 0.0, 0.0))
        for step in range(1, 12):
            task.preparation_trace.record(rospy.Time.from_sec(8.0 + step * .18), (step * .1, 0.0, 0.0))
        self.server.geo.commit.side_effect = lambda _stopped: self.commit_alignment()
        self.server.begin_stop(task, NavigateToPointResult.SUCCESS, "Alignment candidate ready")
        self.now = rospy.Time.from_sec(10.2)
        self.server.return_pose.return_value = self.now, (1.2, 0.0, 0.0)
        self.update_measurement(10.1)
        return task, handle

    def start_return(self, *, wgs84=False):
        task, handle = self.start_preparation_stop(wgs84=wgs84)
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        handle.set_succeeded.assert_not_called()
        self.assertIsNotNone(task.return_path)
        self.assertEqual(task.return_path.min_clearance_m, self.server.return_min_clearance_m)
        return task, handle

    def lose_stop_during_pose_lookup(self, pose):
        self.server.base.stopped = False
        return self.now, pose

    def test_preparation_rechecks_measured_stop_before_commit(self):
        task, handle = self.start_preparation_stop()
        self.server.return_pose.side_effect = lambda: self.lose_stop_during_pose_lookup((1.2, 0.0, 0.0))
        self.server.confirm_stop(task, task.stop_deadline - .1)
        self.server.geo.commit.assert_not_called()
        self.assertIsNone(task.return_path)
        handle.set_succeeded.assert_not_called()

    def test_standalone_return_rechecks_measured_stop_before_success(self):
        task, handle = self.start_return()
        self.server.return_pose.side_effect = lambda: self.lose_stop_during_pose_lookup((.03, 0.0, 0.0))
        self.stop_at_start(task)
        self.assertIs(self.server.task, task)
        handle.set_succeeded.assert_not_called()
        self.server.return_pose.side_effect = None
        self.server.base.stopped = True
        self.server.confirm_stop(task, task.stop_deadline - .1)
        self.assertTrue(handle.set_succeeded.call_args.args[0].stopped)

    def test_first_wgs84_rechecks_measured_stop_before_resuming(self):
        task, _ = self.start_return(wgs84=True)
        self.server.return_pose.side_effect = lambda: self.lose_stop_during_pose_lookup((.03, 0.0, 0.0))
        self.stop_at_start(task)
        self.assertIsNotNone(task.return_path)
        self.assertEqual(task.return_path.min_clearance_m, self.server.return_min_clearance_m)
        self.server.move_base.refresh_costmaps.assert_not_called()

    def test_return_requires_pose_after_the_renewed_stop_boundary(self):
        task, handle = self.start_return()

        def resume_stop_during_pose_lookup():
            self.server.base.stopped = False
            self.server.on_base(self.server.base)
            self.update_measurement(10.36)
            self.server.base.stopped = True
            self.server.on_base(self.server.base)
            return rospy.Time.from_sec(10.34), (.03, 0.0, 0.0)

        self.server.return_pose.side_effect = resume_stop_during_pose_lookup
        self.stop_at_start(task)
        handle.set_succeeded.assert_not_called()
        self.assertEqual(task.stop_observed_at, rospy.Time.from_sec(10.36))
        self.server.return_pose.side_effect = None
        self.server.confirm_stop(task, task.stop_deadline - .1)
        self.assertTrue(handle.set_succeeded.call_args.args[0].stopped)

    def test_idempotent_calibration_rechecks_measured_stop_before_success(self):
        task, handle = self.start_calibration()
        self.server.move(task, task.accepted + .1)
        self.server.move(task, task.accepted + .2)
        self.now = rospy.Time.from_sec(10.2)
        self.update_measurement(10.1)
        confirm = self.server.confirm_calibration

        def lose_stop_before_confirmation(current):
            self.server.base.stopped = False
            confirm(current)

        with patch.object(self.server, "confirm_calibration", side_effect=lose_stop_before_confirmation):
            self.server.confirm_stop(task, task.stop_deadline - .1)
        self.assertIs(self.server.task, task)
        handle.set_succeeded.assert_not_called()

    def test_alignment_is_only_successful_after_return_and_fresh_stop(self):
        task, handle = self.start_return()
        self.server.begin_stop(task, NavigateToPointResult.SUCCESS, "Returned to the calibration start")
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        handle.set_succeeded.assert_not_called()

        self.stop_at_start(task)
        result, _ = handle.set_succeeded.call_args.args
        self.assertEqual(result.code, NavigateToPointResult.SUCCESS)
        self.assertTrue(result.stop_valid and result.stopped)

    def settle_return(self):
        task, handle = self.start_return()
        route = task.return_path
        for step in range(12, 0, -1):
            route.target((step * .1, 0., 0.))
        self.assertFalse(self.server.claim_motion(task, self.server.base))
        self.assertTrue(task.grant.value.accepted)
        self.server.base.nav_goal_id = task.authority_id
        self.server.begin_settle(task, task.accepted + 1., self.server.base)
        return task, handle

    def set_return_sample(self, pose):
        self.now += rospy.Duration(.2)
        self.server.return_pose.return_value = self.now, pose
        self.update_measurement(self.now.to_sec() - .1)
        grid = OccupancyGrid()
        grid.header.stamp = self.server.scan_stamp = self.now
        grid.info.resolution = .05
        grid.info.width = grid.info.height = 50
        grid.info.origin.position.x = grid.info.origin.position.y = -1.
        grid.info.origin.orientation.w = 1.
        grid.data = [0] * (50 * 50)
        self.server.local_grid = grid
        self.server.grid_after = rospy.Time()
        self.server.return_max = .1
        self.server.return_limits = MotionLimits(dict(
            max_linear_mps=.5, max_angular_rps=1., linear_acceleration_mps2=.5,
            angular_acceleration_rps2=.5, linear_braking_mps2=.5,
            footprint=[[-.165, -.16], [.115, -.16], [.115, .16], [-.165, .16]],
        ))

    def test_return_reapproaches_xy_under_same_owner(self):
        self.check_return_correction((.095, 0., 0.), axis="linear")

    def test_return_reapproaches_yaw_under_same_owner(self):
        self.check_return_correction((.04, 0., .20), axis="angular")

    def check_return_correction(self, pose, *, axis):
        task, handle = self.settle_return()
        authority = self.server.base.nav_goal_id
        original_deadline = task.deadline
        self.set_return_sample(pose)
        self.server.move(task, task.accepted + 1.1)
        handle.set_succeeded.assert_not_called()
        handle.set_aborted.assert_not_called()
        self.assertEqual(task.deadline, original_deadline)
        self.assertEqual(self.mux.goal_id, authority)
        self.server.move(task, task.accepted + 1.2)
        output = self.server.velocity.publish.call_args.args[0]
        self.assertEqual(output.goal_id, authority)
        twist = output.twist
        self.assertLess(twist.linear.x if axis == "linear" else twist.angular.z, 0.)
        self.assertIsNone(task.stop_call)

    def test_one_guard_frame_during_return_settle_is_terminal(self):
        task, handle = self.settle_return()
        self.set_return_sample((.04, 0., .20))
        prior_version = self.server.geo.version
        self.server.base.reason = "HARD_STOP obstacle"
        self.server.on_base(self.server.base)
        # The next 20 Hz zero output is quiet, before the action worker ticks.
        self.server.base.reason = ""
        self.server.on_base(self.server.base)
        self.server.move(task, task.accepted + 1.1)
        self.assertEqual(task.stop_code, NavigateToPointResult.NO_PATH)
        self.assertEqual(self.mux.goal_id, "")
        self.server.base.nav_goal_id = ""
        self.set_return_sample((.04, 0., .20))
        self.server.move(task, task.accepted + 1.2)
        result = handle.set_aborted.call_args.args[0]
        self.assertEqual(result.code, NavigateToPointResult.NO_PATH)
        self.assertIn("HARD_STOP obstacle", result.reason)
        self.assertIn(f"alignment version {prior_version}", result.reason)
        self.assertTrue(result.stop_valid and result.stopped)
        self.assertTrue(result.position_error_valid and result.yaw_error_valid)
        self.assertAlmostEqual(result.position_error_m, .04)
        self.assertAlmostEqual(result.yaw_error_rad, .20)
        self.assertTrue(all(call.args[0].twist.linear.x == call.args[0].twist.angular.z == 0.
                            for call in self.server.velocity.publish.call_args_list))
        self.assertEqual(self.server.geo.version, prior_version)
        self.server.geo.cancel_preparation.assert_not_called()

    def stop_at_start(self, task, x=0.03):
        self.server.begin_stop(task, NavigateToPointResult.SUCCESS, "Returned to the calibration start")
        self.now = rospy.Time.from_sec(10.4)
        self.server.return_pose.return_value = self.now, (x, 0.0, 0.0)
        self.update_measurement(10.3)
        self.server.confirm_stop(task, task.stop_deadline - 0.1)

    def assert_alignment_unavailable(self, handle):
        result, _ = handle.set_aborted.call_args.args
        self.assertEqual(result.code, NavigateToPointResult.LOCALIZATION_UNAVAILABLE)
        self.assertTrue(result.stop_valid and result.stopped)
        handle.set_succeeded.assert_not_called()
        self.server.geo.cancel_preparation.assert_not_called()

    def test_return_rejects_degraded_alignment(self):
        task, handle = self.start_return()
        self.server.geo.ready = False
        self.stop_at_start(task)
        self.assert_alignment_unavailable(handle)
        self.assertEqual(self.server.geo.version, task.alignment_version)

    def test_return_rejects_a_different_alignment_version(self):
        task, handle = self.start_return()
        self.server.geo.version += 1
        self.stop_at_start(task)
        self.assert_alignment_unavailable(handle)

    def test_first_wgs84_cannot_continue_after_return_with_degraded_alignment(self):
        task, handle = self.start_return(wgs84=True)
        self.server.geo.ready = False
        self.stop_at_start(task)
        self.assert_alignment_unavailable(handle)
        self.assertIsNone(self.server.task)
        self.server.geo.project.assert_not_called()

    def test_first_wgs84_continues_original_goal_with_unchanged_deadline(self):
        task, handle = self.start_return(wgs84=True)
        original_goal, deadline = task.goal, task.deadline
        self.stop_at_start(task)
        self.assertIs(self.server.task, task)
        self.assertIs(task.goal, original_goal)
        self.assertEqual(task.deadline, deadline)
        self.assertIsNone(task.return_path)
        self.server.services.submit.assert_called_with(self.server.move_base.refresh_costmaps, task.alignment_version)
        handle.set_succeeded.assert_not_called()

    def test_retry_after_failed_return_reuses_alignment_and_does_not_resume_return(self):
        task, handle = self.start_return()
        self.stop_at_start(task, x=.7)
        failed, _ = handle.set_aborted.call_args.args
        self.assertEqual(failed.code, NavigateToPointResult.NO_PATH)
        self.assertTrue(failed.position_error_valid and failed.yaw_error_valid)
        self.assertAlmostEqual(failed.position_error_m, .7)
        self.assertEqual(self.server.geo.version, task.alignment_version)
        self.server.geo.cancel_preparation.assert_not_called()

        retry, retry_handle = self.start_calibration()
        self.server.move(retry, retry.accepted + .1)
        self.server.move(retry, retry.accepted + .2)
        self.now = rospy.Time.from_sec(10.6)
        self.update_measurement(10.5)
        self.server.confirm_stop(retry, retry.stop_deadline - .1)
        result, _ = retry_handle.set_succeeded.call_args.args
        self.assertEqual(result.code, NavigateToPointResult.SUCCESS)
        self.assertIsNone(retry.return_path)
        self.server.geo.commit.assert_called_once_with(True)
        handle.set_succeeded.assert_not_called()

    def commit_alignment(self):
        self.server.geo.version = 1
        self.server.geo.ready = True
        return True

    def test_cancel_cuts_velocity_and_prevents_commit_before_worker_receives_cancel(self):
        task, handle = self.start_calibration()
        self.server.geo.ready = False
        self.server.geo.version = 0
        task.preparation = True
        self.server.begin_stop(task, NavigateToPointResult.SUCCESS, "Alignment candidate ready")
        self.now = rospy.Time.from_sec(10.2)
        self.update_measurement(10.1)

        self.server.on_cancel(handle, calibration=True)
        zero, = self.server.velocity.publish.call_args.args
        self.assertEqual(zero.goal_id, task.authority_id)
        self.assertEqual(zero.header.stamp, self.now)
        self.assertEqual(zero.twist.linear.x, 0.0)
        self.assertEqual(zero.twist.angular.z, 0.0)
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        self.server.geo.commit.assert_not_called()
        handle.set_succeeded.assert_not_called()

        self.server.receive_events()
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        handle.set_canceled.assert_not_called()
        self.now = rospy.Time.from_sec(10.4)
        self.update_measurement(10.3)
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        result, _ = handle.set_canceled.call_args.args
        self.assertEqual(result.code, NavigateToPointResult.CANCELED)
        self.assertTrue(result.stop_valid and result.stopped)


if __name__ == "__main__":
    unittest.main()
