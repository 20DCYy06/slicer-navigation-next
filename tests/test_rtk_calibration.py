"""Test RTK calibration's shared motion and fresh-stop contract."""
from pathlib import Path
from queue import SimpleQueue
import sys
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
from slicer_interfaces.msg import NavigateToPointGoal, NavigateToPointResult, UgvStatus

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_navigation/scripts"))
from navigate_server import NavigationServer
from slicer_navigation.goal_ownership import GoalOwnership


class RtkCalibrationContract(unittest.TestCase):
    def setUp(self):
        self.server = NavigationServer.__new__(NavigationServer)
        self.server.task = self.server.pose = None
        self.server.inbox = SimpleQueue()
        self.server.ownership = GoalOwnership()
        self.server.dispatch_lock = Lock()
        self.server.admitted_goal = None
        self.server.default_timeout = 120.0
        self.server.stop_timeout = 3.0
        self.server.stop_freshness = 0.5
        self.server.move_base = Mock()
        self.server.services = Mock()
        self.server.velocity = Mock()
        self.server.geo = Mock(operational=True, ready=True, version=4)
        self.server.base = UgvStatus(base_online=True, stop_valid=True, stopped=True, velocity_valid=True,
                                     active_velocity_source="zero")
        self.now = rospy.Time.from_sec(10.0)
        self.update_measurement(9.9)
        clock = patch("navigate_server.rospy.Time.now", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)

    def update_measurement(self, stamp):
        measurement = rospy.Time.from_sec(stamp)
        self.server.base.header.stamp = self.server.base.velocity.header.stamp = measurement

    def start_calibration(self):
        handle = Mock()
        handle.get_goal_id.return_value = SimpleNamespace(id="calibration")
        handle.get_goal.return_value = NavigateToPointGoal()
        self.server.on_goal(handle, calibration=True)
        self.server.receive_events()
        return self.server.task, handle

    def test_ready_alignment_is_reused_only_after_fresh_measured_stop(self):
        task, handle = self.start_calibration()
        self.server.move(task, task.accepted + 0.1)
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

    def test_alignment_is_only_successful_after_return_and_fresh_stop(self):
        from slicer_navigation.rtk_return import OdomTrace

        task, handle = self.start_calibration()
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

        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        handle.set_succeeded.assert_not_called()
        self.assertIsNotNone(task.return_path)

        self.server.begin_stop(task, NavigateToPointResult.SUCCESS, "Returned to the calibration start")
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        handle.set_succeeded.assert_not_called()

        self.now = rospy.Time.from_sec(10.4)
        self.server.return_pose.return_value = self.now, (0.03, 0.0, 0.0)
        self.update_measurement(10.3)
        self.server.confirm_stop(task, task.stop_deadline - 0.1)
        result, _ = handle.set_succeeded.call_args.args
        self.assertEqual(result.code, NavigateToPointResult.SUCCESS)
        self.assertTrue(result.stop_valid and result.stopped)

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
        self.assertEqual(zero.goal_id, "calibration")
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
