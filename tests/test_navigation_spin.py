"""Spin detection and reuse of the private stop, reverse and replan paths."""
from collections import deque
import math
from pathlib import Path
import sys
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from slicer_base.motion_guard import MotionLimits
from slicer_interfaces.msg import NavigateToPointFeedback as Feedback
from slicer_interfaces.msg import NavigateToPointGoal, NavigateToPointResult as Result, UgvStatus

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_navigation/scripts"))
from navigate_server import NavigationServer, Task, map_pose, observe_loop, observe_spin
from slicer_navigation.relative_motion import BaseGo


class SpinWatchTest(unittest.TestCase):
    def rotation(self, *, degrees_per_sample, distance=0.0, first=170):
        samples = deque()
        detected = []
        for i in range(51):
            yaw = math.remainder(math.radians(first + i * degrees_per_sample), math.tau)
            detected.append(observe_spin(samples, 10 + i / 10, (distance * i / 50, 0., yaw)))
        return detected

    def test_wrapped_spin_triggers_only_after_full_window(self):
        detections = self.rotation(degrees_per_sample=2.6)
        self.assertFalse(any(detections[:-1]))
        self.assertTrue(detections[-1])

    def test_no_trigger_while_advancing_or_turning_slowly(self):
        self.assertFalse(any(self.rotation(degrees_per_sample=2.6, distance=.40)))
        self.assertFalse(any(self.rotation(degrees_per_sample=1.2)))

    def test_moving_circle_is_detected_before_one_full_turn(self):
        samples = deque()
        for i in range(96):
            angle = i * .055
            pose = (.65 * math.cos(angle), .65 * math.sin(angle), angle)
            if observe_loop(samples, 10. + i / 10, pose):
                self.assertGreater(angle, math.radians(250))
                self.assertLess(angle, math.tau)
                break
        else:
            self.fail("The car circled without triggering replanning")

    def test_a_normal_hairpin_does_not_trigger_a_retry(self):
        samples = deque()
        for i in range(105):
            angle = min(math.pi, i * .045)
            pose = (.65 * math.cos(angle) - max(0, i - 70) * .04,
                    .65 * math.sin(angle), angle)
            self.assertFalse(observe_loop(samples, 10. + i / 10, pose))

    def test_gap_discards_preceding_turn(self):
        samples = deque()
        for i in range(49):
            observe_spin(samples, 10 + i / 10, (0., 0., i * .05))
        self.assertFalse(observe_spin(samples, 15.5, (0., 0., 2.5)))
        self.assertEqual(len(samples), 1)


class SpinRecoveryTest(unittest.TestCase):
    def setUp(self):
        self.server = server = NavigationServer.__new__(NavigationServer)
        self.task = task = Task(Mock(), 0., 120., "navigation", NavigateToPointGoal())
        server.admitted_goal = task.owner
        server.dispatch_lock = Lock()
        server.motion_limits = MotionLimits(dict(max_linear_mps=.8, max_angular_rps=1.,
            linear_acceleration_mps2=.45, angular_acceleration_rps2=1., linear_braking_mps2=.45,
            footprint=[[-.16, -.16], [.12, -.16], [.12, .16], [-.16, .16]]))
        server.footprint = server.motion_limits.footprint
        server.finish = Mock()
        server.begin_stop = Mock()
        self.stamp = rospy.Time.from_sec(10.)
        clock = patch("navigate_server.rospy.Time.now", return_value=self.stamp)
        clock.start()
        self.addCleanup(clock.stop)
        server.odom = (SimpleNamespace(stamp=self.stamp), (0., 0., 0.))
        server.scan_stamp = self.stamp
        grid = server.local_grid = OccupancyGrid()
        grid.header.frame_id, grid.header.stamp = "odom", self.stamp
        grid.info.resolution, grid.info.width, grid.info.height = .05, 40, 40
        grid.info.origin.position.x = grid.info.origin.position.y = -1.
        grid.info.origin.orientation.w = 1.
        grid.data = [0] * 1600

    def test_detected_spin_uses_measured_stop_and_tries_only_once(self):
        for i in range(51):
            stamp = rospy.Time.from_sec(5. + i / 10)
            self.server.odom = (SimpleNamespace(stamp=stamp), (0., 0., i * .05))
            with patch("navigate_server.rospy.Time.now", return_value=stamp):
                self.server.watch_tracking(self.task)
        args = self.server.begin_stop.call_args
        self.assertEqual(args.args[1], Result.SUCCESS)
        self.assertEqual(args.kwargs["after_stop"], self.server.start_spin_backup)
        self.server.begin_stop.reset_mock()
        self.task.spin_samples.clear()
        for i in range(51):
            stamp = rospy.Time.from_sec(5. + i / 10)
            self.server.odom = (SimpleNamespace(stamp=stamp), (0., 0., i * .05))
            with patch("navigate_server.rospy.Time.now", return_value=stamp):
                self.server.watch_tracking(self.task)
        self.assertEqual(self.server.begin_stop.call_args.args[1], Result.NO_PATH)

    def test_position_in_tolerance_allows_final_heading_alignment(self):
        self.task.goal.mode = NavigateToPointGoal.LOCAL_POSE
        self.task.goal.has_yaw = True
        self.task.target = map_pose(0., 0., math.pi)
        pose = Odometry()
        pose.pose.pose = map_pose(0., 0., 0.).pose
        self.server.current_pose = Mock(return_value=pose)
        for i in range(51):
            stamp = rospy.Time.from_sec(5. + i / 10)
            self.server.odom = (SimpleNamespace(stamp=stamp), (0., 0., i * .05))
            with patch("navigate_server.rospy.Time.now", return_value=stamp):
                self.server.watch_tracking(self.task)
        self.server.begin_stop.assert_not_called()

    def test_moving_circle_disarms_private_goal_to_replan_without_reverse(self):
        for i in range(96):
            angle = i * .055
            stamp = rospy.Time.from_sec(10. + i / 10)
            pose = (.65 * math.cos(angle), .65 * math.sin(angle), angle)
            self.server.odom = (SimpleNamespace(stamp=stamp), pose)
            with patch("navigate_server.rospy.Time.now", return_value=stamp):
                self.server.watch_tracking(self.task)
            if self.server.begin_stop.called:
                break
        args = self.server.begin_stop.call_args
        self.assertEqual(args.args[1], Result.NO_PATH)
        self.assertIn("circled", args.args[2])
        self.assertNotIn("after_stop", args.kwargs)

    def test_clear_rear_uses_bounded_reverse_and_preserves_public_goal(self):
        self.server.start_spin_backup(self.task, 20.)
        controller = self.task.controller
        self.assertIsInstance(controller, BaseGo)
        self.assertAlmostEqual(controller.distance, -.28)
        self.assertAlmostEqual(controller.command()[0], -.15)
        target = self.task.target = object()
        for i in range(1, 11):
            controller.observe(10. + i * .1, (-.027 * i, 0., 0.))
        self.server.motion_measurement = Mock(return_value=controller)
        self.task.move_sent = True
        self.task.stop_stamp = rospy.Time.from_sec(10.8)
        self.task.motion_stamp = rospy.Time.from_sec(11.)
        self.server.resume_after_spin_backup(self.task, 21.)
        self.assertIs(self.task.target, target)
        self.assertIsNone(self.task.controller)
        self.assertFalse(self.task.move_sent)
        self.assertEqual(self.task.replan_started, 21.)

    def test_backup_waits_for_measured_stop_and_revoked_authority(self):
        server, task = self.server, self.task
        task.phase, task.stop_code = Feedback.STOPPING, Result.SUCCESS
        task.after_stop = server.start_spin_backup
        task.stop_stamp = rospy.Time.from_sec(9.9)
        task.stop_deadline = 25.
        server.stop_freshness = .5
        server.base = UgvStatus(velocity_valid=True, stop_valid=True, stopped=True,
                                active_velocity_source="zero", nav_goal_id=task.authority_id)
        server.base.header.stamp = server.base.velocity.header.stamp = self.stamp
        server.confirm_stop(task, 20.)
        self.assertIsNone(task.controller)
        server.base.nav_goal_id = ""
        server.confirm_stop(task, 20.)
        self.assertIsInstance(task.controller, BaseGo)

    def test_occupied_or_unobserved_rear_aborts_without_reverse(self):
        for blocked in (100, -1):
            self.server.local_grid.data[20 * 40 + 13] = blocked
            self.server.start_spin_backup(self.task, 20.)
            self.assertIsNone(self.task.controller)
            self.assertEqual(self.server.finish.call_args.args[1], Result.NO_PATH)


if __name__ == "__main__":
    unittest.main()
