"""Keep georeferencing outside the navigation action's motion workflow."""
from pathlib import Path
from queue import SimpleQueue
import sys
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from slicer_interfaces.msg import NavigateToPointFeedback as Feedback
from slicer_interfaces.msg import NavigateToPointGoal as Goal, NavigateToPointResult as Result
from slicer_interfaces.msg import UgvStatus
from slicer_navigation.goal_ownership import GoalOwnership

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_navigation/scripts"))
from navigate_server import NavigationServer, map_pose


class GeographicNavigation(unittest.TestCase):
    def setUp(self):
        self.server = server = NavigationServer.__new__(NavigationServer)
        server.task = server.relative_task = server.admitted_goal = server.admitted_handle = None
        server.latest_navigation_at = float("-inf")
        server.inbox = SimpleQueue()
        server.ownership = GoalOwnership()
        server.dispatch_lock = Lock()
        server.startup_timeout = server.stop_timeout = 3.
        server.default_timeout = 120.
        server.stop_freshness = .5
        server.last_disable = server.last_disable_args = None
        server.move_base = Mock()
        server.claim = Mock()
        server.velocity = Mock()
        server.services = Mock()
        server.drive = Mock()
        server.geo = Mock(ready=False, version=0)
        self.stamp = rospy.Time.from_sec(10.)
        clock = patch("navigate_server.rospy.Time.now", side_effect=lambda: self.stamp)
        clock.start()
        self.addCleanup(clock.stop)
        server.base = UgvStatus(base_online=True, stop_valid=True, stopped=True, velocity_valid=True,
                                active_velocity_source="zero")
        server.base.header.stamp = server.base.velocity.header.stamp = server.scan_stamp = self.stamp
        server.pose = Odometry()
        server.pose.pose.pose = map_pose(0., 0., 0.).pose
        server.pose.header.stamp = server.lio_stamp = self.stamp
        server.grid = OccupancyGrid()
        server.grid.header.stamp = self.stamp
        server.grid.info.resolution = .1
        server.grid.info.width = server.grid.info.height = 100
        server.grid.info.origin.orientation.w = 1.

    @staticmethod
    def handle(goal, goal_id):
        handle = Mock()
        handle.get_goal_id.return_value = SimpleNamespace(id=goal_id)
        handle.get_goal.return_value = goal
        return handle

    def start_navigation(self, *, verify=False):
        goal = Goal(mode=Goal.WGS84, latitude_deg=0.2, longitude_deg=0.1,
                    require_geographic_verification=verify)
        handle = self.handle(goal, "geo")
        self.server.on_goal(handle)
        self.server.receive_events()
        return self.server.task

    def activate_reference(self, version=7):
        geo = self.server.geo
        geo.ready, geo.version = True, version
        geo.project.return_value = SimpleNamespace(x=2., y=1., transform_version=version)

    def test_calibration_rejection_cannot_alter_an_accepted_goal_or_publish_motion(self):
        task = self.start_navigation()
        calibration = self.handle(Goal(), "legacy")
        self.server.on_calibration_goal(calibration)
        self.server.receive_events()

        result, _ = calibration.set_rejected.call_args.args
        self.assertEqual(result.code, Result.INVALID_GOAL)
        self.assertIn("deprecated", result.reason.lower())
        calibration.set_accepted.assert_not_called()
        self.assertIs(self.server.task, task)
        self.assertEqual(self.server.admitted_goal, task.owner)
        self.server.velocity.publish.assert_not_called()
        self.server.move_base.cancel.assert_not_called()
        self.server.claim.assert_not_called()

    def test_unreferenced_wgs84_waits_without_motion_then_reports_unavailable(self):
        task = self.start_navigation()
        self.server.move(task, task.accepted + 0.5)
        self.assertIsNone(task.target)
        self.assertIsNone(task.stop_code)
        self.server.drive.assert_not_called()
        self.server.services.submit.assert_not_called()

        self.server.move(task, task.accepted + self.server.startup_timeout + 0.1)
        self.assertEqual(task.stop_code, Result.LOCALIZATION_UNAVAILABLE)
        self.assertEqual(task.phase, Feedback.STOPPING)
        self.server.drive.assert_not_called()
        self.server.velocity.publish.assert_not_called()

    def test_projected_wgs84_uses_same_target_through_temporary_gnss_loss(self):
        task = self.start_navigation()
        self.activate_reference()
        self.server.move(task, task.accepted + 1.)
        self.assertEqual((task.target.pose.position.x, task.target.pose.position.y), (2., 1.))
        accepted_target = task.target

        self.server.geo.ready = False
        self.server.move(task, task.accepted + 8.)

        self.assertIs(task.target, accepted_target)
        self.assertEqual(task.projected.transform_version, 7)
        self.assertIsNone(task.stop_code)
        self.assertEqual(self.server.drive.call_count, 2)
        self.server.geo.project.assert_called_once_with(0.2, 0.1, None)

    def test_genuinely_replaced_reference_cancels_projected_navigation(self):
        task = self.start_navigation()
        self.activate_reference()
        self.server.move(task, task.accepted + 1.)
        self.activate_reference(version=8)
        self.server.move(task, task.accepted + 1.5)

        self.assertEqual(task.phase, Feedback.STOPPING)
        self.assertEqual(task.stop_code, Result.LOCALIZATION_UNAVAILABLE)
        self.assertEqual(task.projected.transform_version, 7)
        self.server.geo.project.assert_called_once()

    def test_projection_whose_reference_changed_before_dispatch_waits(self):
        task = self.start_navigation()
        self.activate_reference(version=8)
        self.server.geo.project.return_value.transform_version = 7
        self.server.move(task, task.accepted + 1.)

        self.assertIsNone(task.target)
        self.assertIsNone(task.projected)
        self.server.drive.assert_not_called()

    def test_existing_stopped_fix_verification_uses_the_accepted_wgs84_goal(self):
        task = self.start_navigation(verify=True)
        self.activate_reference()
        self.server.move(task, task.accepted + 1.)
        task.phase = Feedback.VERIFYING
        task.approach_target = map_pose(1.55, 1., 0.)
        task.stop_stamp = self.stamp - rospy.Duration(.1)
        task.verify_deadline = task.accepted + 10.
        self.server.geo.verify.return_value = SimpleNamespace(valid=True, arrived=True, reason="verified", error_m=.06)
        self.server.move(task, task.accepted + 2.)

        self.server.geo.verify.assert_called_once_with(task.projected, task.stop_stamp.to_nsec(), .50)
        result, _ = task.handle.set_succeeded.call_args.args
        self.assertEqual(result.code, Result.SUCCESS)
        self.assertEqual(result.error_source, "gnss_xy")
        self.assertTrue(result.stop_valid and result.stopped)

    def test_stopped_fix_verification_times_out_during_persistent_gnss_loss(self):
        task = self.start_navigation(verify=True)
        self.activate_reference()
        self.server.move(task, task.accepted + 1.)
        task.phase = Feedback.VERIFYING
        task.stop_stamp = self.stamp - rospy.Duration(.1)
        task.verify_deadline = task.accepted + 5.
        self.server.geo.ready = False
        self.server.geo.verify.return_value = SimpleNamespace(valid=False, arrived=False, reason="No fresh RTK")
        self.server.move(task, task.accepted + 4.)
        task.handle.set_aborted.assert_not_called()

        self.server.move(task, task.verify_deadline)
        task.handle.set_aborted.assert_not_called()
        self.assertEqual(task.retries, 1)
        self.assertEqual(task.goal.mode, Goal.WGS84)
        self.assertEqual(task.phase, Feedback.PLANNING)
