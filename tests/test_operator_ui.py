from pathlib import Path
import os
import sys
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from PyQt5 import QtWidgets
import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from slicer_interfaces.msg import (NavigateToPointActionFeedback, NavigateToPointActionResult, NavigateToPointFeedback,
                                   NavigateToPointGoal, NavigateToPointResult, UgvStatus)

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_operator_ui/scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/slicer_operator_ui/src"))
from operator_ui import Operator, grasp_result_text, map_coordinates, result_text, target


class OperatorResultTest(unittest.TestCase):
    def test_grasp_cancellation_preserves_recovery_message(self):
        result = SimpleNamespace(success=False, needs_release=True, message="抓取任务已取消")
        text = grasp_result_text(GoalStatus.PREEMPTED, result)
        self.assertIn("已取消", text)
        self.assertIn("需要释放或恢复", text)

    def test_missing_grasp_result_keeps_recovery_state_unknown(self):
        self.assertIn("终态未知", grasp_result_text(GoalStatus.LOST, None))

    def test_lost_action_without_result_does_not_claim_stop(self):
        text = result_text(GoalStatus.LOST, None)
        self.assertIn("未收到导航结果", text)
        self.assertIn("停稳未确认", text)

    def test_geographic_result_shows_valid_error_and_measured_stop(self):
        result = NavigateToPointResult(code=NavigateToPointResult.SUCCESS, stop_valid=True, stopped=True,
                                       position_error_valid=True, position_error_m=.13365, error_source="gnss_xy")
        text = result_text(GoalStatus.SUCCEEDED, result)
        self.assertIn("已停稳", text)
        self.assertIn("0.13 m (gnss_xy)", text)

    def test_external_takeover_can_report_measured_motion(self):
        result = NavigateToPointResult(code=NavigateToPointResult.HELD, stop_valid=True, stopped=False)
        self.assertIn("仍在运动", result_text(GoalStatus.ABORTED, result))

    def test_map_click_accepts_only_finite_map_coordinates(self):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x, pose.pose.position.y = 1.2, -2.1
        self.assertEqual((1.2, -2.1), map_coordinates(pose))
        pose.header.frame_id = "odom"
        with self.assertRaises(ValueError):
            map_coordinates(pose)
        pose.header.frame_id = "map"
        pose.pose.position.x = float("nan")
        with self.assertRaises(ValueError):
            map_coordinates(pose)

    def test_wgs84_edit_uses_decimal_degrees_and_requests_verification(self):
        goal, _ = target("WGS84", "22.30001", "114.20001", "", True)
        self.assertEqual((22.30001, 114.20001), (goal.latitude_deg, goal.longitude_deg))
        self.assertTrue(goal.require_geographic_verification)


class FakeGraspGoal(SimpleNamespace):
    PICK = 1
    RELEASE = 2


class OperatorTaskTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        self.time = rospy.Time(100)
        clock = patch.object(rospy.Time, "now", side_effect=lambda: self.time)
        clock.start()
        self.addCleanup(clock.stop)
        vision = patch.multiple("operator_ui", GraspAction=object(), GraspGoal=FakeGraspGoal)
        vision.start()
        self.addCleanup(vision.stop)
        with patch.object(Operator, "connect_ros"):
            self.ui = Operator()
        self.ui.timer.stop()
        self.ui.client = Mock()
        self.ui.grasp.client = Mock()
        self.ui.ros_ready = True
        self.ui.nav_server_stamp = self.time
        self.addCleanup(self.ui.close)
        self.status()

    def status(self, **fields):
        self.time += rospy.Duration(.05)
        self.ui.base = UgvStatus(base_online=True, velocity_valid=True,
                                 stop_valid=True, stopped=True, active_velocity_source="zero", **fields)
        self.ui.base.header.stamp = self.ui.base.velocity.header.stamp = self.time
        self.ui.drain_events()

    def projection(self, goal_id, x, *, version=0, valid=True, phase=NavigateToPointFeedback.NAVIGATING):
        self.time += rospy.Duration(.01)
        response = NavigateToPointActionFeedback()
        response.header.stamp = self.time
        response.status.goal_id.id = response.feedback.goal_id = goal_id
        response.status.status = GoalStatus.ACTIVE
        response.feedback.phase = phase
        response.feedback.projected_target_valid = valid
        response.feedback.transform_version = version
        pose = response.feedback.projected_target
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.orientation.w = 1.0
        self.ui.events.put(("other_feedback", response))
        self.ui.drain_events()

    def test_external_local_projection_waits_for_authoritative_goal(self):
        self.ui.preview_pub = Mock()
        self.projection("external", 5.0)
        self.ui.preview_pub.publish.assert_not_called()
        self.status(goal_id="external", nav_goal_id="mux-authority", phase=UgvStatus.NAVIGATING)
        self.assertEqual(self.ui.preview_pub.publish.call_args.args[0].pose.position.x, 5.0)
        self.ui.client.send_goal.assert_not_called()
        self.ui.client.cancel_goal.assert_not_called()

    def test_old_goal_feedback_and_result_do_not_replace_current_projection(self):
        self.ui.preview_pub = Mock()
        with patch.object(self.ui.map, "show_marker") as marker:
            self.status(goal_id="old", phase=UgvStatus.NAVIGATING)
            self.projection("old", 2.0)
            self.status(goal_id="new", phase=UgvStatus.NAVIGATING, last_goal_id="old", last_result_valid=True)
            self.projection("new", 7.0)
            for goal_id in ("old", "new"):
                terminal = NavigateToPointActionResult()
                terminal.header.stamp = self.time
                terminal.status.goal_id.id = goal_id
                terminal.status.status = GoalStatus.SUCCEEDED
                self.ui.events.put(("navigation_terminal", terminal))
                self.projection("old", 3.0)
                marker.assert_called_with(goal_id == "old")
            self.assertEqual(self.ui.preview_pub.publish.call_args.args[0].pose.position.x, 7.0)

    def test_active_geographic_projection_tracks_static_alignment_not_gnss_fix(self):
        self.ui.preview_pub = Mock()
        with patch.object(self.ui.map, "show_marker") as marker:
            self.status(goal_id="geo", phase=UgvStatus.NAVIGATING, transform_version=6,
                        alignment_state=UgvStatus.ALIGNMENT_DEGRADED)
            self.projection("geo", 3.0, version=6)
            marker.assert_called_with(True)
            self.status(goal_id="geo", phase=UgvStatus.NAVIGATING, transform_version=7,
                        alignment_state=UgvStatus.ALIGNMENT_READY)
            marker.assert_called_with(False)
            self.projection("geo", 3.0, version=6, phase=NavigateToPointFeedback.STOPPING)
            self.assertIn("正在停车", self.ui.details.text())
            marker.assert_called_with(False)
            self.projection("geo", 4.0, version=7)
            self.projection("geo", 8.0, version=6)
            marker.assert_called_with(True)
            self.assertEqual(self.ui.preview_pub.publish.call_args.args[0].pose.position.x, 4.0)
            self.projection("geo", 0.0, valid=False)
            marker.assert_called_with(False)

    def select(self):
        self.ui.fields[0].setText("1.25")
        self.ui.fields[1].setText("-0.1")
        self.assertTrue(self.ui.navigation_button.isEnabled())
        self.ui.client.send_goal.assert_not_called()

    def vision_ready(self):
        status = GoalStatusArray()
        status.header.stamp = self.time
        self.ui.events.put(("grasp_status", status))
        self.ui.drain_events()

    def test_sidebar_has_seven_primary_controls_in_requested_order(self):
        layout = self.ui.sidebar.widget().layout()
        labels = [layout.itemAt(i).widget().text() for i in range(layout.count())
                  if isinstance(layout.itemAt(i).widget(), QtWidgets.QPushButton)]
        self.assertEqual(labels, ["启动RTK", "启动雷达", "启动底盘", "启动导航", "启动空地通信节点", "配准", "录包"])

    def test_navigation_service_control_is_available_when_hold_is_active(self):
        with patch.object(self.ui.services, "executable", "/bin/true"):
            self.status(hold=True)
            self.assertTrue(self.ui.service_buttons["navigation"].isEnabled())
            self.assertFalse(self.ui.navigation_button.isEnabled())

    def test_navigation_toggles_from_start_to_cancel(self):
        self.select()
        button = self.ui.navigation_button
        self.assertFalse(button.property("running"))
        button.click()
        self.assertTrue(button.property("running"))
        self.ui.client.send_goal.assert_called_once()
        self.assertFalse(self.ui.client.send_goal.call_args.args[0].has_yaw)
        button.click()
        self.assertFalse(button.property("running"))
        self.ui.client.cancel_goal.assert_called_once_with()
        self.assertFalse(button.isEnabled())
        self.ui.client.send_goal.call_args.kwargs["done_cb"](GoalStatus.PREEMPTED, None)
        self.ui.drain_events()
        self.assertTrue(button.isEnabled())

    def test_field_service_buttons_offer_stop_and_restart_when_active(self):
        self.ui.services.executable = "/fake/service/launcher"
        self.ui.services._states.update(rtk="active", localization="active", base="active")
        self.ui.update_buttons()
        for role, label in (("rtk", "RTK"), ("localization", "雷达"), ("base", "底盘")):
            button = self.ui.service_buttons[role]
            menu = self.ui.service_menus[role]
            self.assertIn("等待数据" if role == "localization" else "运行中", button.text())
            with patch.object(menu, "popup") as popup:
                button.click()
                popup.assert_called_once()
            self.assertEqual([action.text() for action in menu.actions()], [f"停止{label}", f"重启{label}"])
            with patch.object(self.ui.services, "change_work") as request:
                for action, verb in zip(menu.actions(), ("stop", "restart")):
                    action.trigger()
                    request.assert_called_with(role, verb)
            if role == "localization":
                self.assertFalse(button.property("dot_ready"))
                self.ui.scan_stamp = self.ui.lio_stamp = self.time
                self.ui.update_buttons()
                self.assertTrue(button.property("dot_ready"))
                self.assertIn("运行中", button.text())
            self.ui.services._states[role] = "inactive"
            self.ui.update_buttons()
            self.assertEqual(button.text(), f"启动{label}")
            with patch.object(self.ui.services, "change_work") as request:
                button.click()
                request.assert_called_once_with(role, "start")

    def test_navigation_service_waiting_menu_and_stop_feedback(self):
        self.ui.services.executable = "/fake/service/launcher"
        self.ui.services._states["navigation"] = "active"
        self.ui.nav_server_stamp = rospy.Time()
        self.ui.update_buttons()
        button = self.ui.service_buttons["navigation"]
        self.assertEqual(button.text(), "导航 · 等待接口 ▾")
        menu = self.ui.service_menus["navigation"]
        with patch.object(menu, "popup") as popup:
            button.click()
            popup.assert_called_once()
        self.assertEqual([action.text() for action in menu.actions()], ["停止导航", "重启导航"])
        with patch.object(self.ui.services, "change_work") as request:
            menu.actions()[0].trigger()
            request.assert_called_once_with("navigation", "stop")

        self.ui.services.operation, self.ui.services.running_role = "stop", "navigation"
        self.ui.nav_server_stamp = self.time
        self.ui.update_buttons()
        self.assertEqual(button.text(), "导航 · 停止中…")
        self.assertFalse(button.isEnabled())
        self.assertEqual(self.ui.navigation_block, "导航服务正在切换")

    def test_navigation_button_resets_on_action_terminal(self):
        self.select()
        button = self.ui.navigation_button
        for terminal in (GoalStatus.SUCCEEDED, GoalStatus.ABORTED, GoalStatus.PREEMPTED):
            with self.subTest(terminal=terminal):
                button.click()
                self.assertTrue(button.property("running"))
                self.ui.client.send_goal.call_args.kwargs["done_cb"](terminal, None)
                self.ui.drain_events()
                self.assertFalse(button.property("running"))
                self.assertTrue(button.isEnabled())

    def calibration_ready(self):
        self.ui.calibration_client = Mock()
        status = GoalStatusArray()
        status.header.stamp = self.time
        self.ui.events.put(("calibration_status", status))
        self.ui.drain_events()
        buttons = [self.ui.calibration_button]
        return buttons[0]

    def test_calibration_starts_without_coordinates_and_returns_to_red_after_success(self):
        button = self.calibration_ready()
        self.assertIsNone(self.ui.preview)
        self.assertTrue(button.isEnabled())
        self.assertEqual(button.objectName(), "FieldToggle")
        self.assertFalse(button.property("running"))
        button.click()
        self.assertTrue(button.property("running"))
        self.ui.client.send_goal.assert_not_called()
        args, callbacks = self.ui.calibration_client.send_goal.call_args
        self.assertEqual(args, (NavigateToPointGoal(),))
        callbacks["feedback_cb"](NavigateToPointFeedback(phase=NavigateToPointFeedback.NAVIGATING,
                                                         reason="正在采集配准数据"))
        self.ui.drain_events()
        self.assertIn("正在采集配准数据", self.ui.calibration_text.text())
        callbacks["done_cb"](GoalStatus.SUCCEEDED, NavigateToPointResult(
            code=NavigateToPointResult.SUCCESS, stop_valid=True, stopped=True))
        self.ui.drain_events()
        self.assertIn("已配准", self.ui.calibration_text.text())
        self.assertIn("已停稳", self.ui.calibration_text.text())
        self.assertFalse(button.property("running"))
        self.assertTrue(button.isEnabled())

    def test_return_failure_remains_visible_outside_the_aligned_coordinate_readout(self):
        button = self.calibration_ready()
        button.click()
        self.status(alignment_state=UgvStatus.ALIGNMENT_READY, transform_version=2, wgs84_valid=True)
        callbacks = self.ui.calibration_client.send_goal.call_args.kwargs
        callbacks["done_cb"](GoalStatus.ABORTED, NavigateToPointResult(
            code=NavigateToPointResult.NO_PATH, reason="The reverse swept footprint is not observed clear",
            stop_valid=True, stopped=True))
        self.ui.drain_events()
        self.assertTrue(self.ui.calibration_text.isHidden())
        self.assertIn("The reverse swept footprint is not observed clear", self.ui.notice.text())
        self.assertNotIn("footprint", self.ui.rtk_pose.text())

    def test_calibration_cancel_turns_red_and_blocks_other_tasks_until_terminal(self):
        self.select()
        self.vision_ready()
        button = self.calibration_ready()
        button.click()
        self.assertFalse(self.ui.grasp.pick_button.isEnabled())
        self.ui.tabs.setCurrentIndex(0)
        self.assertFalse(self.ui.navigation_button.isEnabled())
        self.ui.tabs.setCurrentIndex(1)
        button.click()
        self.assertFalse(button.property("running"))
        self.assertFalse(button.isEnabled())
        self.ui.calibration_client.cancel_goal.assert_called_once_with()
        self.assertIn("等待停稳确认", self.ui.calibration_text.text())
        self.ui.tabs.setCurrentIndex(0)
        self.assertFalse(self.ui.navigation_button.isEnabled())
        self.assertFalse(self.ui.grasp.pick_button.isEnabled())
        callbacks = self.ui.calibration_client.send_goal.call_args.kwargs
        callbacks["done_cb"](GoalStatus.PREEMPTED, NavigateToPointResult(
            code=NavigateToPointResult.CANCELED, stop_valid=True, stopped=True))
        self.ui.drain_events()
        self.assertIn("已取消", self.ui.calibration_text.text())
        self.assertTrue(self.ui.navigation_button.isEnabled())
        self.assertTrue(self.ui.grasp.pick_button.isEnabled())

    def test_older_backend_disables_calibration_and_leaves_navigation_available(self):
        buttons = [self.ui.calibration_button]
        self.assertFalse(buttons[0].isEnabled())
        self.assertIn("接口未就绪", self.ui.calibration_text.text())
        self.ui.tabs.setCurrentIndex(0)
        self.select()
        self.ui.navigation_button.click()
        self.ui.client.send_goal.assert_called_once()

    def test_hold_and_window_close_cancel_calibration(self):
        for stop in (lambda: self.status(hold=True), self.ui.close):
            with self.subTest(stop=stop):
                self.status()
                button = self.calibration_ready()
                button.click()
                stop()
                self.assertFalse(button.property("running"))
                self.ui.calibration_client.cancel_goal.assert_called_once_with()
                self.ui.calibration_client.send_goal.call_args.kwargs["done_cb"](GoalStatus.PREEMPTED, None)
                self.ui.drain_events()

    def test_stop_work_cancels_calibration_before_stopping_units(self):
        button = self.calibration_ready()
        button.click()
        self.ui.services.stop_work = Mock(side_effect=self.ui.calibration_client.cancel_goal.assert_called_once_with)
        self.ui.services.stop_requested.emit()
        self.ui.services.stop_work.assert_called_once_with()
        self.assertFalse(button.property("running"))
        self.ui.services.navigation_stopped.emit()
        self.ui.drain_events()
        self.assertIn("停稳未确认", self.ui.calibration_text.text())
        self.assertFalse(button.isEnabled())

    def test_map_nav_goal_starts_directly_without_yaw(self):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.time
        pose.pose.position.x = 1.5
        pose.pose.orientation.z = 1.0
        self.ui.map_point(pose)
        self.ui.client.send_goal.assert_called_once()
        goal = self.ui.client.send_goal.call_args.args[0]
        self.assertFalse(goal.has_yaw)
        self.assertEqual(goal.local_target.pose.position.x, 1.5)

    def test_map_click_does_not_replace_an_active_ui_goal(self):
        self.select()
        self.ui.navigation_button.click()
        target = self.ui.preview
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.time
        pose.pose.position.x = 9.0
        self.ui.map_point(pose)
        self.ui.client.send_goal.assert_called_once()
        self.assertIs(self.ui.preview, target)

    def test_stale_map_goal_does_not_dispatch(self):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.time - rospy.Duration(2)
        self.ui.map_point(pose)
        self.ui.client.send_goal.assert_not_called()

    def test_manual_hold_blocks_tasks_without_a_departure_control(self):
        self.select()
        buttons = {widget.text() for widget in self.ui.findChildren(QtWidgets.QPushButton)}
        self.assertTrue({"发车", "停车", "解除驻车"}.isdisjoint(buttons))
        self.status(hold=True)
        self.assertFalse(self.ui.navigation_button.isEnabled())

    def test_stop_work_cancels_navigation_before_stopping_units(self):
        self.select()
        self.ui.navigation_button.click()
        self.ui.services.stop_work = Mock(side_effect=self.ui.client.cancel_goal.assert_called_once_with)
        self.ui.services.stop_requested.emit()
        self.ui.services.stop_work.assert_called_once_with()
        self.assertFalse(self.ui.navigation_button.property("running"))


    def test_pick_and_release_start_cancel_and_reset_independently(self):
        self.vision_ready()
        for button, other, command, terminal in (
            (self.ui.grasp.pick_button, self.ui.grasp.release_button, FakeGraspGoal.PICK, GoalStatus.PREEMPTED),
            (self.ui.grasp.release_button, self.ui.grasp.pick_button, FakeGraspGoal.RELEASE, GoalStatus.ABORTED),
        ):
            with self.subTest(command=command):
                self.ui.grasp.client.reset_mock()
                button.click()
                self.assertTrue(button.property("running"))
                self.assertFalse(other.isEnabled())
                self.assertEqual(self.ui.grasp.client.send_goal.call_args.args[0].command, command)
                if command == FakeGraspGoal.PICK:
                    button.click()
                    self.assertFalse(button.property("running"))
                    self.ui.grasp.client.cancel_goal.assert_called_once_with()
                self.ui.grasp.client.send_goal.call_args.kwargs["done_cb"](terminal, None)
                self.ui.drain_events()
                self.assertFalse(button.property("running"))
                self.assertTrue(other.isEnabled())

    def test_pick_starts_vision_and_cancel_drops_waiting_goal(self):
        self.ui.services.ensure_vision = Mock(return_value=True)
        self.ui.drain_events()
        button = self.ui.grasp.pick_button
        self.assertTrue(button.isEnabled())
        button.click()
        self.assertTrue(button.property("running"))
        self.ui.services.ensure_vision.assert_called_once_with()
        self.ui.grasp.client.send_goal.assert_not_called()
        button.click()
        self.assertFalse(button.property("running"))
        self.vision_ready()
        self.ui.grasp.client.send_goal.assert_not_called()

    def test_release_waits_for_vision_action_before_sending(self):
        self.ui.services.ensure_vision = Mock(return_value=True)
        self.ui.drain_events()
        button = self.ui.grasp.release_button
        self.assertTrue(button.isEnabled())
        button.click()
        self.assertTrue(button.property("running"))
        self.ui.grasp.client.send_goal.assert_not_called()
        goal_link = self.ui.grasp.client.action_client.pub_goal
        goal_link.get_num_connections.return_value = 0
        self.vision_ready()
        self.ui.grasp.client.send_goal.assert_not_called()
        goal_link.get_num_connections.return_value = 1
        self.ui.drain_events()
        self.ui.grasp.client.send_goal.assert_called_once()
        self.assertEqual(self.ui.grasp.client.send_goal.call_args.args[0].command, FakeGraspGoal.RELEASE)

    def test_stopping_navigation_discards_queued_old_action_status(self):
        self.select()
        queued = GoalStatusArray()
        queued.header.stamp = self.time
        self.ui.services.navigation_stopped.emit()
        self.ui.events.put(("navigation_status", queued))
        self.ui.drain_events()
        self.assertFalse(self.ui.navigation_button.isEnabled())

        self.time += rospy.Duration(.1)
        queued.header.stamp = self.time
        self.ui.events.put(("navigation_status", queued))
        self.ui.drain_events()
        self.assertTrue(self.ui.navigation_button.isEnabled())

    def test_aligned_rtk_readout_shows_current_and_active_goal_coordinates_only(self):
        self.status(alignment_state=UgvStatus.ALIGNMENT_READY, transform_version=2,
                    wgs84_valid=True, wgs84_latitude_deg=22.11, wgs84_longitude_deg=114.22,
                    geographic_reason="Receiver using assumed precision")
        self.assertTrue(self.ui.calibration_text.isHidden())
        self.assertTrue(self.ui.rtk_receiver.isHidden())
        self.assertEqual(self.ui.rtk_pose.text(),
                         "当前位置 · 22.11000000°, 114.22000000°\n导航目标 · —")
        goal, _ = target("WGS84", 22.33, 114.44, "", False)
        self.ui.send_navigation(goal)
        self.ui.drain_events()
        self.assertEqual(self.ui.rtk_pose.text(),
                         "当前位置 · 22.11000000°, 114.22000000°\n导航目标 · 22.33000000°, 114.44000000°")
        self.ui.client.send_goal.call_args.kwargs["done_cb"](GoalStatus.PREEMPTED, None)
        self.ui.drain_events()
        self.assertTrue(self.ui.rtk_pose.text().endswith("导航目标 · —"))

    def test_aligned_rtk_readout_converts_local_navigation_goal_for_display(self):
        self.waypoint_ready()
        self.select()
        with patch("operator_ui.Thread") as thread:
            self.ui.navigation_button.click()
        goal = self.ui.client.send_goal.call_args.args[0]
        self.assertEqual(goal.mode, NavigateToPointGoal.LOCAL_POSE)
        worker = thread.call_args.kwargs
        self.complete_conversion(worker, latitude=22.31, longitude=114.12)
        self.assertTrue(self.ui.rtk_pose.text().endswith("导航目标 · 22.31000000°, 114.12000000°"))
        self.status(alignment_state=UgvStatus.ALIGNMENT_READY, transform_version=3,
                    wgs84_valid=True)
        self.assertTrue(self.ui.rtk_pose.text().endswith("导航目标 · —"))

    def click_waypoint(self, x=7.5, y=-3.25, frame="map", stamp=None):
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = self.time if stamp is None else stamp
        pose.pose.position.x, pose.pose.position.y = x, y
        with patch("operator_ui.Thread") as thread:
            self.ui.events.put(("waypoint_point", pose))
            self.ui.drain_events()
        worker = thread.call_args.kwargs if thread.called else None
        return pose, worker

    def waypoint_ready(self):
        self.ui.map_to_wgs84 = Mock()
        self.status(alignment_state=UgvStatus.ALIGNMENT_READY, transform_version=2, wgs84_valid=True)

    def complete_conversion(self, worker, latitude=22.31, longitude=114.12, version=2):
        self.ui.map_to_wgs84.return_value = SimpleNamespace(
            success=True, reason="", latitude_deg=latitude, longitude_deg=longitude,
            transform_version=version,
        )
        worker["target"](*worker["args"])
        self.ui.drain_events()

    def test_waypoint_yes_sends_wgs84_for_clicked_point(self):
        self.select()
        selected = self.ui.preview
        self.waypoint_ready()
        pose, worker = self.click_waypoint()
        dialog = self.ui.waypoint.dialog
        yes = dialog.button(QtWidgets.QMessageBox.Yes)
        self.assertFalse(yes.isEnabled())
        self.ui.client.send_goal.assert_not_called()

        with patch("builtins.print") as terminal:
            self.complete_conversion(worker)
        self.ui.map_to_wgs84.assert_called_once_with(pose)
        self.assertIn("X 7.500 m，Y -3.250 m", self.ui.waypoint_text.text())
        self.assertIn("22.31000000", dialog.text())
        self.assertIn("114.12000000", dialog.text())
        terminal.assert_called_once()
        printed = terminal.call_args.args[0]
        self.assertIn("22.31000000", printed)
        self.assertIn("114.12000000", printed)
        self.assertTrue(terminal.call_args.kwargs.get("flush"))
        self.assertIs(self.ui.preview, selected)
        self.assertTrue(yes.isEnabled())
        self.ui.client.send_goal.assert_not_called()

        yes.click()
        self.ui.client.send_goal.assert_called_once()
        goal = self.ui.client.send_goal.call_args.args[0]
        self.assertEqual((goal.mode, goal.latitude_deg, goal.longitude_deg),
                         (NavigateToPointGoal.WGS84, 22.31, 114.12))
        self.assertFalse(goal.has_yaw)
        self.assertFalse(goal.has_altitude)

    def test_waypoint_no_sends_nothing_and_next_click_opens_confirmation(self):
        self.waypoint_ready()
        _, worker = self.click_waypoint()
        first_dialog = self.ui.waypoint.dialog
        first_dialog.button(QtWidgets.QMessageBox.No).click()
        self.complete_conversion(worker)
        self.ui.client.send_goal.assert_not_called()
        self.assertIsNone(self.ui.waypoint)

        _, worker = self.click_waypoint(x=6.0)
        second_dialog = self.ui.waypoint.dialog
        self.assertIsNot(first_dialog, second_dialog)
        with patch("builtins.print") as terminal:
            self.complete_conversion(worker)
            terminal.assert_called_once()
            second_dialog.button(QtWidgets.QMessageBox.No).click()
        self.ui.client.send_goal.assert_not_called()

    def test_waypoint_ignores_stale_click_and_wrong_frame(self):
        self.waypoint_ready()
        for frame, stamp in (("map", self.time - rospy.Duration(2)), ("odom", self.time)):
            with self.subTest(frame=frame, stamp=stamp):
                _, worker = self.click_waypoint(frame=frame, stamp=stamp)
                self.assertIsNone(worker)
                self.assertIsNone(self.ui.waypoint)
        self.ui.map_to_wgs84.assert_not_called()
        self.ui.client.send_goal.assert_not_called()

    def test_waypoint_disables_yes_if_alignment_changes_or_vehicle_is_busy(self):
        for fields in (dict(alignment_state=UgvStatus.ALIGNMENT_READY, transform_version=3, wgs84_valid=True),
                       dict(alignment_state=UgvStatus.ALIGNMENT_DEGRADED, transform_version=2),
                       dict(alignment_state=UgvStatus.ALIGNMENT_READY, transform_version=2, wgs84_valid=True,
                            goal_id="external")):
            with self.subTest(fields=fields):
                self.waypoint_ready()
                _, worker = self.click_waypoint()
                self.complete_conversion(worker)
                dialog = self.ui.waypoint.dialog
                yes = dialog.button(QtWidgets.QMessageBox.Yes)
                self.assertTrue(yes.isEnabled())
                self.status(**fields)
                self.assertFalse(yes.isEnabled())
                yes.click()
                self.ui.client.send_goal.assert_not_called()
                dialog.button(QtWidgets.QMessageBox.No).click()

    def test_superseded_waypoint_response_cannot_be_confirmed_for_new_click(self):
        self.waypoint_ready()
        _, first_worker = self.click_waypoint()
        _, second_worker = self.click_waypoint(x=6.0)
        dialog = self.ui.waypoint.dialog
        yes = dialog.button(QtWidgets.QMessageBox.Yes)
        self.complete_conversion(first_worker, latitude=42.0)
        self.assertFalse(yes.isEnabled())
        self.complete_conversion(second_worker, latitude=22.0)
        yes.click()
        self.ui.client.send_goal.assert_called_once()
        self.assertEqual(22.0, self.ui.client.send_goal.call_args.args[0].latitude_deg)

    def test_offline_base_status_shows_specific_c30d_device_reason(self):
        self.ui.base.base_online = False
        self.ui.base.reason = "C30D USB 未连接 · /dev/c30d"
        self.ui.drain_events()
        self.assertIn("/dev/c30d", self.ui.base_text.text())
        self.time += rospy.Duration(1)
        self.ui.drain_events()
        self.assertNotIn("/dev/c30d", self.ui.base_text.text())

    def test_sensor_status_expires_when_messages_stop(self):
        self.ui.events.put(("scan_stamp", self.time))
        self.ui.events.put(("lio_stamp", self.time))
        self.ui.drain_events()
        self.assertIn("就绪", self.ui.scan_text.text())

        self.time += rospy.Duration(2)
        self.ui.drain_events()
        self.assertIn("等待新数据", self.ui.scan_text.text())

    def test_rtk_readout_keeps_fixed_separate_from_fresh_corrections(self):
        fix = NavSatFix(status=NavSatStatus(status=NavSatStatus.STATUS_GBAS_FIX))
        fix.header.stamp = self.time
        usable = KeyValue(key="fresh_rtk_usable", value="false")
        quality = DiagnosticArray(status=[DiagnosticStatus(name="cup_gnss/receiver", values=[
            usable, KeyValue(key="fix_valid", value="true"), KeyValue(key="fix_type", value="RTK fixed"),
        ])])
        quality.header.stamp = self.time
        for event, msg in (("gnss", quality), ("sigma", quality), ("fix", fix)):
            self.ui.events.put((event, msg))
        self.ui.drain_events()
        self.assertIn("Fixed", self.ui.rtk_headline.text())
        self.assertIn("等待新鲜 RTK", self.ui.rtk_freshness.text())

        usable.value = "true"
        self.ui.drain_events()
        self.assertIn("新鲜 RTK 可用", self.ui.rtk_freshness.text())
