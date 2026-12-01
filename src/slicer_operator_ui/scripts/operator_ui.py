#!/usr/bin/env python3
"""Direct field client for the public navigation and visual ROS interfaces."""

from collections import deque
from dataclasses import dataclass
import math
import os
from pathlib import Path
from queue import Empty, SimpleQueue
import signal
import subprocess
import sys
from threading import Thread
import time
from typing import Optional

from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from PyQt5 import QtCore, QtWidgets
import rospy
from sensor_msgs.msg import LaserScan, NavSatFix, NavSatStatus

from slicer_interfaces.msg import (
    NavigateToPointActionFeedback, NavigateToPointActionGoal, NavigateToPointActionResult,
    NavigateToPointFeedback as Feedback,
    NavigateToPointGoal as Goal, NavigateToPointResult as Result, UgvStatus,
)
from slicer_interfaces.srv import MapToWgs84
from slicer_air_ground_msgs.msg import V2State
from slicer_client import UgvClient, UgvClientError
from slicer_operator_ui.air_ground_control import AirGroundControl
from slicer_operator_ui.map_panel import MapPanel
from slicer_operator_ui.services import ServicePanel, VERBS, indicate_running

try:
    from slicer_visual_grasp.msg import GraspAction, GraspGoal
except ImportError:
    GraspAction = GraspGoal = None


FIELD_SERVICE_NAMES = {"rtk": "RTK", "localization": "雷达", "base": "底盘", "navigation": "导航"}


PHASES = {
    Feedback.IDLE: "待命", Feedback.PREPARING: "准备定位", Feedback.PLANNING: "规划路线",
    Feedback.NAVIGATING: "行驶中", Feedback.VERIFYING: "确认到点", Feedback.STOPPING: "正在停车",
}
CALIBRATION_PHASES = {
    Feedback.IDLE: "待命", Feedback.PREPARING: "准备配准", Feedback.PLANNING: "规划配准路径",
    Feedback.NAVIGATING: "正在配准", Feedback.VERIFYING: "确认配准", Feedback.STOPPING: "正在停车",
}
FIX = {0: "未知", 1: "单点", 2: "Float", 3: "Fixed"}
RECEIVER_FIX = {"single": "单点", "differential": "差分", "PPS": "PPS", "RTK float": "Float", "RTK fixed": "Fixed"}
RESULT_NAMES = {
    Result.SUCCESS: "已到达", Result.CANCELED: "已取消", Result.REPLACED: "已换目标",
    Result.INVALID_GOAL: "目标无效", Result.LOCALIZATION_UNAVAILABLE: "定位不可用",
    Result.ALIGNMENT_SPACE_INSUFFICIENT: "校准空间不足", Result.OUTSIDE_MAP: "目标超出地图",
    Result.NO_PATH: "找不到可走路线", Result.MANUAL_OVERRIDE: "已由手柄接管",
    Result.ESTOP: "已急停", Result.BASE_FAULT: "底盘故障", Result.TIMEOUT: "导航超时",
    Result.GEOGRAPHIC_VERIFICATION_FAILED: "未能确认到达", Result.STOP_NOT_CONFIRMED: "停稳未确认",
    Result.HELD: "已驻车",
}


def result_text(_action_status, result):
    if result is None:
        return "未收到导航结果 · 停稳未确认"
    stopped = stop_label(result.stop_valid, result.stopped)
    parts = [str(RESULT_NAMES.get(result.code, result.code))]
    if result.reason:
        parts.append(result.reason)
    parts.append(stopped)
    if result.position_error_valid:
        parts.append(f"位置误差 {result.position_error_m:.2f} m ({result.error_source})")
    return " · ".join(parts)


def calibration_result_text(state, result):
    if result is None:
        return "未收到配准结果 · 停稳未确认"
    if state == GoalStatus.SUCCEEDED and result.code == Result.SUCCESS:
        outcome = "已配准"
    elif result.code == Result.SUCCESS:
        outcome = "配准失败"
    else:
        outcome = RESULT_NAMES.get(result.code, "配准失败")
    return " · ".join(filter(None, (outcome, result.reason, stop_label(result.stop_valid, result.stopped))))


def grasp_result_text(state, result):
    if result is None or state == GoalStatus.LOST:
        return "视觉终态未知 · 请核对持物与停车状态"
    if state in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
        outcome = "已取消"
    elif state == GoalStatus.SUCCEEDED and result.success:
        outcome = "成功"
    else:
        outcome = "失败"
    recovery = "需要释放或恢复" if result.needs_release else "无需释放或恢复"
    return " · ".join(filter(None, (outcome, result.message, recovery)))


def fresh(stamp, limit=0.5):
    return not stamp.is_zero() and 0 <= (rospy.Time.now() - stamp).to_sec() <= limit


def action_transport_ready(client):
    if client is None:
        return False
    transport = client.action_client
    return all(link.get_num_connections() for link in (
        transport.pub_goal, transport.pub_cancel, transport.result_sub, transport.feedback_sub,
    ))


def target(mode, first, second, altitude, verify):
    coordinates = tuple(float(value) for value in (first, second))
    if not all(map(math.isfinite, coordinates)):
        raise ValueError("坐标必须为有限数值")
    goal = Goal()
    if mode == "本地 map":
        goal.mode = Goal.LOCAL_POSE
        goal.local_target.header.frame_id = "map"
        goal.local_target.pose.position.x, goal.local_target.pose.position.y = coordinates
        goal.local_target.pose.orientation.w = 1.0
        return goal, f"目标 X {coordinates[0]:.3f} m，Y {coordinates[1]:.3f} m"
    latitude, longitude = coordinates
    if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
        raise ValueError("纬度需在 ±90° 内，经度需在 ±180° 内")
    goal.mode = Goal.WGS84
    goal.latitude_deg, goal.longitude_deg = coordinates
    goal.require_geographic_verification = verify
    if altitude.strip():
        goal.altitude_ellipsoid_m = float(altitude)
        if not math.isfinite(goal.altitude_ellipsoid_m):
            raise ValueError("椭球高必须为有限数值")
        goal.has_altitude = True
    height = f"，高度 {goal.altitude_ellipsoid_m:.2f} m" if goal.has_altitude else ""
    return goal, f"目标 {latitude:.8f}°，{longitude:.8f}°{height}"


STYLE = """
QWidget { color: #e6f2f7; background: #16212d; font-size: 14px; }
QWidget#OperatorSidebar, QWidget#OperatorSidebarContent { background: #edf0f2; }
QScrollArea#LiveReadouts, QWidget#ReadoutCard { background: #182635; border-radius: 6px; }
QWidget#ReadoutCard QLabel { background: transparent; font-size: 13px; }
QLabel#RtkHeadline { background: transparent; color: #804b15; font-size: 16px; font-weight: 600; }
QLabel#RtkHeadline[tone="ok"] { color: #16654c; }
QLabel#RtkHeadline[tone="stop"] { color: #a02e45; }
QLabel#RtkFreshness, QLabel#OperatorNotice { background: transparent; color: #354b59; }
QLabel[muted="true"] { color: #a7c1d0; font-size: 13px; }
QLabel[tone="ok"] { color: #83e6b3; }
QLabel[tone="warn"] { color: #ffd488; }
QLabel[tone="stop"] { color: #ff9d9c; }
QPushButton, QComboBox, QLineEdit {
    min-height: 26px; padding: 0px 7px; border: 1px solid #395b70;
    border-radius: 4px; background: #203848;
}
QPushButton:hover, QPushButton:checked { background: #2d566d; }
QPushButton:disabled { background: #172630; color: #7d94a0; border-color: #293c47; }
QPushButton#FieldToggle {
    min-height: 35px; padding-left: 12px; text-align: left;
    font-weight: 600; background: #203848;
}
QPushButton#FieldToggle:hover { background: #2d566d; }
QPushButton#FieldToggle:disabled { background: #293846; color: #aabac4; }
QPushButton#TaskAction { background: #85283e; border-color: #b46576; font-weight: 600; }
QPushButton#TaskAction:hover { background: #a0344f; }
QPushButton#TaskAction:disabled { background: #592735; color: #d6aeb9; }
QPushButton#TaskAction[running="true"] { background: #157455; border-color: #62b797; color: #eafff6; }
QPushButton#TaskAction[running="true"]:hover { background: #1c8f69; }
QLineEdit:disabled, QCheckBox:disabled { color: #8499a4; }
QTabBar::tab { min-height: 26px; padding: 0px 12px; background: #1a2e3b; }
QTabBar::tab:selected { background: #2b4f62; border-bottom: 2px solid #82d5e9; }
QTabWidget::pane { border: 1px solid #395366; border-radius: 4px; }
QPlainTextEdit { background: #12242f; border: 1px solid #395366; color: #cae2ee; }
QWidget#ServicePanel, QLabel#WorkflowState, QLabel#WorkflowAircraft, QToolButton#ServiceDiagnostics {
    background: transparent; color: #354b59;
}
QPushButton#WorkflowAction, QPushButton#WorkflowStop {
    min-height: 22px; text-align: left; background: #542d3d; border-color: #745567;
}
QPushButton#WorkflowAction:hover, QPushButton#WorkflowStop:hover { background: #734052; }
QPushButton#WorkflowAction:disabled, QPushButton#WorkflowStop:disabled { background: #dce1e7; color: #526776; }
QLabel#WorkflowState[state="active"] { color: #16654c; }
QLabel#WorkflowState[state="activating"], QLabel#WorkflowState[state="deactivating"] { color: #804b15; }
QLabel#WorkflowState[state="failed"] { color: #a02e45; }
QWidget#TargetForm QComboBox, QWidget#TargetForm QLineEdit { min-height: 22px; }
QScrollBar:vertical { background: #263844; width: 8px; margin: 0; }
QScrollBar::handle:vertical { background: #8295a0; min-height: 18px; border-radius: 3px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: none; }
"""


def caption(label, value, tone=None):
    if label.text() != value:
        label.setText(value)
    if tone is not None and label.property("tone") != tone:
        label.setProperty("tone", tone)
        label.style().unpolish(label)
        label.style().polish(label)


def message(text=""):
    label = QtWidgets.QLabel(text, wordWrap=True)
    label.setTextFormat(QtCore.Qt.PlainText)
    return label


def button(label, callback, grid, row, column, span=1):
    widget = QtWidgets.QPushButton(label)
    widget.clicked.connect(callback)
    grid.addWidget(widget, row, column, 1, span)
    return widget


def task_running(widget, running):
    if widget.property("running") != running:
        widget.setProperty("running", running)
        widget.style().unpolish(widget)
        widget.style().polish(widget)


def stop_label(valid, stopped):
    if not valid:
        return "停稳未确认"
    return "已停稳" if stopped else "仍在运动"


def receiver_fields(array):
    for item in array.status:
        if item.name == "cup_gnss/receiver":
            return item.message, {entry.key: entry.value for entry in item.values}
    return "", {}


def value_text(value):
    return "—" if value in ("", None, "unknown") else str(value)


def map_coordinates(pose):
    x, y = pose.pose.position.x, pose.pose.position.y
    if pose.header.frame_id != "map" or not all(map(math.isfinite, (x, y))):
        raise ValueError("地图选点需要 map 坐标")
    return x, y


def progress_text(feedback, phases=PHASES):
    phase = phases.get(feedback.phase, "未知")
    distance = f" · 剩余 {feedback.remaining_distance_m:.2f} m" if feedback.remaining_distance_valid else ""
    return " · ".join(filter(None, (phase + distance, feedback.reason)))


class GraspPanel(QtWidgets.QWidget):
    busy_states = {GoalStatus.PENDING, GoalStatus.ACTIVE, GoalStatus.PREEMPTING, GoalStatus.RECALLING}

    def __init__(self, events, start_service):
        super().__init__()
        self.events = events
        self.start_service = start_service
        self.client = self.server_status = None
        self.selected_button = self.command = self.start_deadline = None
        self.cancel_pending = self.base_ready = False
        layout = QtWidgets.QGridLayout(self)
        self.state = message("等待视觉服务" if GraspAction else "视觉功能未安装")
        self.details = message()
        layout.addWidget(self.state, 0, 0, 1, 2)
        self.pick_button = button("抓取", lambda: self.toggle(self.pick_button, GraspGoal.PICK), layout, 1, 0)
        self.release_button = button("释放", lambda: self.toggle(self.release_button, GraspGoal.RELEASE), layout, 1, 1)
        for widget in (self.pick_button, self.release_button):
            widget.setObjectName("TaskAction")
            widget.setToolTip("点击开始，再次点击取消")
        layout.addWidget(self.details, 2, 0, 1, 2)
        layout.setRowStretch(3, 1)
        self.update_actions(False)

    def update_actions(self, base_ready):
        self.base_ready = base_ready
        if self.start_deadline is not None:
            if not base_ready:
                self.start_failed("车辆状态已变化，视觉动作未发送")
            elif self.available() and not self.server_busy():
                self.dispatch()
            elif time.monotonic() >= self.start_deadline:
                self.start_failed("视觉 Action 未就绪，请查看服务日志")
        self.refresh()

    def refresh(self):
        if GraspAction:
            if self.start_deadline is not None:
                caption(self.state, "等待视觉 Action")
            elif not self.available():
                caption(self.state, "视觉连接中断，结果待确认" if self.occupied() else "视觉服务未就绪")
            else:
                caption(self.state, "视觉动作执行中" if self.occupied() else "视觉待命")
        can_start = self.base_ready and self.client is not None and not self.occupied()
        for widget in (self.pick_button, self.release_button):
            running = widget is self.selected_button and not self.cancel_pending
            task_running(widget, running)
            widget.setEnabled(running or can_start)

    def available(self):
        return (self.server_status is not None and fresh(self.server_status.header.stamp, 1.0)
                and action_transport_ready(self.client))

    def server_busy(self):
        return self.available() and any(item.status in self.busy_states for item in self.server_status.status_list)

    def occupied(self):
        return self.selected_button is not None or self.server_busy()

    def toggle(self, widget, command):
        if widget is self.selected_button:
            self.cancel()
            return
        if not widget.isEnabled() or self.occupied():
            return
        self.selected_button, self.command = widget, command
        if self.available():
            self.dispatch()
        else:
            self.start_deadline = time.monotonic() + 15
            if self.start_service():
                caption(self.details, "正在启动视觉服务")
            else:
                self.start_failed("视觉服务无法启动，请查看服务诊断")
        self.refresh()

    def dispatch(self):
        self.start_deadline = None
        caption(self.details, "已发送视觉动作，等待结果")
        try:
            self.client.send_goal(GraspGoal(command=self.command),
                                  done_cb=lambda state, result: self.events.put(("grasp_result", (state, result))))
        except UgvClientError as error:
            self.reset()
            caption(self.details, str(error))

    def start_failed(self, reason):
        if self.start_deadline is not None:
            self.reset()
            caption(self.details, reason)
            self.refresh()

    def cancel(self):
        if self.start_deadline is not None:
            self.start_failed("已取消，视觉动作未发送")
        elif self.selected_button is not None and not self.cancel_pending:
            self.cancel_pending = True
            self.client.cancel_goal()
            caption(self.details, "已请求取消，等待视觉终态")
            self.refresh()

    def reset(self):
        self.selected_button = self.command = self.start_deadline = None
        self.cancel_pending = False

    def finish(self, state, result):
        self.reset()
        caption(self.details, grasp_result_text(state, result))
        self.refresh()


@dataclass
class WaypointConfirmation:
    dialog: QtWidgets.QMessageBox
    deadline: float
    goal: Optional[Goal] = None
    transform_version: int = 0
    error: str = ""


class Operator(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.events = SimpleQueue()
        self.client = None
        self.nav_server_stamp = rospy.Time()
        self.nav_stopped_at = rospy.Time()
        self.active = self.cancel_pending = self.closed = False
        self.calibration_client = self.calibration_status = self.calibration_goal = None
        self.calibration_cancel_pending = self.calibration_finished = False
        self.map_to_wgs84 = self.waypoint = None
        self.navigation_goal = self.navigation_coordinates = None
        self.observed_goal = None
        self.recent_navigation_goals = deque(maxlen=16)
        self.navigation_terminals = deque(maxlen=16)
        self.navigation_feedback = {}
        self.marker_feedback = None
        self.marker_tracks_navigation = False
        self.navigation_block = ""
        self.preview = None
        self.draft_description = ""
        self.preview_pub = None
        self.recorder = None
        self.saving_recording = False
        self.recording_active = False
        self.record_executable = os.environ.get("SLICER_RECORD_RUN")
        self.base = None
        self.gnss = self.sigma = self.fix = None
        self.scan_stamp = self.lio_stamp = rospy.Time()
        self.last_displayed_result = ""
        self.local_result = False
        self.record_path = ""
        self.ros_ready = self.rtk_ready = False
        self.build()
        self.timer = QtCore.QTimer(self, interval=100)
        self.timer.timeout.connect(self.drain_events)
        self.timer.start()
        Thread(target=self.connect_ros, daemon=True).start()

    def build(self):
        self.setWindowTitle("Slicer 现场操作")
        self.setStyleSheet(STYLE)
        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.map = MapPanel()
        self.map.close_requested.connect(self.close)
        layout.addWidget(self.map, 1)

        content = QtWidgets.QWidget(objectName="OperatorSidebarContent")
        self.sidebar = self.scroll_panel(content)
        self.sidebar.setObjectName("OperatorSidebar")
        layout.addWidget(self.sidebar)
        side = QtWidgets.QVBoxLayout(content)
        side.setContentsMargins(9, 7, 9, 7)
        side.setSpacing(5)
        self.build_readouts(side)

        self.tools = QtWidgets.QDialog(self, windowTitle="操作工具")
        self.tools.resize(370, 350)
        tools_layout = QtWidgets.QVBoxLayout(self.tools)
        self.tabs = QtWidgets.QTabWidget()
        tools_layout.addWidget(self.tabs)
        self.build_target_tab()

        rtk = QtWidgets.QWidget()
        readout = QtWidgets.QVBoxLayout(rtk)
        self.calibration_text = message("RTK 配准接口未就绪")
        readout.addWidget(self.rtk_freshness)
        self.rtk_receiver = message("等待读取接收机")
        readout.addWidget(self.rtk_receiver)
        readout.addWidget(self.calibration_text)
        readout.addStretch()
        self.tabs.addTab(self.scroll_panel(rtk), "RTK")
        self.grasp = GraspPanel(self.events, lambda: self.services.ensure_vision())
        self.tabs.addTab(self.scroll_panel(self.grasp), "抓取")

        self.services = ServicePanel(os.environ.get("SLICER_SERVICE_RUN"))
        self.services.stop_requested.connect(self.stop_services)
        self.services.navigation_stopped.connect(self.navigation_stopped)
        self.services.vision_start_failed.connect(self.grasp.start_failed)
        self.tabs.addTab(self.scroll_panel(self.services), "服务")

        self.notice = message()
        self.notice.setObjectName("OperatorNotice")
        self.record_text = message()
        self.record_text.setObjectName("OperatorNotice")
        self.record_text.hide()
        self.waypoint_text = self.notice
        self.service_buttons, self.service_menus = {}, {}
        for role, label in FIELD_SERVICE_NAMES.items():
            widget = self.field_button(
                side, f"启动{label}", lambda _checked, key=role: self.open_service_control(key))
            self.service_buttons[role] = widget
            menu = QtWidgets.QMenu(widget)
            menu.addAction(f"停止{label}", lambda _checked=False, key=role: self.services.change_work(key, "stop"))
            menu.addAction(f"重启{label}", lambda _checked=False, key=role: self.services.change_work(key, "restart"))
            self.service_menus[role] = menu
        air_ground_button = self.field_button(side, "启动空地通信节点", lambda: self.air_ground.toggle())
        self.air_ground = AirGroundControl(air_ground_button, self.events)
        self.calibration_button = self.field_button(side, "配准", self.toggle_calibration)
        self.record_button = self.field_button(side, "录包", self.record)
        side.addWidget(self.notice)
        side.addWidget(self.record_text)
        side.addStretch(1)

        self.services.command_failed.connect(lambda error: caption(self.notice, error, "stop"))
        self.services.enter()
        self.sidebar.setContextMenuPolicy(QtCore.Qt.CustomContextMenu)
        self.sidebar.customContextMenuRequested.connect(self.open_tools_menu)
        self.tabs.currentChanged.connect(self.update_buttons)
        self.mode_changed()
        self.resize(1280, 720)
        self.sidebar.setFixedWidth(self.sidebar_width())

    def sidebar_width(self):
        return max(284, self.width() // 4)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.sidebar.setFixedWidth(self.sidebar_width())

    @staticmethod
    def scroll_panel(content):
        scroll = QtWidgets.QScrollArea(widgetResizable=True)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setWidget(content)
        return scroll

    @staticmethod
    def field_button(sidebar, label, callback):
        widget = QtWidgets.QPushButton(label, objectName="FieldToggle")
        widget.clicked.connect(callback)
        indicate_running(widget, False)
        sidebar.addWidget(widget)
        return widget

    def open_service_control(self, role):
        if self.services.running(role):
            button = self.service_buttons[role]
            self.service_menus[role].popup(button.mapToGlobal(QtCore.QPoint(0, button.height())))
        else:
            self.services.toggle_work(role)

    def open_tools_menu(self, position):
        menu = QtWidgets.QMenu()
        for index, title in enumerate(("输入导航坐标", "RTK 详情", "抓取与释放", "服务诊断")):
            menu.addAction(title, lambda _checked=False, index=index: self.open_tools(index))
        menu.exec_(self.sidebar.viewport().mapToGlobal(position))

    def open_tools(self, index):
        self.tabs.setCurrentIndex(index)
        self.tools.show()
        self.tools.raise_()

    def build_readouts(self, sidebar):
        card = QtWidgets.QWidget(objectName="ReadoutCard")
        lines = QtWidgets.QVBoxLayout(card)
        lines.setContentsMargins(10, 9, 10, 9)
        lines.setSpacing(5)
        self.rtk_headline = message("RTK · — 颗")
        self.rtk_freshness = message()
        self.mission_text = message("任务 · 等待状态")
        self.scan_text = message("MID360 · 等待新数据")
        self.base_text = message("底盘 · 等待状态")
        self.rtk_pose = message("当前位置 · —\n导航目标 · —")
        for label in (self.rtk_headline, self.mission_text, self.scan_text, self.base_text, self.rtk_pose):
            lines.addWidget(label)
        sidebar.addWidget(card)

    def build_target_tab(self):
        nav = QtWidgets.QWidget(objectName="TargetForm")
        self.tabs.addTab(self.scroll_panel(nav), "导航")
        form = QtWidgets.QGridLayout(nav)
        form.setContentsMargins(6, 5, 6, 5)
        form.setSpacing(3)
        form.setColumnStretch(1, 1)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItem("地图坐标", "本地 map")
        self.mode.addItem("经纬度", "WGS84")
        form.addWidget(self.mode, 0, 0, 1, 2)
        self.fields, self.labels = [], []
        for index in range(3):
            label = message()
            value = QtWidgets.QLineEdit()
            value.setInputMethodHints(QtCore.Qt.ImhFormattedNumbersOnly)
            value.textChanged.connect(self.preview_goal)
            self.labels.append(label)
            self.fields.append(value)
            form.addWidget(label, index + 1, 0)
            form.addWidget(value, index + 1, 1)
        self.verify = QtWidgets.QCheckBox("到点后用 RTK 确认", checked=True)
        self.verify.toggled.connect(self.preview_goal)
        form.addWidget(self.verify, 4, 0, 1, 2)
        self.preview_text = message()
        form.addWidget(self.preview_text, 5, 0, 1, 2)
        self.drive_hint = message()
        self.drive_hint.setProperty("muted", True)
        form.addWidget(self.drive_hint, 6, 0, 1, 2)
        self.details = message()
        form.addWidget(self.details, 7, 0, 1, 2)
        self.navigation_button = button("导航", self.toggle_navigation, form, 8, 0, 2)
        self.navigation_button.setObjectName("TaskAction")
        self.navigation_button.setToolTip("导航到已选目标，再次点击取消")
        form.setRowStretch(9, 1)
        self.mode.currentIndexChanged.connect(self.mode_changed)

    def connect_ros(self):
        try:
            # The service panel remains available while the ROS Master is down.
            rospy.init_node("slicer_operator_ui", disable_signals=True)
            sdk = UgvClient(server_timeout=0., status_cb=lambda value: self.events.put(("status", value)))
            nav, calibration, grasp = sdk.navigation, sdk.calibration, sdk.grasp
            map_to_wgs84 = rospy.ServiceProxy("/ugv/map_to_wgs84", MapToWgs84)
            self.events.put(("ros", (nav, grasp, calibration, map_to_wgs84)))
            self.subscribers = []
            topics = [
                ("/air_ground/v2/state", V2State, "air_ground_state"),
                ("/ugv/navigate/status", GoalStatusArray, "navigation_status"),
                ("/ugv/navigate/goal", NavigateToPointActionGoal, "navigation_goal"),
                ("/ugv/navigate/result", NavigateToPointActionResult, "navigation_terminal"),
                ("/ugv/calibrate_rtk/status", GoalStatusArray, "calibration_status"),
                ("/ugv/navigate/feedback", NavigateToPointActionFeedback, "other_feedback"),
                ("/gnss/diagnostics", DiagnosticArray, "gnss"),
                ("/gnss/fix_quality", DiagnosticArray, "sigma"),
                ("/gnss/fix", NavSatFix, "fix"),
                ("~map_point", PoseStamped, "map_point"),
                ("~waypoint_point", PoseStamped, "waypoint_point"),
            ]
            if grasp is not None:
                topics.append(("/ugv/grasp/status", GoalStatusArray, "grasp_status"))
            for topic, cls, event in topics:
                subscription = rospy.Subscriber(topic, cls, lambda value, key=event: self.events.put((key, value)),
                                                queue_size=1)
                self.subscribers.append(subscription)
            for topic, cls, event in (("/scan", LaserScan, "scan_stamp"), ("/lio/odom", Odometry, "lio_stamp")):
                subscription = rospy.Subscriber(
                    topic, cls, lambda value, key=event: self.events.put((key, value.header.stamp)), queue_size=1
                )
                self.subscribers.append(subscription)
        except (OSError, rospy.ROSException) as error:
            self.events.put(("control", str(error)))

    def connect_map(self):
        self.preview_pub = rospy.Publisher("~target_preview", PoseStamped, queue_size=1, latch=True)
        try:
            self.map.connect_rviz(rospy.resolve_name("~map_point"), self.preview_pub.resolved_name,
                                  rospy.resolve_name("~waypoint_point"))
            if (self.preview is not None and self.preview.mode == Goal.LOCAL_POSE
                    and not self.active and not self.active_navigation_id()):
                self.publish_preview(self.preview.local_target)
        except (ImportError, OSError, RuntimeError) as error:
            caption(self.map.canvas, f"RViz 无法加载 · {error}")
        finally:
            # RViz initializes roscpp and can replace the process SIGINT handler.
            bind_exit_signals(QtWidgets.QApplication.instance())

    def update_buttons(self, *_args):
        drive_block = self.drive_blocked()
        stopping = self.services.stopping_work
        if self.base is not None and fresh(self.base.header.stamp) and self.base.hold:
            self.cancel_calibration()
        nav_change = self.services.pending_change("navigation")
        calibration_available = (not nav_change and self.calibration_status is not None
                                 and fresh(self.calibration_status.header.stamp, 1.0)
                                 and action_transport_ready(self.calibration_client))
        calibration_busy = calibration_available and any(
            item.status in GraspPanel.busy_states for item in self.calibration_status.status_list
        )
        calibrating = self.calibration_goal is not None
        stationary = self.stationary()
        self.grasp.update_actions(not (self.active or calibrating or calibration_busy or drive_block or stopping)
                                  and stationary)
        nav_available = not nav_change and fresh(self.nav_server_stamp, 1.0) and action_transport_ready(self.client)
        self.services.set_navigation_ready(nav_available)
        if nav_change:
            nav_block = "导航服务正在切换"
        elif not nav_available:
            nav_block = ("正在等待导航接口" if self.services.running("navigation")
                         else "请先点「启动导航」")
        elif stopping:
            nav_block = "正在停止作业"
        elif calibrating or calibration_busy:
            nav_block = "正在执行 RTK 配准"
        elif self.grasp.occupied() or (self.base and self.base.active_velocity_source == "mission"):
            nav_block = "视觉或其他任务正在用车"
        else:
            nav_block = drive_block
        running = self.active and not self.cancel_pending
        ready = self.tabs.currentIndex() == 0 and not self.active and self.preview is not None and not nav_block
        task_running(self.navigation_button, running)
        self.navigation_button.setEnabled(running or ready)
        caption(self.drive_hint, nav_block if not self.active else "")
        self.navigation_block = nav_block
        self.update_waypoint_dialog()

        if not calibration_available:
            calibration_block = "RTK 配准接口未就绪"
        elif stopping:
            calibration_block = "正在停止作业"
        elif calibration_busy:
            calibration_block = "正在执行 RTK 配准"
        elif self.active or self.grasp.occupied():
            calibration_block = "导航或视觉任务正在用车"
        else:
            calibration_block = drive_block or ("" if stationary else "等待车辆停稳")
        running = calibrating and not self.calibration_cancel_pending
        task_running(self.calibration_button, running)
        self.calibration_button.setEnabled(running or (not calibrating and not calibration_block))
        self.calibration_button.setToolTip("再次点击取消配准" if running else calibration_block)
        if not calibrating and not self.calibration_finished:
            caption(self.calibration_text, calibration_block or "等待开始配准")
        self.record_button.setEnabled(bool(self.record_executable and self.ros_ready and not self.saving_recording))
        indicate_running(self.calibration_button, calibrating)
        indicate_running(self.record_button, self.recording_active)
        base_ready = bool(self.base and fresh(self.base.header.stamp) and self.base.base_online)
        lidar_ready = fresh(self.scan_stamp, 1.0) and fresh(self.lio_stamp, 1.0)
        for role, ready in (("rtk", self.rtk_ready), ("localization", lidar_ready),
                            ("base", base_ready), ("navigation", nav_available)):
            widget = self.service_buttons[role]
            active = self.services.running(role)
            change = self.services.pending_change(role)
            enabled = bool(self.services.executable and not change and not self.services.stopping_work)
            indicate_running(widget, ready and active and not change)
            widget.setToolTip("点击选择停止或重启" if active else "点击启动")
            widget.setEnabled(enabled)
            name = FIELD_SERVICE_NAMES[role]
            if change:
                text = f"{name} · {VERBS[change]}中…"
            elif active:
                status = "运行中"
                if role == "localization" and not ready:
                    status = "等待数据"
                elif role == "navigation":
                    status = "已就绪" if ready else "等待接口"
                text = f"{name} · {status} ▾"
            else:
                text = f"启动{name}"
            caption(widget, text)


    def drive_blocked(self):
        base = self.base
        if base is None or not fresh(base.header.stamp):
            return "正在等车辆状态"
        if base.estop:
            return "车辆急停中"
        if not base.base_online:
            return "底盘未就绪"
        if base.hold:
            return "车端已驻车"
        if base.manual_override or base.active_velocity_source == "teleop":
            return "手柄正在接管"
        return ""

    def stationary(self):
        base = self.base
        return (base is not None and base.stop_valid and base.stopped and base.velocity_valid
                and fresh(base.velocity.header.stamp, .45) and base.active_velocity_source == "zero"
                and not (base.goal_id or base.nav_goal_id))

    def mode_changed(self, *_args):
        local = self.mode.currentIndex() == 0
        captions = ("X (m)", "Y (m)", "高度 (m)") if local else (
            "纬度 (°)", "经度 (°)", "椭球高 (m)"
        )
        for label, text in zip(self.labels, captions):
            caption(label, text)
        self.fields[2].setPlaceholderText("可选")
        self.labels[2].setVisible(not local)
        self.fields[2].setVisible(not local)
        self.verify.setVisible(not local)
        self.preview_goal()

    def preview_goal(self, *_args):
        self.preview = None
        show_draft = not (self.active or self.active_navigation_id() or self.marker_tracks_navigation)
        if show_draft:
            self.map.show_marker(False)
        values = [field.text() for field in self.fields]
        if all(value.strip() for value in values[:2]):
            try:
                self.preview, description = target(self.mode.currentData(), *values, self.verify.isChecked())
                if show_draft and self.preview.mode == Goal.LOCAL_POSE:
                    self.publish_preview(self.preview.local_target)
            except ValueError as error:
                description = str(error)
        else:
            description = ("用 2D Nav Goal 选点，或直接输入坐标" if self.mode.currentIndex() == 0
                           else "输入目标的纬度和经度")
        self.draft_description = description
        if show_draft:
            caption(self.preview_text, description)
        self.update_buttons()

    def map_point(self, pose):
        try:
            x, y = map_coordinates(pose)
        except ValueError as error:
            caption(self.notice, str(error))
            return
        if not fresh(pose.header.stamp, 1.0):
            caption(self.notice, "目标已过期，请重新选点")
            return
        if self.active or self.calibration_goal is not None:
            caption(self.notice, "等待当前导航结束后再选点" if self.active else "等待 RTK 配准结束后再选点")
            self.map.select_move()
            return
        self.tabs.setCurrentIndex(0)
        self.mode.setCurrentIndex(0)
        self.fields[0].setText(f"{x:.4f}")
        self.fields[1].setText(f"{y:.4f}")
        self.preview_goal()
        self.map.select_move()
        self.toggle_navigation()

    def waypoint_point(self, pose):
        try:
            x, y = map_coordinates(pose)
        except ValueError as error:
            caption(self.notice, str(error))
            return
        if not fresh(pose.header.stamp, 1.0):
            caption(self.notice, "Waypoint 已过期，请重新选点")
            return

        if self.waypoint is not None:
            self.waypoint.dialog.reject()
        coordinates = f"map X {x:.3f} m，Y {y:.3f} m"
        caption(self.notice, f"Waypoint · {coordinates}")

        dialog = QtWidgets.QMessageBox(self)
        dialog.setWindowTitle("确认 Waypoint")
        dialog.setTextFormat(QtCore.Qt.PlainText)
        dialog.setText(coordinates)
        dialog.setStandardButtons(QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No)
        dialog.button(QtWidgets.QMessageBox.Yes).setText("是，开始导航")
        dialog.button(QtWidgets.QMessageBox.No).setText("否")
        dialog.setDefaultButton(QtWidgets.QMessageBox.No)
        dialog.setEscapeButton(QtWidgets.QMessageBox.No)
        request = self.waypoint = WaypointConfirmation(dialog, time.monotonic() + 2.0)
        dialog.finished.connect(lambda answer: self.finish_waypoint(request, answer))
        if self.map_to_wgs84 is None:
            request.error = "坐标转换接口未就绪，请先启动导航"
        else:
            Thread(target=self.convert_waypoint, args=(request, pose), daemon=True).start()
        self.update_waypoint_dialog()
        dialog.open()

    def project_map_point(self, pose):
        try:
            return self.map_to_wgs84(pose), ""
        except (OSError, rospy.ROSException, rospy.ServiceException) as error:
            return None, f"坐标转换服务不可用 · {error}"

    def convert_waypoint(self, request, pose):
        response, error = self.project_map_point(pose)
        self.events.put(("waypoint_projection", (request, response, error)))

    def convert_navigation_target(self, goal, pose):
        response, _ = self.project_map_point(pose)
        if response is not None and response.success:
            self.events.put(("navigation_projection", (goal, response)))

    def receive_waypoint(self, request, response, error):
        if request is not self.waypoint or request.error or time.monotonic() >= request.deadline:
            return
        if response is None or not response.success:
            request.error = error if response is None else f"无法转换 Waypoint · {response.reason}"
            return
        try:
            request.goal, _ = target("WGS84", response.latitude_deg, response.longitude_deg, "",
                                     self.verify.isChecked())
        except ValueError as invalid:
            request.error = str(invalid)
            return
        request.transform_version = response.transform_version
        coordinates = (f"WGS84 纬度 {request.goal.latitude_deg:.8f}°，"
                       f"经度 {request.goal.longitude_deg:.8f}°")
        request.dialog.setText(coordinates)
        print(f"Waypoint · {coordinates}", flush=True)

    def waypoint_blocked(self, request):
        if request.error:
            return request.error
        if request.goal is None:
            return "正在读取此点的 WGS84 经纬度…"
        if self.active or (self.base and (self.base.goal_id or self.base.nav_goal_id)):
            return "等待当前导航结束后再选点"
        if self.navigation_block:
            return self.navigation_block
        if (not self.base.wgs84_valid or self.base.alignment_state != UgvStatus.ALIGNMENT_READY):
            return "等待新鲜 RTK 数据及有效配准"
        if self.base.transform_version != request.transform_version:
            return "RTK 配准版本已变化，请重新选点"
        return ""

    def update_waypoint_dialog(self):
        request = self.waypoint
        if request is None:
            return
        if request.goal is None and not request.error and time.monotonic() >= request.deadline:
            request.error = "坐标转换超时，请重新选点"
        blocked = self.waypoint_blocked(request)
        description = blocked or "导航到这个 Waypoint？"
        if request.dialog.informativeText() != description:
            request.dialog.setInformativeText(description)
        request.dialog.button(QtWidgets.QMessageBox.Yes).setEnabled(not blocked)

    def finish_waypoint(self, request, answer):
        request.dialog.deleteLater()
        if request is not self.waypoint:
            return
        self.waypoint = None
        if answer != QtWidgets.QMessageBox.Yes or self.closed:
            return
        self.update_buttons()
        blocked = self.waypoint_blocked(request)
        if blocked:
            caption(self.notice, blocked)
            return
        self.send_navigation(request.goal)

    def publish_preview(self, pose):
        if self.preview_pub is not None:
            marker = PoseStamped(header=pose.header, pose=pose.pose)
            self.preview_pub.publish(marker)
            self.map.show_marker(True)

    def active_navigation_id(self):
        status = self.base
        if (status is None or not fresh(status.header.stamp) or status.header.stamp <= self.nav_stopped_at
                or status.phase == UgvStatus.IDLE
                or status.goal_id in self.navigation_terminals
                or (status.last_result_valid and status.last_goal_id == status.goal_id)):
            return ""
        return status.goal_id

    def observe_navigation_feedback(self, message):
        goal_id = message.status.goal_id.id
        feedback = message.feedback
        if (not goal_id or feedback.goal_id != goal_id or not fresh(message.header.stamp)
                or message.header.stamp <= self.nav_stopped_at
                or message.status.status not in (GoalStatus.ACTIVE, GoalStatus.PREEMPTING)):
            return
        # Keep versions separately so an old projection cannot displace a current one.
        key = goal_id, feedback.transform_version
        previous = self.navigation_feedback.get(key)
        if previous is None or message.header.stamp >= previous.header.stamp:
            self.navigation_feedback[key] = message

    def update_navigation_display(self):
        goal_id = self.active_navigation_id()
        if self.observed_goal is not None and self.observed_goal.goal_id.id != goal_id:
            self.observed_goal = None
        if goal_id and self.observed_goal is None:
            self.observed_goal = next((goal for goal in reversed(self.recent_navigation_goals)
                                       if goal.goal_id.id == goal_id), None)
        self.navigation_feedback = {key: message for key, message in self.navigation_feedback.items()
                                    if fresh(message.header.stamp) and message.header.stamp > self.nav_stopped_at}
        if not (goal_id or self.active or self.marker_tracks_navigation):
            return
        self.marker_tracks_navigation = bool(goal_id or self.active)

        # A zero version is the server's local-map projection. A degraded GNSS fix
        # can leave the committed geographic transform available at the same version.
        status = self.base
        version = (status.transform_version if goal_id and status.alignment_state != UgvStatus.ALIGNMENT_UNAVAILABLE
                   else 0)
        mode = self.observed_goal.goal.mode if self.observed_goal is not None else None
        goal_messages = [message for (observed_id, _), message in self.navigation_feedback.items()
                         if observed_id == goal_id]
        latest = max(goal_messages, key=lambda value: value.header.stamp, default=None)
        if latest is not None:
            if not self.active:
                self.local_result = False
            caption(self.details, progress_text(latest.feedback))
        candidates = (message for message in goal_messages if message.feedback.transform_version in (0, version))
        message = max(candidates, key=lambda value: (value.header.stamp, not value.feedback.projected_target_valid),
                      default=None)
        pose = None
        if message is not None:
            feedback = message.feedback
            if (feedback.projected_target_valid
                    and (mode != Goal.WGS84 or feedback.transform_version != 0)
                    and (mode != Goal.LOCAL_POSE or feedback.transform_version == 0)):
                try:
                    x, y = map_coordinates(feedback.projected_target)
                    pose = feedback.projected_target
                    caption(self.preview_text, f"活动目标 · map ({x:.3f}, {y:.3f}) m · 变换 {feedback.transform_version}")
                except ValueError:
                    pass
        if pose is None:
            self.marker_feedback = None
            self.map.show_marker(False)
            if goal_id:
                caption(self.preview_text, "活动目标投影暂不可用")
            elif self.active:
                caption(self.preview_text, "等待导航反馈")
            else:
                caption(self.preview_text, self.draft_description)
        elif message is not self.marker_feedback and self.preview_pub is not None:
            self.publish_preview(pose)
            self.marker_feedback = message

    def toggle_navigation(self):
        if self.active:
            self.cancel()
            return
        self.update_buttons()
        if not self.navigation_button.isEnabled():
            return
        self.send_navigation(self.preview)

    def send_navigation(self, goal):
        self.active, self.cancel_pending = True, False
        self.local_result = False
        self.navigation_goal = goal
        self.navigation_coordinates = None
        if goal.mode == Goal.WGS84:
            self.navigation_coordinates = (goal.latitude_deg, goal.longitude_deg, None)
        elif self.map_to_wgs84 is not None and self.base and self.base.transform_version:
            pose = PoseStamped(pose=goal.local_target.pose)
            pose.header.frame_id = goal.local_target.header.frame_id
            pose.header.stamp = rospy.Time.now()
            Thread(target=self.convert_navigation_target, args=(goal, pose), daemon=True).start()
        try:
            self.client.send_goal(
                goal,
                done_cb=lambda state, result: self.events.put(("result", (goal, state, result))),
            )
        except UgvClientError as error:
            self.active = False
            self.navigation_goal = None
            caption(self.details, str(error))
            self.update_buttons()
            return
        caption(self.details, "已发送导航目标")
        self.update_buttons()

    def cancel(self):
        if self.active and not self.cancel_pending:
            self.cancel_pending = True
            self.client.cancel_goal()
            caption(self.details, "已请求取消，等待导航终态")
            self.update_buttons()

    def toggle_calibration(self):
        if self.calibration_goal is not None:
            self.cancel_calibration()
            self.update_buttons()
            return
        self.update_buttons()
        if not self.calibration_button.isEnabled():
            return
        goal = self.calibration_goal = Goal()
        self.calibration_finished = False
        try:
            self.calibration_client.send_goal(
                goal,
                done_cb=lambda state, result: self.events.put(("calibration_result", (goal, state, result))),
                feedback_cb=lambda value: self.events.put(("calibration_feedback", (goal, value))),
            )
        except UgvClientError as error:
            self.finish_calibration(str(error))
            self.update_buttons()
            return
        caption(self.calibration_text, "已请求开始配准")
        self.update_buttons()

    def cancel_calibration(self):
        if self.calibration_goal is not None and not self.calibration_cancel_pending:
            self.calibration_cancel_pending = True
            self.calibration_client.cancel_goal()
            task_running(self.calibration_button, False)
            self.calibration_button.setEnabled(False)
            caption(self.calibration_text, "已请求取消配准，等待停稳确认")

    def finish_calibration(self, description):
        self.calibration_goal = None
        self.calibration_cancel_pending = False
        self.calibration_finished = True
        caption(self.calibration_text, description)

    def stop_services(self):
        if self.waypoint is not None:
            self.waypoint.dialog.reject()
        self.cancel()
        self.cancel_calibration()
        self.grasp.cancel()
        self.services.stop_work()
        self.update_buttons()

    def navigation_stopped(self):
        if self.waypoint is not None:
            self.waypoint.dialog.reject()
        if self.ros_ready:
            self.nav_stopped_at = rospy.Time.now()
        self.nav_server_stamp = rospy.Time()
        self.calibration_status = None
        if self.calibration_goal is not None:
            self.events.put(("calibration_service_stopped", self.calibration_goal))
        self.update_buttons()

    def record(self):
        if self.recorder is not None:
            self.stop_record()
            self.saving_recording = True
            caption(self.record_text, "正在保存录包")
            return
        try:
            self.recorder = subprocess.Popen(
                [self.record_executable], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, start_new_session=True,
            )
        except OSError as error:
            caption(self.record_text, str(error))
            return
        caption(self.record_text, "正在启动录包")
        Thread(target=self.read_record_output, args=(self.recorder,), daemon=True).start()

    def stop_record(self):
        if self.recorder is not None and self.recorder.poll() is None:
            try:
                os.killpg(self.recorder.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def read_record_output(self, process):
        with process.stdout as stream:
            for line in stream:
                if line.startswith("/"):
                    self.events.put(("record_path", line.rstrip()))
                elif line.strip():
                    self.events.put(("record_line", line.strip()))
        self.events.put(("recorded", process.wait()))

    def show_rtk_positions(self, status):
        aligned = status is not None and bool(status.transform_version)
        self.rtk_receiver.setVisible(not aligned)
        self.calibration_text.setVisible(not aligned or self.calibration_goal is not None)
        current = target = "—"
        valid = status is not None and fresh(status.header.stamp)
        if valid and status.wgs84_valid:
            current = f"{status.wgs84_latitude_deg:.8f}°, {status.wgs84_longitude_deg:.8f}°"
        elif (self.fix and fresh(self.fix.header.stamp, 2.5)
              and self.fix.status.status != NavSatStatus.STATUS_NO_FIX
              and all(map(math.isfinite, (self.fix.latitude, self.fix.longitude)))):
            current = f"{self.fix.latitude:.8f}°, {self.fix.longitude:.8f}°"
        goal = self.observed_goal.goal if self.observed_goal is not None else None
        if (self.navigation_coordinates is not None
                and (not self.active_navigation_id() or goal == self.navigation_goal)):
            latitude, longitude, version = self.navigation_coordinates
            if version is None or (valid and version == status.transform_version):
                target = f"{latitude:.8f}°, {longitude:.8f}°"
        if valid and goal is not None and goal.mode == Goal.WGS84:
            target = f"{goal.latitude_deg:.8f}°, {goal.longitude_deg:.8f}°"
        caption(self.rtk_pose, f"当前位置 · {current}\n导航目标 · {target}")

    def show_status(self):
        self.show_rtk_positions(self.base)
        scan_ready = fresh(self.scan_stamp, 1.0)
        lio_ready = fresh(self.lio_stamp, 1.0)
        radar = "就绪" if scan_ready else "等待新数据"
        if scan_ready and not lio_ready:
            radar += " · 等待 LIO"
        caption(self.scan_text, f"MID360 · {radar}", "ok" if scan_ready else "warn")
        status = self.base
        if status is None or not fresh(status.header.stamp):
            caption(self.base_text, "底盘 · 状态未连接", "warn")
            caption(self.mission_text, "任务 · 等待状态", "warn")
            return
        if status.estop:
            base, tone = "急停", "stop"
        elif not status.base_online:
            base, tone = "离线", "stop"
        elif status.manual_override:
            base, tone = "人工接管", "warn"
        elif status.hold:
            base, tone = "驻车", "warn"
        else:
            base, tone = "在线", "ok"
        details = f"底盘 · {base} · {stop_label(status.stop_valid, status.stopped)}"
        if not status.base_online and status.reason:
            details += f" · {status.reason}"
        caption(self.base_text, details, tone)
        phase = ("配准" if self.calibration_goal is not None else PHASES.get(status.phase, "未知"))
        caption(self.mission_text, f"任务 · {phase}")
        if (not self.active and not self.local_result and status.last_result_valid and status.navigation_reason
                and status.last_goal_id != self.last_displayed_result):
            result = RESULT_NAMES.get(status.last_result_code, status.last_result_code)
            caption(self.notice, f"{result} · {status.navigation_reason}")
            self.last_displayed_result = status.last_goal_id

    def show_receiver(self):
        info, fields = receiver_fields(self.gnss) if self.gnss and fresh(self.gnss.header.stamp, 2.5) else ("", {})
        quality = {}
        if (self.sigma and self.fix and self.sigma.header.stamp == self.fix.header.stamp
                and fresh(self.fix.header.stamp, 2.5)):
            _, quality = receiver_fields(self.sigma)
        fix_type, tone = "等待数据", "warn"
        status = self.base
        valid = (status is not None and fresh(status.header.stamp) and status.gnss_valid
                 and fresh(status.gnss_stamp, 2.5))
        if valid:
            fix_type = FIX.get(status.gnss_fix_type, "未知")
        elif fields.get("fix_valid") == "true":
            fix_type = RECEIVER_FIX.get(fields.get("fix_type"), "未知")
        elif self.fix and fresh(self.fix.header.stamp, 2.5) and self.fix.status.status == NavSatStatus.STATUS_NO_FIX:
            fix_type, tone = "NO FIX", "stop"
        if fix_type == "Fixed":
            tone = "ok"
        caption(self.rtk_headline, f"RTK状态 · {fix_type}（卫星 {value_text(fields.get('satellites'))}）", tone)
        self.rtk_ready = fields.get("serial_connected") == "true" or bool(
            self.fix and fresh(self.fix.header.stamp, 2.5))
        usable = quality.get("fresh_rtk_usable") == "true"
        caption(self.rtk_freshness, "新鲜 RTK 可用  |  map" if usable else "等待新鲜 RTK  |  map")

        correction = fields.get("rtcm_serial_write_age_s")
        correction = f"{correction} s" if value_text(correction) != "—" else "—"
        ntrip = ("已连接" if fields.get("ntrip_connected") == "true"
                 else "未连接" if fields.get("ntrip_enabled") == "true" else "—")
        geodetic = "—"
        if self.fix and fresh(self.fix.header.stamp, 2.5) and self.fix.status.status != NavSatStatus.STATUS_NO_FIX:
            geodetic = f"{self.fix.latitude:.8f}°, {self.fix.longitude:.8f}°"
        sigma_e = value_text(quality.get("receiver_gst_lon_std_m"))
        sigma_n = value_text(quality.get("receiver_gst_lat_std_m"))
        caption(self.rtk_receiver, f"接收机 {info or '—'}\n"
                f"卫星 {value_text(fields.get('satellites'))} · HDOP {value_text(fields.get('hdop'))}\n"
                f"NTRIP {ntrip} · 差分 {correction}\n天线 WGS84 {geodetic}\n"
                f"同历元 GST 1σ  东 {sigma_e} m · 北 {sigma_n} m")

    def drain_events(self):
        while True:
            try:
                event, value = self.events.get_nowait()
            except Empty:
                break
            if event == "ros":
                self.client, self.grasp.client, self.calibration_client, self.map_to_wgs84 = value
                self.ros_ready = True
                caption(self.notice, "已连接车端")
                self.connect_map()
            elif event == "air_ground_state":
                self.air_ground.receive(value)
            elif event == "status":
                self.base = value
            elif event == "navigation_goal":
                self.recent_navigation_goals.append(value)
            elif event == "navigation_terminal":
                if fresh(value.header.stamp, 1.0) and value.header.stamp > self.nav_stopped_at:
                    self.navigation_terminals.append(value.status.goal_id.id)
            elif event == "navigation_status":
                if value.header.stamp > self.nav_stopped_at:
                    self.nav_server_stamp = value.header.stamp
            elif event == "calibration_status":
                if value.header.stamp > self.nav_stopped_at:
                    self.calibration_status = value
            elif event in ("gnss", "sigma", "fix", "scan_stamp", "lio_stamp"):
                setattr(self, event, value)
            elif event == "map_point":
                self.map_point(value)
            elif event == "waypoint_point":
                self.waypoint_point(value)
            elif event == "waypoint_projection":
                self.receive_waypoint(*value)
            elif event == "navigation_projection":
                goal, response = value
                if goal is self.navigation_goal:
                    self.navigation_coordinates = (response.latitude_deg, response.longitude_deg,
                                                   response.transform_version)
            elif event == "other_feedback":
                self.observe_navigation_feedback(value)
            elif event == "result":
                goal, state, result = value
                if goal is not self.navigation_goal:
                    continue
                self.active = self.cancel_pending = False
                self.navigation_goal = self.navigation_coordinates = None
                self.local_result = True
                caption(self.details, result_text(state, result))
                caption(self.notice, result_text(state, result))
                if self.base is not None:
                    self.last_displayed_result = self.base.last_goal_id
            elif event == "calibration_feedback":
                goal, feedback = value
                if goal is self.calibration_goal and not self.calibration_cancel_pending:
                    if feedback.phase == Feedback.PREPARING and feedback.remaining_distance_valid:
                        caption(self.calibration_text,
                                f"正在原路倒车 · 剩余 {feedback.remaining_distance_m:.2f} m")
                    else:
                        caption(self.calibration_text, progress_text(feedback, CALIBRATION_PHASES))
            elif event == "calibration_result":
                goal, state, result = value
                if goal is self.calibration_goal:
                    description = calibration_result_text(state, result)
                    self.finish_calibration(description)
                    caption(self.notice, f"配准 · {description}")
            elif event == "calibration_service_stopped":
                if value is self.calibration_goal:
                    self.finish_calibration("导航服务已停止 · 停稳未确认")
            elif event == "grasp_status":
                self.grasp.server_status = value
            elif event == "grasp_result":
                self.grasp.finish(*value)
            elif event == "control":
                caption(self.notice, value)
            elif event == "record_path":
                self.record_path = value
                caption(self.record_text, f"正在启动录包 · {value}")
            elif event == "record_line" and not self.record_path:
                caption(self.record_text, value)
            elif event == "recorded":
                self.recorder = None
                self.saving_recording = False
                self.recording_active = False
                saved = self.record_path and any(Path(self.record_path).glob("*.bag"))
                if value in (0, -signal.SIGINT, 130):
                    result = "录包已结束" if saved else "录包未生成"
                else:
                    result = f"录包退出码 {value}"
                caption(self.record_text, " · ".join(filter(None, (result, self.record_path))))
                self.record_path = ""
        if (self.record_path and not self.recording_active and not self.saving_recording
                and any(Path(self.record_path).glob("*.bag.active"))):
            self.recording_active = True
            caption(self.record_text, f"正在录包 · {self.record_path}")
        self.record_text.setVisible(bool(self.record_text.text()))
        self.update_navigation_display()
        self.show_status()
        self.show_receiver()
        self.map.update_satellite(self.base, self.map_to_wgs84)
        self.air_ground.refresh()
        self.update_buttons()
        if rospy.is_shutdown():
            QtWidgets.QApplication.quit()

    def shutdown(self):
        if self.closed:
            return
        self.closed = True
        self.timer.stop()
        self.air_ground.close()
        if self.waypoint is not None:
            self.waypoint.dialog.reject()
        self.cancel()
        self.cancel_calibration()
        self.grasp.cancel()
        self.stop_record()
        self.map.close_map()

    def closeEvent(self, event):
        if self.services.stopping_work or self.services.operation in ("start", "stop", "restart"):
            event.ignore()
            return
        self.shutdown()
        event.accept()


def bind_exit_signals(app):
    signal.signal(signal.SIGINT, lambda *_args: app.quit())
    signal.signal(signal.SIGTERM, lambda *_args: app.quit())


def main():
    app = QtWidgets.QApplication(sys.argv[:1])
    bind_exit_signals(app)
    window = Operator()
    window.showMaximized()
    try:
        return app.exec_()
    finally:
        window.shutdown()
        rospy.signal_shutdown("Operator UI closed")


if __name__ == "__main__":
    raise SystemExit(main())
