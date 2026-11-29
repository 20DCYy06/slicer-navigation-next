"""Manage the bridge launched by this UI and display its ROS heartbeat."""

import os
from threading import Thread
import time

from PyQt5 import QtCore
import rospy
from std_srvs.srv import Trigger


class AirGroundControl(QtCore.QObject):
    def __init__(self, button, events):
        super().__init__(button)
        self.button, self.events = button, events
        self.program = os.environ.get("SLICER_AIR_GROUND_RUN")
        self.process = QtCore.QProcess(self)
        self.process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.process.finished.connect(self.finished)
        self.process.errorOccurred.connect(self.process_error)
        self.process.readyReadStandardOutput.connect(self.read_output)
        self.output = ""
        self.last_seen = float("-inf")
        self.start_deadline = None
        self.stop_deadline = None
        self.closed = False
        self.refresh()

    def alive(self):
        return time.monotonic() - self.last_seen < 1.5

    def receive(self, state):
        header = getattr(state, "_connection_header", {}) or {}
        age = rospy.Time.now().to_sec() - state.updated_at
        if header.get("callerid") == "/slicer_air_ground_bridge" and 0 <= age < 1.5:
            self.last_seen = time.monotonic()
            self.start_deadline = None

    def refresh(self):
        now = time.monotonic()
        if self.start_deadline is not None and now >= self.start_deadline:
            self.start_deadline = None
            if not self.alive():
                if self.process.state() != QtCore.QProcess.NotRunning:
                    self.stop_deadline = now + 2.
                    self.process.terminate()
                self.notice("空地通信未报就绪，请检查 ROS Master")
        if self.stop_deadline is not None and (not self.alive() or now >= self.stop_deadline):
            if self.alive():
                self.notice("空地通信停止未确认")
            self.stop_deadline = None
        running = self.alive() and self.stop_deadline is None
        self.button.setText("空地通信 · 运行" if running else "空地通信")
        self.button.setToolTip("点击停止空地通信" if running else "点击启动空地通信")
        color = "#215c45" if running else "#66373a"
        self.button.setStyleSheet(f"QPushButton {{ background-color: {color}; }}")
        self.button.setEnabled(bool(self.program) and not self.closed
                               and self.start_deadline is None and self.stop_deadline is None)

    def start(self):
        if self.closed or self.alive() or not self.program or self.process.state() != QtCore.QProcess.NotRunning:
            return
        self.output = ""
        self.start_deadline = time.monotonic() + 5.
        self.process.start(self.program, [])
        self.refresh()

    def toggle(self):
        if not self.alive():
            self.start()
            return
        self.stop_deadline = time.monotonic() + 2.
        if self.process.state() != QtCore.QProcess.NotRunning:
            self.process.terminate()
        else:
            Thread(target=self.stop_reused, daemon=True).start()
        self.refresh()

    def stop_reused(self):
        try:
            path = "/slicer_air_ground_bridge/stop"
            rospy.wait_for_service(path, timeout=1.)
            result = rospy.ServiceProxy(path, Trigger)()
            if not result.success:
                self.notice(result.message)
        except (rospy.ROSException, rospy.ServiceException) as error:
            self.notice(f"空地通信停止失败 · {error}")

    def read_output(self):
        output = bytes(self.process.readAllStandardOutput()).decode("utf-8", errors="replace")
        self.output = (self.output + output)[-1600:]

    def finished(self, code, _status):
        self.read_output()
        if code == 2 and self.stop_deadline is None:
            # The other bridge owns the per-Master lock. Reuse its heartbeat.
            self.start_deadline = time.monotonic() + 1.5
            return
        self.last_seen = float("-inf")
        self.start_deadline = None
        stopping = self.stop_deadline is not None or self.closed
        self.stop_deadline = None
        if not stopping:
            detail = self.output.strip().splitlines()[-1:] or [f"退出码 {code}"]
            self.notice(f"空地通信已退出 · {detail[0]}")
        self.refresh()

    def process_error(self, error):
        if error == QtCore.QProcess.FailedToStart:
            self.start_deadline = None
            self.notice(f"空地通信启动失败 · {self.process.errorString()}")
            self.refresh()

    def notice(self, text):
        self.events.put(("control", text))

    def close(self):
        self.closed = True
        if self.process.state() != QtCore.QProcess.NotRunning:
            self.process.terminate()
            if not self.process.waitForFinished(1200):
                self.process.kill()
                self.process.waitForFinished(500)
