import os
from pathlib import Path
from queue import SimpleQueue
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5 import QtCore, QtWidgets
import rospy

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "src/slicer_operator_ui/scripts"))
sys.path.insert(0, str(root / "src/slicer_operator_ui/src"))
from operator_ui import Operator
from slicer_operator_ui.air_ground_control import AirGroundControl


class AirGroundUiTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def until(self, predicate):
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline:
            self.app.processEvents()
            if predicate():
                return
            time.sleep(.01)
        self.fail("Timed out waiting for Qt process")

    def test_button_in_same_row_as_navigation_and_recording(self):
        with patch.object(Operator, "connect_ros"):
            window = Operator()
        self.addCleanup(window.close)
        layout = window.navigation_button.parentWidget().layout()
        grids = [layout.itemAt(i).layout() for i in range(layout.count())]
        actions = next(grid for grid in grids if grid and grid.indexOf(window.navigation_button) >= 0)
        for column, widget in enumerate((window.navigation_button, window.record_button, window.air_ground.button)):
            self.assertEqual(actions.getItemPosition(actions.indexOf(widget))[:2], (0, column))

    def test_green_red_restart_and_close_own_process(self):
        with tempfile.TemporaryDirectory() as folder:
            script = Path(folder) / "bridge"
            script.write_text("#!/bin/sh\nexec sleep 30\n")
            script.chmod(0o755)
            button = QtWidgets.QPushButton()
            with patch.dict(os.environ, {"SLICER_AIR_GROUND_RUN": str(script)}):
                controller = AirGroundControl(button, SimpleQueue())
            self.addCleanup(controller.close)
            controller.start()
            self.until(lambda: controller.process.state() == QtCore.QProcess.Running)
            heartbeat = SimpleNamespace(updated_at=100., _connection_header={"callerid": "/slicer_air_ground_bridge"})
            with patch.object(rospy.Time, "now", return_value=rospy.Time(100)):
                controller.receive(heartbeat)
            controller.refresh()
            self.assertIn("运行", button.text())
            controller.toggle()
            self.until(lambda: controller.process.state() == QtCore.QProcess.NotRunning)
            self.assertNotIn("运行", button.text())
            controller.toggle()
            self.until(lambda: controller.process.state() == QtCore.QProcess.Running)
            controller.close()
            self.assertEqual(controller.process.state(), QtCore.QProcess.NotRunning)
