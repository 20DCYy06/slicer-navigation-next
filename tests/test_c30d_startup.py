from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import rospy
import yaml
from geometry_msgs.msg import TwistStamped

BASE = Path(__file__).resolve().parents[1] / "src/slicer_base"
sys.path[:0] = [str(BASE / "scripts"), str(BASE / "src")]
from driver_node import BaseDriver


class C30DStartupTest(unittest.TestCase):
    def setUp(self):
        self.directory = TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.port = Path(self.directory.name) / "c30d"
        self.device = self.port.with_name("ttyACM2")
        self.port.symlink_to(self.device)
        config = yaml.safe_load((BASE / "config/c30d_v110.yaml").read_text())
        config["serial_port"] = str(self.port)
        motion = dict(stop_linear_mps=.01, stop_angular_rps=.05, stop_window_s=1.)
        with patch.multiple("driver_node.rospy", Publisher=Mock(), Subscriber=Mock(), Service=Mock()):
            self.driver = BaseDriver(config, motion, mock=False)

    def test_only_stamped_body_samples_feed_the_navigation_filters(self):
        driver = self.driver
        driver.measured_pub = Mock()
        driver.update_velocity(1., rospy.Time(), 0., 0., (0,) * 4)
        driver.publish_odom(rospy.Time(2), (0., 0., 0., .15, 1.1))
        driver.measured_pub.publish.assert_not_called()
        driver.update_velocity(2., rospy.Time(2), .15, .6, (150,) * 4)
        driver.measured_pub.publish.assert_called_once()
        measured = driver.measured_pub.publish.call_args.args[0]
        self.assertEqual((measured.header.stamp, measured.header.frame_id), (rospy.Time(2), 'base_link'))
        self.assertEqual(measured.twist.twist.angular.z, .6)
        self.assertEqual(measured.twist.twist.linear.y, 0.)
        self.assertGreater(measured.twist.covariance[7], 0.)
        self.assertGreater(measured.twist.covariance[35], 0.)

    def test_missing_device_publishes_offline_until_reconnected(self):
        connected = Mock()
        attempts = []

        def open_chassis(config):
            port = Path(config["serial_port"])
            attempts.append(port)
            if not port.exists():
                raise RuntimeError("Expected unique C30D")
            return connected

        link = SimpleNamespace(Chassis=open_chassis)
        hardware = (link, Mock(), Mock(), Mock())
        samples = []

        def sleep(_seconds):
            if self.device.exists():
                return
            status = self.driver.status_pub.publish.call_args.args[0]
            self.assertFalse(status.base_online)
            self.assertFalse(status.velocity_valid)
            self.assertFalse(status.stop_valid)
            self.assertIn("C30D USB", status.reason)
            self.assertIn(str(self.port), status.reason)
            self.assertEqual(attempts, [])
            samples.append(status.header.stamp)
            if len(samples) == 2:
                self.device.touch()

        with patch("driver_node.load_hardware", return_value=hardware), \
                patch("driver_node.time.sleep", side_effect=sleep), \
                patch.object(rospy, "logwarn_throttle"), \
                patch.object(rospy.Time, "now", side_effect=lambda: rospy.Time(42 + len(samples))), \
                patch.object(rospy, "is_shutdown", side_effect=lambda: step.called), \
                patch.object(self.driver, "step_hardware") as step:
            self.driver.run()

        self.assertEqual(samples, [rospy.Time(42), rospy.Time(43)])
        self.assertEqual(attempts, [self.port])
        connected.require_body_control.assert_called_once()
        connected.close.assert_called_once()
        step.assert_called_once()

    def test_recovered_driver_requires_fresh_zero_before_new_motion(self):
        def command(stamp, linear):
            message = TwistStamped()
            message._connection_header = {"callerid": "/slicer_velocity_mux", "latching": "0"}
            message.header.frame_id = "base_link"
            message.header.stamp = rospy.Time.from_sec(stamp)
            message.twist.linear.x = linear
            self.driver.command(message)

        self.driver.output(10., online=True)
        with patch.object(rospy.Time, "now", return_value=rospy.Time(42)), \
                patch("driver_node.time.monotonic", return_value=10.):
            command(42., 0.)
            command(42., .2)
            self.assertEqual(self.driver.output(10., online=True), (.2, 0.))

        self.assertEqual(self.driver.output(10.1, online=False), (0., 0.))
        self.assertEqual(self.driver.output(11., online=True), (0., 0.))
        with patch.object(rospy.Time, "now", return_value=rospy.Time(43)), \
                patch("driver_node.time.monotonic", return_value=11.):
            command(42., 0.)
            command(42., .2)
            command(43., .2)
            self.assertEqual(self.driver.output(11., online=True), (0., 0.))
            command(43., 0.)
            command(43., .2)
            self.assertEqual(self.driver.output(11., online=True), (.2, 0.))


if __name__ == "__main__":
    unittest.main()
