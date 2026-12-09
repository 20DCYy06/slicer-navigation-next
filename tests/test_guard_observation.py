"""Real Guard input validation with an isolated clock and ROS subscriptions."""
from importlib.util import module_from_spec, spec_from_file_location
import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from roslaunch import substitution_args
from roslaunch.config import ROSLaunchConfig
from roslaunch.xmlloader import XmlLoader
from sensor_msgs.msg import LaserScan

from slicer_base.guard_debug import GuardDebug


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "src/slicer_base/scripts/velocity_mux.py"
SPEC = spec_from_file_location("guard_observation_mux", SCRIPT)
MUX = module_from_spec(SPEC)
SPEC.loader.exec_module(MUX)

SCAN_TOPIC = "/scan"
GRID_TOPIC = "/ugv/internal/move_base/local_costmap/costmap"
LIO_TOPIC = "/lio/odom"


def resolved_field_params(driver_mock):
    launch = ROOT / "src/slicer_bringup/launch/field_base.launch"
    args = [f"driver_mock:={driver_mock}", "estop_marker:=/tmp/slicer-guard-observation-marker"]
    config = ROSLaunchConfig()
    with patch.dict(os.environ, {"ROS_PACKAGE_PATH": str(ROOT / "src"), "CMAKE_PREFIX_PATH": ""}), \
            patch.object(substitution_args, "_rospack", None):
        XmlLoader().load(str(launch), config, argv=args, verbose=False)
    prefix = "/slicer_velocity_mux"
    return {"~" + name[len(prefix) + 1:]: p.value
            for name, p in config.params.items() if name.startswith(prefix + "/")}


class GuardObservationTest(unittest.TestCase):
    def setUp(self):
        self.now = 40.
        self.callback = {}
        clock = patch.object(MUX.rospy.Time, "now", side_effect=self.stamp)
        monotonic = patch.object(MUX.time, "monotonic", side_effect=lambda: self.now)
        subscriber = patch.object(MUX.rospy, "Subscriber", side_effect=self.subscribe)
        buffer = patch.object(MUX.tf2_ros, "Buffer", return_value=SimpleNamespace(lookup_transform=self.tf))
        listener = patch.object(MUX.tf2_ros, "TransformListener")
        for fixture in (clock, monotonic, subscriber, buffer, listener):
            fixture.start()
            self.addCleanup(fixture.stop)

    def stamp(self):
        return MUX.rospy.Time.from_sec(self.now)

    def subscribe(self, topic, _message_type, callback, **_kwargs):
        self.callback[topic] = callback

    def tf(self, _target, _source, _time):
        msg = TransformStamped()
        msg.header.stamp = self.stamp()
        msg.transform.rotation.w = 1.
        return msg

    def guard(self, field_driver_mock):
        params = resolved_field_params(field_driver_mock)
        limits = MUX.MotionLimits(dict(max_linear_mps=.55, max_angular_rps=1.,
                                      linear_acceleration_mps2=.45, angular_acceleration_rps2=1.,
                                      linear_braking_mps2=.45,
                                      footprint=[[-.175, -.18], [.105, -.18], [.105, .18], [-.175, .18]]))
        with patch.object(MUX.rospy, "get_param", side_effect=lambda name, default=None: params.get(name, default)):
            return MUX.Guard(limits)

    def send_pose_and_grid(self):
        grid = OccupancyGrid()
        grid.header.frame_id = "odom"
        grid.header.stamp = self.stamp()
        grid.info.width = grid.info.height = 60
        grid.info.resolution = .05
        grid.info.origin.position.x = grid.info.origin.position.y = -1.5
        grid.info.origin.orientation.w = 1.
        grid.data = [0] * (grid.info.width * grid.info.height)
        self.callback[GRID_TOPIC](grid)
        odom = Odometry()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.orientation.w = 1.
        for delta in (.08, .04):
            odom.header.stamp = MUX.rospy.Time.from_sec(self.now - delta)
            self.callback[LIO_TOPIC](odom)
            self.now += .001

    def scan(self, *, frame="base_link", stamp=None, empty=False, latched=False):
        scan = LaserScan()
        scan.header.frame_id = frame
        scan.header.stamp = self.stamp() if stamp is None else MUX.rospy.Time.from_sec(stamp)
        scan.ranges = [] if empty else [float("nan")] * 4
        scan._connection_header = {"latching": "1" if latched else "0"}
        return scan

    def test_real_field_requires_fresh_base_scan_observations_despite_new_map(self):
        guard = self.guard("false")
        self.assertIn(SCAN_TOPIC, self.callback)
        self.assertEqual(guard.observation_frame, "base_link")
        self.send_pose_and_grid()
        command = (.25, 0.), (0., 0.), .05
        output, reason = guard.command(*command)
        self.assertEqual(output, (0., 0.))
        self.assertTrue(reason.startswith("HARD_STOP SENSOR_STALE"))

        previous = self.scan()
        self.callback[SCAN_TOPIC](previous)
        self.assertGreater(guard.command(*command)[0][0], 0.)

        self.now += .55
        self.send_pose_and_grid()
        for scan in (previous, self.scan(frame="laser_link"), self.scan(empty=True),
                     self.scan(latched=True), self.scan(stamp=self.now + 100.)):
            self.callback[SCAN_TOPIC](scan)
            self.assertEqual(guard.command(*command)[0], (0., 0.))
        self.callback[SCAN_TOPIC](self.scan())
        self.assertGreater(guard.command(*command)[0][0], 0.)

        self.now -= 5.
        self.send_pose_and_grid()
        self.assertEqual(guard.command(*command)[0], (0., 0.))
        self.callback[SCAN_TOPIC](self.scan())
        self.assertGreater(guard.command(*command)[0][0], 0.)

    def test_mock_field_keeps_grid_and_lio_guard_without_a_scan_topic(self):
        guard = self.guard("true")
        self.send_pose_and_grid()
        result, reason = guard.command((.25, 0.), (0., 0.), .05)
        self.assertGreater(result[0], 0.)
        self.assertEqual(reason, "")
        self.assertNotIn(SCAN_TOPIC, self.callback)

    def test_diagnostic_exposes_the_triggering_collision_cause(self):
        messages = []
        debug = GuardDebug.__new__(GuardDebug)
        debug.diagnostics = SimpleNamespace(get_num_connections=lambda: 1, publish=messages.append)
        debug.sweep = SimpleNamespace(get_num_connections=lambda: 0)
        guard = self.guard("true")
        grid = dict(origin=(-1., -1., 0.), width=40, height=40, resolution=.05, data=[0] * 1600)
        grid["data"][20 * 40 + 20] = -1
        trace = debug.new_trace()
        requested = (.2, 0.)
        output, reason = guard.motion.command(requested, (0., 0.), .05, (0., 0., 0.),
                                               (0., 0., 0.), grid, self.stamp(), trace)
        trace.phase = "evaluated"
        debug.publish(self.stamp(), trace, "nav", requested, output, reason, guard.motion.limits.footprint)
        values = {value.key: value.value for value in messages[0].status[0].values}
        self.assertEqual(values.get("collision"), "unknown")
