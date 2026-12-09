import importlib.util
import math
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from sensor_msgs.msg import LaserScan
import yaml


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "src/slicer_perception/scripts/self_scan_filter.py"
CONFIG = ROOT / "src/slicer_perception/config/self_filter.yaml"
COSTMAPS = ROOT / "src/slicer_navigation/config/costmaps.yaml"
SPEC = importlib.util.spec_from_file_location("self_scan_filter", SCRIPT)
FILTER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(FILTER)


class SelfScanFilterTest(unittest.TestCase):
    def setUp(self):
        self.ros = Mock()
        self.ros.get_param.return_value = str(CONFIG)
        self.scan_publisher = Mock()
        self.ros.Publisher.side_effect = lambda topic, *_args, **_kwargs: (
            self.scan_publisher if topic == "/scan" else Mock())
        patcher = patch.object(FILTER, "rospy", self.ros)
        patcher.start()
        self.addCleanup(patcher.stop)
        FILTER.main()

    def test_advertises_only_filtered_scan(self):
        self.assertEqual([call.args[0] for call in self.ros.Publisher.call_args_list], ["/scan"])

    def test_masks_body_return_and_preserves_other_ranges(self):
        raw = LaserScan(angle_min=0.0, angle_increment=math.radians(.5),
                        range_min=.05, range_max=20.,
                        ranges=[.12, .14, math.inf, -math.inf, math.nan])
        raw.header.frame_id = "base_link"
        topic, _, callback = self.ros.Subscriber.call_args.args
        self.assertEqual(topic, "/scan_raw")

        callback(raw)

        self.scan_publisher.publish.assert_called_once()
        filtered = self.scan_publisher.publish.call_args.args[0]
        self.assertEqual(filtered.header.frame_id, "base_link")
        self.assertTrue(math.isnan(filtered.ranges[0]))
        self.assertEqual(filtered.ranges[1:4], [.14, math.inf, -math.inf])
        self.assertTrue(math.isnan(filtered.ranges[4]))

    def test_drops_scan_in_wrong_frame(self):
        raw = LaserScan(ranges=[.5])
        raw.header.frame_id = "map"
        self.ros.Subscriber.call_args.args[2](raw)
        self.scan_publisher.publish.assert_not_called()


class GlobalScanSourceTest(unittest.TestCase):
    def test_global_obstacle_layer_uses_only_measured_scan(self):
        layer = yaml.safe_load(COSTMAPS.read_text())["global_costmap"]["obstacle_layer"]
        self.assertEqual(layer["observation_sources"].split(), ["scan"])
        self.assertNotIn("scan_front", layer)
        self.assertTrue(layer["scan"]["marking"])
        self.assertTrue(layer["scan"]["clearing"])
        self.assertFalse(layer["scan"]["inf_is_valid"])
