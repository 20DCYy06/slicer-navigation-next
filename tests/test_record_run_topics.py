"""Field bags subscribe to navigation diagnostics before publishers start."""

import importlib.util
from pathlib import Path
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "src/slicer_bringup/scripts/record_run.py"
SPEC = importlib.util.spec_from_file_location("record_run", SCRIPT)
recorder = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(recorder)


class RecordRunTopicsTest(unittest.TestCase):
    def test_navigation_paths_do_not_depend_on_startup_topic_discovery(self):
        base = "/ugv/internal/move_base"
        for topic in (f"{base}/GlobalPlanner/plan", f"{base}/DWAPlannerROS/global_plan",
                      f"{base}/DWAPlannerROS/local_plan", f"{base}/goal", f"{base}/result"):
            self.assertIn(topic, recorder.TOPICS)

    def test_relative_actions_and_dual_antenna_observations_are_retained(self):
        for action in ("/ugv/base/go", "/ugv/base/turn", "/ugv/navigate_direct"):
            for channel in ("goal", "cancel", "feedback", "result"):
                self.assertIn(f"{action}/{channel}", recorder.TOPICS)
        for topic in ("/gnss/heading", "/lio/base_attitude", "/ugv/localization/gnss_xy",
                      "/ugv/localization/gnss_yaw", "/ugv/internal/geographic_reference"):
            self.assertIn(topic, recorder.TOPICS)

    def test_guard_bag_retains_local_observation_and_stop_evidence(self):
        topics = set(recorder.TOPICS + recorder.GUARD_TOPICS)
        self.assertTrue({
            "/ugv/internal/obstacle_scan", "/livox/imu", "/tf", "/tf_static",
            "/ugv/internal/relative_odom", "/ugv/internal/guard_debug",
            "/ugv/internal/guard_sweep", "/ugv/internal/driver_status",
            "/ugv/internal/move_base/local_costmap/published_footprint",
        }.issubset(topics))

    def test_perception_snapshot_retains_raw_input_and_its_transforms(self):
        self.assertTrue({"/livox/lidar", "/livox/imu", "/tf", "/tf_static",
                         "/ugv/internal/obstacle_scan"}.issubset(recorder.PERCEPTION_TOPICS))


if __name__ == "__main__":
    unittest.main()
