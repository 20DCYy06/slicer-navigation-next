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
        for channel in ("command", "global_plan", "local_plan", "parameter_updates"):
            self.assertIn(f"{base}/TebLocalPlannerROS/{channel}", recorder.TOPICS)
        for topic in (f"{base}/GlobalPlanner/plan", f"{base}/goal", f"{base}/result"):
            self.assertIn(topic, recorder.TOPICS)

    def test_relative_actions_and_dual_antenna_observations_are_retained(self):
        for action in ("/ugv/base/go", "/ugv/base/turn", "/ugv/navigate_direct"):
            for channel in ("goal", "cancel", "feedback", "result"):
                self.assertIn(f"{action}/{channel}", recorder.TOPICS)
        for topic in ("/Odometry", "/lio/odom", "/lio/global_motion", "/ugv/internal/measured_twist",
                      "/gnss/heading", "/lio/base_attitude", "/ugv/localization/gnss_xy",
                      "/ugv/localization/gnss_yaw", "/ugv/internal/geographic_reference"):
            self.assertIn(topic, recorder.TOPICS)


if __name__ == "__main__":
    unittest.main()
