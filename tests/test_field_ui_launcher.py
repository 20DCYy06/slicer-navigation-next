import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class FieldUiLauncherTest(unittest.TestCase):
    def run_ui(self, *, outdoor=True, conflict=False):
        with tempfile.TemporaryDirectory() as temp:
            release = Path(temp)
            home = release / "home"
            settings = home / ".config/slicer/services"
            settings.mkdir(parents=True)
            (settings / "field.env").write_text(f"SLICER_OUTDOOR={'true' if outdoor else 'false'}\n")
            (release / "service").mkdir()
            (release / "install").mkdir()
            (release / "bin").mkdir()
            (release / "install/setup.bash").touch()
            authority = release / "Xauthority"
            authority.touch()
            trace = release / "trace"
            shutil.copy2(ROOT / "tools/run_field.sh", release / "run")

            def stub(path, script):
                path.write_text("#!/bin/bash\n" + script)
                path.chmod(0o755)

            stub(release / "service/ctl",
                 'printf "%s\\n" "$*" >> "$SLICER_TEST_TRACE"\n'
                 'if [[ "$1" == verify-ui && "$SLICER_TEST_CONFLICT" == 1 ]]; then exit 1; fi\n')
            stub(release / "bin/xdpyinfo", "exit 0\n")
            stub(release / "bin/rosrun",
                 'printf "rosrun %s %s\\n" "$ROS_MASTER_URI" "$*" >> "$SLICER_TEST_TRACE"\n')
            env = dict(os.environ, HOME=str(home), PATH=f"{release / 'bin'}:{os.environ['PATH']}",
                       SLICER_UI_DISPLAY=":test", SLICER_UI_XAUTHORITY=str(authority),
                       SLICER_GRASP_INSTALL="", SLICER_TEST_TRACE=str(trace),
                       SLICER_TEST_CONFLICT=str(int(conflict)), ROS_MASTER_URI="http://ignored:12345")
            result = subprocess.run([str(release / "run"), "ui"], env=env,
                                    capture_output=True, text=True, timeout=5)
            return result, trace.read_text().splitlines()

    def test_ui_starts_selected_backend_before_opening(self):
        for outdoor in (True, False):
            with self.subTest(outdoor=outdoor):
                result, trace = self.run_ui(outdoor=outdoor)
                self.assertEqual(result.returncode, 0, result.stderr)
                expected = ["installed", "verify-ui", "start master", "wait-ui",
                            "start base", "start localization"]
                if outdoor:
                    expected.append("start rtk")
                expected.extend(["start navigation",
                                 "rosrun http://localhost:11311 slicer_operator_ui operator_ui.py"])
                self.assertEqual(trace, expected)

    def test_ui_leaves_conflicting_master_alone(self):
        result, trace = self.run_ui(conflict=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(trace, ["installed", "verify-ui"])
