from pathlib import Path
from threading import Lock
import sys
import unittest
from unittest.mock import Mock, patch

import rospy

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/slicer_base/scripts"), str(ROOT / "src/slicer_base/src")]
from velocity_mux import GuardDebug, MuxNode
from slicer_base.velocity_mux import VelocityMux, ZERO


class MuxPublicationTest(unittest.TestCase):
    def test_same_goal_refresh_during_guard_does_not_zero_output(self):
        self.assertEqual(self.tick("refresh"), (.57, 0.))

    def test_lost_authority_and_expired_command_still_stop(self):
        for transition in ("revoke", "expire", "hold"):
            with self.subTest(transition=transition):
                self.assertEqual(self.tick(transition), ZERO)

    def test_debug_reports_command_actually_published_after_ownership_recheck(self):
        for transition, phase, output in (("refresh", "evaluated", ".57"), ("revoke", "discarded", "0.0")):
            with self.subTest(transition=transition):
                self.tick(transition, debug=True)
                self.assertEqual(self.debug["requested_v_mps"], "0.58")
                self.assertAlmostEqual(float(self.debug["output_v_mps"]), float(output))
                self.assertEqual(self.debug["phase"], phase)

    def tick(self, transition, debug=False):
        node = MuxNode.__new__(MuxNode)
        node.lock = Lock()
        node.policy = VelocityMux(.25)
        node.policy.set_online(True, 98., 98.)
        self.assertTrue(node.policy.authorize("current", True, node.policy.epoch, 98.1, 98.1)[0])
        self.assertTrue(node.policy.command("nav", (.58, 0.), 99.9, 99.9, 99.9, 99.9, "current"))
        node.refresh_driver = Mock(return_value=True)
        node.driver = None
        node.output = (.59, 0.)
        node.output_time = 99.95
        node.period = .05
        node.guard_owner = (node.policy.epoch, "current", "nav")
        node.guard, node.status_pub, node.set_output = Mock(), Mock(), Mock()
        node.limits = Mock()
        node.guard_debug = GuardDebug.__new__(GuardDebug)
        node.guard_debug.diagnostics = Mock()
        node.guard_debug.diagnostics.get_num_connections.return_value = int(debug)
        node.guard_debug.sweep = Mock()
        node.guard_debug.sweep.get_num_connections.return_value = 0

        def sweep(*args):
            with node.lock:
                if transition == "refresh":
                    self.assertTrue(node.policy.command("nav", (.56, 0.), 100., 100., 100., 100., "current"))
                elif transition == "revoke":
                    node.policy.authorize("current", False, node.policy.epoch, 100., 100.)
                elif transition == "hold":
                    node.policy.hold(100., 100.)
            return (.57, 0.), ""

        node.guard.command.side_effect = sweep
        final_time = 100.16 if transition == "expire" else 100.02
        with patch("velocity_mux.time.monotonic", side_effect=[100., final_time]), \
                patch.object(rospy.Time, "now", return_value=rospy.Time.from_sec(100.)):
            node.tick()
        if debug:
            diagnostic = node.guard_debug.diagnostics.publish.call_args.args[0].status[0]
            self.debug = {value.key: value.value for value in diagnostic.values}
        else:
            node.guard_debug.diagnostics.publish.assert_not_called()
        return node.set_output.call_args.args[0]
