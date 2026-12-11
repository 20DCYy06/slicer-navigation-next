from pathlib import Path
from threading import Lock
import sys
import unittest
from unittest.mock import Mock, patch

import rospy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/slicer_base/scripts"), str(ROOT / "src/slicer_base/src")]
from velocity_mux import Guard, GuardDebug, MuxNode
from slicer_base.motion_guard import GuardTrace, MotionGuard, MotionLimits
from slicer_base.velocity_mux import VelocityMux, ZERO


class MuxPublicationTest(unittest.TestCase):
    def test_only_the_adjacent_raw_free_scan_in_this_generation_can_be_used(self):
        conditions = ('fresh', 'two_unknown', 'skip', 'map_change', 'generation', 'expired', 'clock_reset')
        for condition in conditions:
            with self.subTest(condition=condition):
                guard = Guard.__new__(Guard)
                limits = yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text())
                guard.motion = MotionGuard(MotionLimits(limits))
                guard.lock, guard.buffer = Lock(), Mock()
                guard.grid = guard.previous = guard.clock_stamp = guard.generation = guard.generation_start = None
                guard.trace_previous = True
                guard.previous_diagnostic = ('no_previous_observation', None)
                guard.grid_freshness_s = .25
                instant = [100.]
                now = lambda: rospy.Time.from_sec(instant[0])
                def tf(_frame, child, stamp):
                    t = TransformStamped()
                    t.header.stamp = stamp if stamp.to_nsec() else now()
                    t.transform.rotation.w = 1.
                    t.transform.translation.x = .06 if child == 'laser_link' else 0.
                    return t
                guard.buffer.lookup_transform.side_effect = tf
                def grid(seq, stamp, rear, offset=0.):
                    instant[0] = stamp
                    g = OccupancyGrid()
                    g.header.seq, g.header.stamp, g.header.frame_id = seq, now(), 'map'
                    g.info.width = g.info.height = 40
                    g.info.resolution = .05
                    g.info.origin.position.x, g.info.origin.position.y = -1.+offset, -1.
                    g.info.origin.orientation.w = 1.
                    g.data = [0] * 1600
                    g.data[20 * 40 + 16] = rear
                    guard.costmap(g)
                with patch("velocity_mux.time.monotonic", side_effect=lambda: instant[0]), \
                     patch.object(rospy.Time, "now", side_effect=now):
                    guard.start_generation("first")
                    grid(10, 100.01, 0)
                    grid(12 if condition == 'skip' else 11, 100.11, -1, .001 if condition == 'map_change' else 0.)
                    if condition == 'two_unknown':
                        grid(12, 100.21, -1)
                    elif condition == 'generation':
                        guard.start_generation("replacement")
                    elif condition == 'expired':
                        instant[0] = 100.29
                    elif condition == 'clock_reset':
                        grid(1, 90., -1)
                    guard.lio = instant[0], now(), 'map', (0.,0.,0.), (-.02,0.,0.)
                    trace = GuardTrace()
                    output, reason = guard.command((.12,0.), ZERO, .05, trace)
                    if condition == 'fresh':
                        self.assertGreater(output[0], 0.)
                        self.assertEqual(guard.grid[3]['data'][20*40+16], -1)
                    else:
                        self.assertEqual(output, ZERO)
                        self.assertIn('unknown', reason)
                        expected = dict(two_unknown='previous_unknown',skip='sequence_gap',map_change='map_changed',
                                        generation='generation_changed',expired='prior_expired',clock_reset='clock_reset')
                        self.assertEqual(trace.prior_free['reason'], expected[condition])
                        if condition == 'two_unknown':
                            self.assertEqual(trace.prior_free['raw_value'], -1)
                            self.assertAlmostEqual(trace.prior_free['stamp_age_s'], .10)

    def test_indoor_guard_rejects_stale_arrival_or_stale_scan_stamp(self):
        guard = Guard.__new__(Guard)
        guard.lock = Lock()
        guard.grid_freshness_s = .25
        guard.previous = None
        guard.trace_previous = False
        guard.previous_diagnostic = ('no_previous_observation', None)
        now = rospy.Time.from_sec(100.)
        guard.sample_clock = Mock(return_value=(100., now))
        guard.lio = 100., now, 'map', (0., 0., 0.), (0., 0., 0.)
        guard.motion = Mock()
        guard.buffer = Mock()
        for receipt, stamp in ((99.70, 99.95), (99.95, 99.70)):
            with self.subTest(receipt=receipt, stamp=stamp):
                guard.grid = receipt, rospy.Time.from_sec(stamp), 'map', {}
                guard.command((.12, 0.), ZERO, .05)
                guard.motion.sensor_stale.assert_called_with('Guard requires a fresh local costmap')
                guard.buffer.lookup_transform.assert_not_called()

    def test_indoor_unguarded_relative_can_only_revoke(self):
        node = MuxNode.__new__(MuxNode)
        node.allow_unguarded_relative = False
        node.authority = Mock()
        request = Mock(enable=True)
        self.assertFalse(node.authority_relative(request).accepted)
        node.authority.assert_not_called()
        request.enable = False
        node.authority_relative(request)
        node.authority.assert_called_once_with(request, unguarded=True)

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
        node.unguarded_authority = None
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
