from pathlib import Path
from io import BytesIO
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
from slicer_base.stationary_motion import StationaryMotion
from slicer_base.velocity_mux import VelocityMux, ZERO


class MuxPublicationTest(unittest.TestCase):
    def test_observation_cell_tangent_survives_ros_wire_precision(self):
        settings = yaml.safe_load((ROOT/'research/mature_navigation/indoor/motion.yaml').read_text())
        # Use the actual message codec. The synthetic cell spans y=[.15,.20].
        msg = OccupancyGrid()
        now = rospy.Time.from_sec(2.)
        msg.header.stamp, msg.header.frame_id = now, 'map'
        msg.info.width = msg.info.height = 200
        msg.info.resolution = .05
        msg.info.origin.orientation.w = 1.
        msg.info.origin.position.x = msg.info.origin.position.y = -5.
        msg.data = [0]*40000
        guard = Guard.__new__(Guard)
        guard.lock = Lock()
        guard.grid_freshness_s = .25
        guard.sample_clock = lambda: (2., now)
        guard.free_memory = Mock(ttl_s=0.)
        motion = MotionGuard(MotionLimits(settings))
        for value, y, allowed in [(-1, .020, True), (-1, .019999, False), (100, .020, False)]:
            with self.subTest(value=value, y=y):
                msg.data[103*200+97] = value
                wire = BytesIO()
                msg.serialize(wire)
                guard.grid = None
                with patch('velocity_mux.time.monotonic', return_value=2.):
                    guard.costmap(OccupancyGrid().deserialize(wire.getvalue()))
                output, reason = motion.command((.08, -.13), ZERO, .05, (0.,y,0.),
                                                (0.,0.,0.), guard.grid[3], now)
                self.assertEqual(output != ZERO, allowed, reason)

    def test_guard_uses_fresh_sensor_memory_independently_of_goal_ownership(self):
        limits = MotionLimits(yaml.safe_load(
            (ROOT/'research/mature_navigation/indoor/motion.yaml').read_text()))
        rear = 20 * 40 + 16
        for condition in ('fresh', 'replacement', 'expired', 'map_change', 'clock_reset', 'sequence_gap',
                          'occupied_during_sweep'):
            with self.subTest(condition=condition):
                instant = [100.]
                def now():
                    return rospy.Time.from_sec(instant[0])
                def transform(_frame, child, stamp):
                    msg = TransformStamped()
                    msg.header.stamp = stamp if stamp.to_nsec() else now()
                    msg.transform.rotation.w = 1.
                    msg.transform.translation.x = .06 if child == 'laser_link' else 0.
                    return msg
                def scan(seq, seconds, value, offset=0.):
                    instant[0] = seconds
                    g = OccupancyGrid()
                    g.header.seq, g.header.stamp, g.header.frame_id = seq, now(), 'map'
                    g.info.width = g.info.height = 40
                    g.info.resolution = .05
                    g.info.origin.position.x, g.info.origin.position.y = -1.+offset, -1.
                    g.info.origin.orientation.w = 1.
                    g.data = [0] * 1600
                    g.data[rear] = value
                    return g
                with patch('velocity_mux.time.monotonic', side_effect=lambda: instant[0]), \
                     patch.object(rospy.Time, 'now', side_effect=now), \
                     patch('velocity_mux.tf2_ros.Buffer') as buffer, \
                     patch('velocity_mux.tf2_ros.TransformListener'), patch.object(rospy, 'Subscriber'), \
                     patch.object(rospy, 'get_param', side_effect=lambda k, default=None:
                                  .25 if k=='~grid_freshness_s' else default or '/offline'):
                    buffer.return_value.lookup_transform.side_effect = transform
                    guard = Guard(limits, trace_previous=True)
                    guard.start_generation('first')
                    guard.costmap(scan(10, 100., 0))
                    guard.costmap(scan(11, 100.1, -1))
                    if condition == 'replacement':
                        guard.start_generation('replacement')
                    if condition == 'expired':
                        for seq in range(12, 23):
                            guard.costmap(scan(seq, 100.+.1*(seq-10), -1))
                    elif condition == 'map_change':
                        guard.costmap(scan(12, 100.2, -1, .001))
                    elif condition == 'clock_reset':
                        guard.costmap(scan(1, 90., -1))
                    else:
                        guard.costmap(scan(14 if condition=='sequence_gap' else 12, 100.2, -1))
                    guard.lio = instant[0], now(), 'map', (0.,0.,0.), (-.02,0.,0.)
                    if condition == 'occupied_during_sweep':
                        sweep = guard.motion.command
                        def obstacle_arrives(*args):
                            result = sweep(*args)
                            if guard.grid[3]['sequence'] == 12:
                                self.assertGreater(result[0][0], 0.)
                                guard.costmap(scan(13, 100.21, 100))
                            return result
                        guard.motion.command = obstacle_arrives
                    trace = GuardTrace(phase="evaluated")
                    output, reason = guard.command((.12,0.), ZERO, .05, trace)
                    self.assertEqual(guard.grid[3]['data'][rear], 100 if condition=='occupied_during_sweep' else -1)
                    if condition in ('fresh', 'replacement'):
                        self.assertGreater(output[0], 0.)
                        self.assertEqual(reason, '')
                    else:
                        self.assertEqual(output, ZERO)
                        self.assertIn('occupied' if condition=='occupied_during_sweep' else 'unknown', reason)
                        debug = GuardDebug.__new__(GuardDebug)
                        debug.diagnostics, debug.sweep = Mock(), Mock()
                        debug.diagnostics.get_num_connections.return_value = 1
                        debug.sweep.get_num_connections.return_value = 0
                        debug.publish(now(), trace, "nav", (.12, 0.), output, reason, limits.footprint)
                        msg = debug.diagnostics.publish.call_args.args[0]
                        fields = {v.key: v.value for v in msg.status[0].values}
                        self.assertEqual((fields["cell_x"], fields["cell_y"]), ("16", "20"))
                        self.assertEqual(fields["cell_value"], str(guard.grid[3]["data"][rear]))
                        self.assertEqual(fields["history_reason"], trace.prior_free["reason"])
                        self.assertEqual(fields["history_frames"], str(len(guard.free_memory.scans)))

    def test_indoor_guard_rejects_stale_arrival_or_stale_scan_stamp(self):
        guard = Guard.__new__(Guard)
        guard.lock = Lock()
        guard.stationary = Mock()
        guard.grid_freshness_s = .25
        guard.generation = None
        guard.free_memory = None
        guard.trace_previous = False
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

    def test_guard_rechecks_standstill_revoked_during_sweep(self):
        for lost in ('issued_motion', 'feedback', 'push'):
            with self.subTest(lost=lost):
                guard = Guard.__new__(Guard)
                guard.lock = Lock()
                guard.grid_freshness_s = .25
                guard.generation = guard.free_memory = None
                guard.trace_previous = False
                now = rospy.Time.from_sec(100.)
                raw = (-.02, .01, 0.)
                guard.lio = 100., now, 'odom', (0., 0., 0.), raw
                guard.grid = 100., now, 'map', {}
                guard.sample_clock = Mock(return_value=(100., now))
                transform = TransformStamped()
                transform.header.stamp = now
                transform.transform.rotation.w = 1.
                guard.buffer = Mock()
                guard.buffer.lookup_transform.return_value = transform
                guard.stationary = StationaryMotion(.01, .05, 1., .5)
                guard.stationary.observe(99.98, 'odom', (0.,0.,0.))
                guard.stationary.feedback(99.98, 99.98, True)
                guard.stationary.output(99.98, 99.98, True)
                checked = []

                def sweep(_req, _prev, _dt, _pose, observed, *_):
                    checked.append(observed)
                    if len(checked) == 1:
                        if lost == 'issued_motion':
                            guard.stationary.output(100., 100., False)
                        elif lost == 'feedback':
                            guard.stationary.feedback(100., 100., False)
                        else:
                            guard.stationary.observe(100., 'odom', (0.,.025,0.))
                        return (.02, 0.), ''
                    return ZERO, 'blocked measured sweep'

                guard.motion = Mock()
                guard.motion.command.side_effect = sweep
                with patch.object(rospy.Time, 'now', return_value=now):
                    self.assertEqual(guard.command((.12, 0.), ZERO, .05),
                                     (ZERO, 'blocked measured sweep'))
                self.assertEqual(checked, [(0.,0.,0.), raw])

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
