import unittest
from unittest.mock import Mock, patch

from actionlib.action_client import CommState
from actionlib_msgs.msg import GoalStatus
from slicer_client import UgvClient, UgvClientError
from slicer_interfaces.msg import BaseGoResult


class ClientTest(unittest.TestCase):
    def setUp(self):
        action = patch('slicer_client.client.actionlib.ActionClient')
        subscribe = patch('slicer_client.client.rospy.Subscriber')
        self.transport = action.start()
        subscribe.start()
        self.addCleanup(action.stop)
        self.addCleanup(subscribe.stop)
        self.client = UgvClient(server_timeout=0., status_timeout=.5)

    def test_navigate_and_cancel_own_handle(self):
        self.client.navigation.ready = lambda: True
        ticket = self.client.navigate_map(1., -2., yaw=0.)
        goal = self.transport.return_value.send_goal.call_args.args[0]
        self.assertEqual((goal.local_target.header.frame_id, goal.local_target.pose.position.x), ('map', 1.))
        self.assertTrue(goal.has_yaw)
        self.assertTrue(self.client.cancel_current())
        self.transport.return_value.send_goal.return_value.cancel.assert_called_once()
        self.assertFalse(ticket.done)

    def test_action_timeout_does_not_publish(self):
        self.client.navigation.ready = lambda: False
        with self.assertRaises(UgvClientError):
            self.client.navigate_wgs84(31., 118.)
        self.transport.return_value.send_goal.assert_not_called()

    def test_wait_returns_the_terminal_handle_result(self):
        self.client.navigation.ready = lambda: True
        handle = Mock()
        handle.get_comm_state.return_value = CommState.DONE
        handle.get_goal_status.return_value = GoalStatus.SUCCEEDED
        result = handle.get_result.return_value
        def send(_goal, transition_cb, feedback_cb):
            transition_cb(handle)
            return handle
        self.transport.return_value.send_goal.side_effect = send
        outcome = self.client.navigate_map(1., 2., wait=True)
        self.assertEqual((outcome.state, outcome.result), (GoalStatus.SUCCEEDED, result))
        self.assertFalse(self.client.cancel_current())

    def test_base_go_sends_signed_distance_in_metres(self):
        self.client.base_go_channel.ready = lambda: True
        self.client.base_go(-.3, .12, timeout=8.)
        goal = self.transport.return_value.send_goal.call_args.args[0]
        self.assertEqual((goal.distance_m, goal.max_speed_mps, goal.timeout.to_sec()), (-.3, .12, 8.))
        self.assertEqual(self.client.base_go_channel.name, '/ugv/base/go')

    def test_base_turn_keeps_clockwise_degrees_and_default_timeout(self):
        self.client.base_turn_channel.ready = lambda: True
        self.client.base_turn(450.)
        goal = self.transport.return_value.send_goal.call_args.args[0]
        self.assertEqual((goal.angle_deg, goal.timeout.to_sec()), (450., 0.))
        self.assertEqual(self.client.base_turn_channel.name, '/ugv/base/turn')

    def test_navigate_direct_sends_absolute_map_position(self):
        self.client.direct_navigation.ready = lambda: True
        self.client.navigate_direct(1.5, -2., timeout=12.)
        goal = self.transport.return_value.send_goal.call_args.args[0]
        self.assertEqual(goal.mode, goal.LOCAL_POSE)
        self.assertEqual(goal.local_target.header.frame_id, 'map')
        point = goal.local_target.pose.position
        self.assertEqual((point.x, point.y, goal.timeout.to_sec()), (1.5, -2., 12.))
        self.assertEqual(self.client.direct_navigation.name, '/ugv/navigate_direct')

    def test_cancel_current_cancels_only_latest_sent_goal_across_actions(self):
        self.client.base_go_channel.ready = self.client.base_turn_channel.ready = lambda: True
        old, latest = Mock(), Mock()
        send_goal = self.transport.return_value.send_goal
        send_goal.side_effect = [old, latest]
        self.client.base_go(.3, .12)
        self.client.base_turn(-45.)
        self.assertTrue(self.client.cancel_current())
        old.cancel.assert_not_called()
        latest.cancel.assert_called_once_with()
        self.transport.return_value.cancel_all_goals.assert_not_called()

    def test_same_channel_busy_rejection_keeps_older_active_goal_cancelable(self):
        self.client.base_go_channel.ready = lambda: True
        active, rejected = Mock(), Mock()
        rejected.get_comm_state.return_value = CommState.DONE
        rejected.get_goal_status.return_value = GoalStatus.REJECTED
        rejected.get_result.return_value = BaseGoResult(code=BaseGoResult.BUSY)
        send_goal = self.transport.return_value.send_goal
        send_goal.side_effect = [active, rejected]
        self.client.base_go(.3, .12)
        self.client.base_go(-.3, .12)
        send_goal.call_args.args[1](rejected)

        self.assertTrue(self.client.cancel_current())
        active.cancel.assert_called_once_with()
        rejected.cancel.assert_not_called()

    def test_invalid_motion_arguments_do_not_publish(self):
        for call, args, kwargs in (
                (self.client.base_go, (.3, 0.), {}),
                (self.client.base_go, (.3, float('inf')), {}),
                (self.client.base_turn, (float('nan'),), {}),
                (self.client.navigate_direct, (1., 2.), {'timeout': -1.})):
            with self.subTest(call=call.__name__, args=args, kwargs=kwargs):
                with self.assertRaises(ValueError):
                    call(*args, **kwargs)
        self.transport.return_value.send_goal.assert_not_called()

    def test_calibrate_keeps_mode_zero_and_accepts_timeout(self):
        self.client.calibration.ready = lambda: True
        self.client.calibrate_rtk(timeout=27.)
        goal = self.transport.return_value.send_goal.call_args.args[0]
        self.assertEqual((goal.mode, goal.timeout.to_sec()), (0, 27.))
