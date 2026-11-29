import unittest
from unittest.mock import Mock, patch

from actionlib.action_client import CommState
from actionlib_msgs.msg import GoalStatus
from slicer_client import UgvClient, UgvClientError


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
