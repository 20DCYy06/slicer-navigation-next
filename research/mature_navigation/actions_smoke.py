"""Exercise stock Jazzy navigation/action lifecycles inside nav2_in_image.sh."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import BackUp, NavigateToPose, Wait
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class Fixture(Node):
    def __init__(self):
        super().__init__('actions_smoke')
        self.start = self.last = time.monotonic()
        self.commands = []
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.create_subscription(Twist, '/cmd_vel', self.command, 50)
        self.odometry = self.create_publisher(Odometry, '/odom', 10)
        self.dynamic = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'odom'
        t.transform.rotation.w = 1.0
        self.static.sendTransform(t)
        self.create_timer(0.025, self.integrate)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos)
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.05
        grid.info.width = grid.info.height = 200
        grid.info.origin.position.x = grid.info.origin.position.y = -5.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [100 if x in (0, 199) or y in (0, 199) else 0
                     for y in range(200) for x in range(200)]
        self.map = grid
        self.map_pub.publish(self.map)
        self.costmap = None
        self.create_subscription(Costmap, '/local_costmap/costmap_raw', self.observed_costmap, 2)

    def observed_costmap(self, msg):
        self.costmap = msg

    def add_rear_obstacle(self):
        # At yaw ~0, draw an observed wall behind the measured rear edge.
        m = self.map.info
        col = int((self.x - 0.175 - 0.075 - m.origin.position.x) / m.resolution)
        for row in range(90, 111):
            self.map.data[row * m.width + col] = 100
        self.map.header.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(self.map)
        center = m.origin.position.x + (col + 0.5) * m.resolution
        def obstacle_observed():
            if self.costmap is None:
                return False
            meta = self.costmap.metadata
            ix = int((center - meta.origin.position.x) / meta.resolution)
            iy = int((self.y - meta.origin.position.y) / meta.resolution)
            return (0 <= ix < meta.size_x and 0 <= iy < meta.size_y
                    and self.costmap.data[iy * meta.size_x + ix] == 254)
        self.until(obstacle_observed)
        return self.x - 0.175 - (center + 0.5 * m.resolution)


    def command(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z
        self.commands.append([time.monotonic() - self.start, self.v, self.w])

    def integrate(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        self.x += math.cos(self.yaw + 0.5 * self.w * dt) * self.v * dt
        self.y += math.sin(self.yaw + 0.5 * self.w * dt) * self.v * dt
        self.yaw += self.w * dt
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = 'odom', 'base_link'
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.z = math.sin(self.yaw / 2)
        transform.transform.rotation.w = math.cos(self.yaw / 2)
        self.dynamic.sendTransform(transform)
        odom = Odometry()
        odom.header, odom.child_frame_id = transform.header, transform.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation = transform.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.odometry.publish(odom)

    def until(self, condition, timeout=12):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError('timed out while spinning executor')
            rclpy.spin_once(self, timeout_sec=0.035)

    def await_future(self, future, timeout=12):
        self.until(future.done, timeout)
        return future.result()

    def lifecycle(self, name):
        change = self.create_client(ChangeState, f'/{name}/change_state')
        state = self.create_client(GetState, f'/{name}/get_state')
        self.until(lambda: change.service_is_ready() and state.service_is_ready(), 25)
        for transition in [Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]:
            req = ChangeState.Request()
            req.transition.id = transition
            if not self.await_future(change.call_async(req), 25).success:
                raise RuntimeError(f'{name} transition {transition} failed')
        return self.await_future(state.call_async(GetState.Request())).current_state.label


def run(n, data, lattice):
    roles = [('nav2_planner', 'planner_server'), ('nav2_controller', 'controller_server'),
             ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator')]
    servers = []
    try:
        for package, executable in roles:
            log = data / f'{executable}.log'
            exe = Path(get_package_prefix(package)) / 'lib' / package / executable
            args = [str(exe), '--ros-args', '--params-file', '/study/actions_smoke.yaml']
            if lattice and executable == 'planner_server':
                primitives = (Path(get_package_share_directory('nav2_smac_planner')) /
                              'sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json')
                args.extend(['-p', 'GridBased.plugin:=nav2_smac_planner::SmacPlannerLattice',
                             '-p', 'GridBased.lattice_filepath:=' + str(primitives),
                             '-p', 'GridBased.allow_reverse_expansion:=true',
                             '-p', 'GridBased.max_planning_time:=2.0',
                             '-p', 'GridBased.tolerance:=0.12'])
            with log.open('w') as out:
                servers.append(subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT))
        result = {'planner': 'State Lattice' if lattice else 'Smac 2D', 'states': {name: n.lifecycle(name) for _, name in roles}}
        if any(x != 'active' for x in result['states'].values()):
            raise RuntimeError(result['states'])
        nav = ActionClient(n, NavigateToPose, '/navigate_to_pose')
        wait = ActionClient(n, Wait, '/wait')
        n.until(lambda: nav.server_is_ready() and wait.server_is_ready())

        def send(x, y, yaw=0.0):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = n.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            handle = n.await_future(nav.send_goal_async(goal))
            if not handle.accepted:
                raise RuntimeError('navigation goal rejected')
            return handle

        first = send(3, 0)
        n.until(lambda: n.x > 0.15)
        second = send(2, 0.15)
        result['first_status_after_replace'] = n.await_future(first.get_result_async()).status
        cmd_count = len(n.commands)
        n.until(lambda: len(n.commands) > cmd_count + 5)
        req_t = time.monotonic() - n.start
        canceled = n.await_future(second.cancel_goal_async())
        result['replacement_cancel_ack'] = len(canceled.goals_canceling)
        result['replacement_status'] = n.await_future(second.get_result_async()).status
        n.until(lambda: any(t >= req_t and abs(v) + abs(w) < 1e-8 for t, v, w in n.commands))
        zero = next(t for t, v, w in n.commands if t >= req_t and abs(v) + abs(w) < 1e-8)
        result['cancel_to_zero_ms'] = (zero - req_t) * 1000
        zero_count = len(n.commands)
        settle = time.monotonic() + 0.4
        n.until(lambda: time.monotonic() > settle)
        result['nonzero_after_stop_0p4s'] = sum(abs(v) + abs(w) > 1e-8 for _, v, w in n.commands[zero_count:])

        behavior = Wait.Goal()
        behavior.time.sec = 5
        waiting = n.await_future(wait.send_goal_async(behavior))
        if not waiting.accepted:
            raise RuntimeError('wait rejected')
        result['wait_cancel_ack'] = len(n.await_future(waiting.cancel_goal_async()).goals_canceling)
        result['wait_status'] = n.await_future(waiting.get_result_async()).status

        neutral = json.loads((data / 'map_goal.json').read_text())
        assert neutral['frame'] == 'map' and neutral['xy_tol'] == 0.12 and neutral['yaw_tol'] == 0.20
        last = send(neutral['x'], neutral['y'], neutral['yaw'])
        outcome = n.await_future(last.get_result_async(), 25)
        result.update(final_status=outcome.status, final_error_code=outcome.result.error_code,
                      neutral_goal=neutral, final_pose=[n.x, n.y, n.yaw], final_xy_error=math.hypot(neutral['x'] - n.x, neutral['y'] - n.y),
                      peak_linear=max(abs(i[1]) for i in n.commands), command_samples=len(n.commands))
        backup = ActionClient(n, BackUp, '/backup')
        n.until(backup.server_is_ready)

        def reverse():
            goal = BackUp.Goal()
            goal.target.x, goal.speed, goal.time_allowance.sec = -0.18, 0.08, 7
            start_x, start_y, start = n.x, n.y, len(n.commands)
            handle = n.await_future(backup.send_goal_async(goal))
            if not handle.accepted:
                raise RuntimeError('backup rejected')
            response = n.await_future(handle.get_result_async())
            n.until(lambda: len(n.commands) > start and n.v == n.w == 0.0)
            return dict(status=response.status, error_code=response.result.error_code,
                        travel_m=math.hypot(n.x - start_x, n.y - start_y),
                        min_v=min(cmd[1] for cmd in n.commands[start:]),
                        last_cmd=n.commands[-1][1:])

        result['backup_clear'] = reverse()
        result['observed_rear_gap_m'] = n.add_rear_obstacle()
        result['backup_blocked'] = reverse()
        (data / 'cmd_vel.json').write_text(json.dumps(n.commands))
        (data / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2), flush=True)
        assert result['first_status_after_replace'] == GoalStatus.STATUS_ABORTED
        assert result['wait_status'] == result['replacement_status'] == GoalStatus.STATUS_CANCELED
        assert result['replacement_cancel_ack'] == result['wait_cancel_ack'] == 1
        assert outcome.status == GoalStatus.STATUS_SUCCEEDED and result['final_xy_error'] < 0.13
        assert result['nonzero_after_stop_0p4s'] == 0
        free, blocked = result['backup_clear'], result['backup_blocked']
        assert free['status'] == GoalStatus.STATUS_SUCCEEDED and 0.175 < free['travel_m'] < 0.21
        assert free['min_v'] < 0 and free['last_cmd'] == [0, 0]
        assert blocked['status'] == GoalStatus.STATUS_ABORTED and blocked['error_code'] == BackUp.Result.COLLISION_AHEAD
        assert blocked['min_v'] == 0 and blocked['travel_m'] < 0.002
    finally:
        for server in reversed(servers):
            server.terminate()
        for server in servers:
            try:
                server.wait(timeout=3)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lattice', action='store_true', help='use the bundled 5 cm diff-drive state lattice')
    options = parser.parse_args()
    rclpy.init(args=[])
    fixture = Fixture()
    try:
        run(fixture, Path('/run-data'), options.lattice)
    finally:
        fixture.destroy_node()
        rclpy.shutdown()
