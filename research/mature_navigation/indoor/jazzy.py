"""Private Nav2 action endpoint. JSON lines connect this process to its ROS1 owner."""
import argparse
from array import array
from collections import deque
import base64
import gzip
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import TransformBroadcaster
import yaml


STUDY = Path(__file__).resolve().parent
SERVERS = [('nav2_planner', 'planner_server'), ('nav2_controller', 'controller_server'),
           ('nav2_bt_navigator', 'bt_navigator')]
FRESH_NS = 500_000_000
INPUT_TIMEOUT_NS = 1_000_000_000


def stamp(msg):
    return msg.sec * 1_000_000_000 + msg.nanosec


def orient(quaternion, yaw):
    quaternion.z = math.sin(yaw/2)
    quaternion.w = math.cos(yaw/2)


def render(motion, folder):
    params = yaml.safe_load((STUDY/'jazzy_nav.yaml').read_text())
    for costmap in ['local_costmap', 'global_costmap']:
        cfg = params[costmap][costmap]['ros__parameters']
        cfg['footprint'] = json.dumps(motion['footprint'])
    plugin = params['controller_server']['ros__parameters']['FollowPath']
    plugin['desired_linear_vel'] = motion['max_linear_mps']
    plugin['rotate_to_heading_angular_vel'] = min(
        plugin['rotate_to_heading_angular_vel'], motion['max_angular_rps'])
    primitive = Path(get_package_share_directory('nav2_smac_planner')) / (
        'sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json')
    # The stock Lattice planner's default orientation lookup is expensive to initialize.
    # Configure once before signaling ready; each mission then reuses this server.
    params['planner_server']['ros__parameters']['GridBased']['lattice_filepath'] = str(primitive)
    file = folder/'effective-nav2.yaml'
    # Resolve YAML merges/aliases before passing through the ROS parameter parser.
    class PlainYaml(yaml.SafeDumper):
        def ignore_aliases(self, data):
            return True
    file.write_text(yaml.dump(params, Dumper=PlainYaml))
    return file


class Endpoint(Node):
    def __init__(self, output, motion, emit_maps):
        super().__init__('indoor_endpoint')
        self.output, self.motion = output, motion
        self.events = queue.Queue(64)
        self.closed = False
        self.servers = []
        self.newest_gen = -1
        self.requested = self.dispatching = self.active = self.retiring = self.action_handle = None
        self.gen_start = 0
        self.paused = False
        self.map_stamp = self.pose_stamp = 0
        self.map_pose = None
        self.recent_states, self.recent_inputs, self.recent_global = deque(maxlen=50), deque(maxlen=18), deque(maxlen=4)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.planning_map = self.create_publisher(OccupancyGrid, '/planning_map', map_qos)
        self.observed = self.create_publisher(OccupancyGrid, '/observed_odom', map_qos)
        self.odom = self.create_publisher(Odometry, '/odom', 5)
        self.tf = TransformBroadcaster(self)
        self.handoff = self.create_publisher(PoseStamped, '/goal_update', 1)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.params = self.create_client(SetParametersAtomically, '/controller_server/set_parameters_atomically')
        self.change = {role: self.create_client(ChangeState, '/' + role + '/change_state') for _, role in SERVERS}
        self.create_subscription(TwistStamped, '/cmd_vel', self.cmd, 1)
        self.create_subscription(NavPath, '/plan', self.path, 1)
        self.costmaps_seen = set()
        self.create_subscription(Costmap, '/global_costmap/costmap_raw', lambda msg: self.recent_global.append(msg), 1)
        for which in ['local','global']:
            self.create_subscription(OccupancyGrid, '/' + which + '_costmap/costmap',
                                     lambda grid, kind=which: self.costmap(grid,kind,emit_maps), 1)
        threading.Thread(target=self.read_stdin, daemon=True).start()

    def emit(self, kind, **fields):
        self.output.write(json.dumps(dict(type=kind, **fields), allow_nan=False, separators=(',',':')) + '\n')
        self.output.flush()

    def read_stdin(self):
        try:
            for line in sys.stdin:
                self.events.put(json.loads(line))
        finally:
            self.events.put(None)

    def fresh(self, limit=FRESH_NS):
        now = self.get_clock().now().nanoseconds
        return all(0 <= now-s <= limit for s in (self.map_stamp,self.pose_stamp))

    def inputs_expired(self):
        # Keep the private action alive for a short transport gap only. ROS1
        # source checks, motion ownership, Guard and the Mux timeout still apply.
        if self.fresh():
            if self.paused:
                self.gen_start = self.get_clock().now().nanoseconds
                self.paused = False  # reject queued twists from before recovery
            return False
        if not self.paused:
            self.paused = True
            now = self.get_clock().now().nanoseconds
            self.emit('cmd', gen=self.active['gen'], stamp_ns=now, v=0., w=0.,
                      map_age_ns=now-self.map_stamp, pose_age_ns=now-self.pose_stamp)
        return not self.fresh(INPUT_TIMEOUT_NS)

    def cmd(self, m):
        ts = stamp(m.header.stamp)
        if self.active is None or self.active is not self.requested or self.paused or not self.fresh():
            return
        if ts < self.gen_start or not 0 <= self.get_clock().now().nanoseconds-ts <= 250_000_000:
            return
        v,w = m.twist.linear.x,m.twist.angular.z
        if not math.isfinite(v) or not math.isfinite(w) or v < -1e-8:
            raise RuntimeError('invalid forward-only controller command')
        v = max(v,0.)
        scale = min(1., self.motion['max_linear_mps']/max(v,1e-12),
                    self.motion['max_angular_rps']/max(abs(w),1e-12))
        self.emit('cmd', gen=self.active['gen'], stamp_ns=ts, v=scale*v, w=scale*w,
                  rpp_v=m.twist.linear.x, rpp_w=m.twist.angular.z)

    def path(self, m):
        if self.active is self.requested and self.active and stamp(m.header.stamp) >= self.gen_start:
            points = []
            for stamped in m.poses:
                p, q = stamped.pose.position, stamped.pose.orientation
                yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
                points.append([p.x, p.y, yaw])
            self.emit('path', gen=self.active['gen'], frame=m.header.frame_id, stamp_ns=stamp(m.header.stamp),
                      points=points)

    def costmap(self, m, kind, export):
        self.costmaps_seen.add(kind)
        if export:
            self.emit('grid', which=kind, stamp_ns=stamp(m.header.stamp), frame=m.header.frame_id,
                      resolution=m.info.resolution, w=m.info.width,h=m.info.height,
                      origin=[m.info.origin.position.x,m.info.origin.position.y,0.],
                      data=base64.b64encode(m.data.tobytes()).decode())

    def state(self, event):
        ts = int(event['stamp_ns'])
        if ts <= self.pose_stamp:
            return
        transforms = []
        for parent,child,pose in [('map','odom',event['map_odom']),('odom','base_link',event['odom_base'])]:
            x,y,a = pose
            if not all(map(math.isfinite, pose)):
                raise ValueError('nonfinite TF')
            t = TransformStamped()
            t.header.stamp = Time(nanoseconds=ts).to_msg()
            t.header.frame_id, t.child_frame_id = parent,child
            t.transform.translation.x,t.transform.translation.y = float(x),float(y)
            orient(t.transform.rotation,a)
            transforms.append(t)
        self.tf.sendTransform(transforms)
        x,y,a = event['map_odom']
        bx,by,_ = event['odom_base']
        self.map_pose = (x+math.cos(a)*bx-math.sin(a)*by, y+math.sin(a)*bx+math.cos(a)*by)
        m = Odometry()
        m.header, m.child_frame_id = transforms[1].header,'base_link'
        m.pose.pose.position.x,m.pose.pose.position.y = float(bx),float(by)
        m.pose.pose.orientation = transforms[1].transform.rotation
        m.twist.twist.linear.x,m.twist.twist.angular.z = map(float,event['velocity'])
        self.odom.publish(m)
        self.pose_stamp = ts
        self.recent_states.append(event)

    @staticmethod
    def input_grid(event, ts, frame):
        m = OccupancyGrid()
        m.header.frame_id = event['frame']
        if m.header.frame_id != frame or not math.isclose(event['resolution'], .05, abs_tol=1e-6):
            raise ValueError(f'expected a 5 cm grid in {frame}')
        m.header.stamp = Time(nanoseconds=ts).to_msg()
        m.info.resolution = float(event['resolution'])
        m.info.width,m.info.height = event['w'],event['h']
        x,y,a = event['origin']
        if not all(map(math.isfinite,(x,y,a))) or abs(a) > 1e-6:
            raise ValueError('Nav2 StaticLayer requires a finite, axis-aligned grid')
        m.info.origin.position.x,m.info.origin.position.y = float(x),float(y)
        orient(m.info.origin.orientation,0.)
        blob = base64.b64decode(event['data'], validate=True)
        if not blob or len(blob) != m.info.width*m.info.height or not set(blob).issubset({0,100,255}):
            raise ValueError('expected raw free/occupied/unknown grid')
        m.data = array('b',blob)
        return m

    def grid(self, event):
        ts = int(event['stamp_ns'])
        if ts <= self.map_stamp:
            return
        if 'local' not in event:
            raise ValueError('expected independent odom grid; legacy map-frame local_data cannot be relabeled')
        planning = self.input_grid(event, ts, 'map')
        local = self.input_grid(event['local'], ts, 'odom')
        self.observed.publish(local)
        self.planning_map.publish(planning)
        self.map_stamp = ts
        self.recent_inputs.append(event)

    def pump(self):
        # Apply cancellations and replacements before delivering any pending velocity.
        while not self.events.empty():
            event = self.events.get_nowait()
            if event is None:
                self.closed = True
                self.requested = None
                raise EOFError()
            kind = event['type']
            if kind == 'state':
                self.state(event)
            elif kind == 'grid':
                self.grid(event)
            elif (kind == 'handoff' and self.active and self.requested is self.active
                  and event['gen'] == self.active['gen'] and not self.active['has_yaw'] and self.fresh()):
                update = PoseStamped()
                update.header.frame_id = 'map'
                update.header.stamp = self.get_clock().now().to_msg()
                update.pose.position.x, update.pose.position.y = event['x'], event['y']
                orient(update.pose.orientation, math.atan2(event['y']-self.map_pose[1],
                                                          event['x']-self.map_pose[0]))
                self.handoff.publish(update)
            elif kind == 'goal' and event['gen'] > self.newest_gen:
                self.retire_queued()
                self.requested,self.newest_gen = event,event['gen']
            elif kind in ('cancel','stop') and self.requested and event['gen'] == self.requested['gen']:
                self.retire_queued()
                self.requested = None
        if any(proc.poll() is not None for proc in self.servers):
            raise RuntimeError('a native Nav2 server exited')
        rclpy.spin_once(self, timeout_sec=.012)

    def retire_queued(self):
        previous = self.requested
        if previous is not None and all(previous is not g for g in (self.active,self.dispatching,self.retiring)):
            self.emit('result',gen=previous['gen'],status='canceled',detail='canceled before dispatch')

    def until(self, predicate, timeout):
        limit = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= limit:
                raise TimeoutError('Nav2 service/action timed out')
            self.pump()

    def wait_future(self, future, timeout=10.):
        self.until(future.done, timeout)
        return future.result()

    def transition(self, role, change):
        client = self.change[role]
        self.until(client.service_is_ready,30.)
        req = ChangeState.Request()
        req.transition.id = change
        if not self.wait_future(client.call_async(req),60.).success:
            raise RuntimeError(f'{role} transition {change} refused')

    def run(self, folder):
        config = render(self.motion,folder)
        os.environ['LD_LIBRARY_PATH'] = '/study/build/indoor/heading:' + os.environ.get('LD_LIBRARY_PATH','')
        for package,role in SERVERS:
            binary = Path(get_package_prefix(package))/'lib'/package/role
            with (folder/(role+'.log')).open('w') as log:
                self.servers.append(subprocess.Popen([str(binary),'--ros-args','--params-file',str(config)],
                                                     stdout=log,stderr=subprocess.STDOUT))
        while not self.fresh():
            self.pump()
        for _,role in SERVERS:
            self.transition(role, Transition.TRANSITION_CONFIGURE)
            self.transition(role, Transition.TRANSITION_ACTIVATE)
        self.until(lambda: self.nav.server_is_ready() and len(self.costmaps_seen)==2 and self.fresh(),30.)
        self.emit('ready')
        while True:
            self.pump()
            if self.action_handle:
                if self.result.done() or self.active is not self.requested or self.inputs_expired():
                    self.finish()
            elif self.requested is not None:
                self.dispatching = self.requested
                self.start(self.dispatching)
                self.dispatching = None

    def start(self, goal):
        if not self.fresh():
            self.emit('result',gen=goal['gen'],status='failed',detail='stale pose or observed scan')
            self.requested = None
            return
        gx,gy = float(goal['x']),float(goal['y'])
        xy = float(goal['xy_tol'])
        yaw_tol = float(goal['yaw_tol']) if goal['has_yaw'] else math.pi+.01
        # The lattice needs an internal arrival orientation even for a position-only task.
        yaw = goal['yaw'] if goal['has_yaw'] else math.atan2(gy-self.map_pose[1],gx-self.map_pose[0])
        req = SetParametersAtomically.Request()
        req.parameters = [Parameter('arrival.xy_goal_tolerance',value=xy).to_parameter_msg(),
                          Parameter('arrival.yaw_goal_tolerance',value=yaw_tol).to_parameter_msg()]
        updated = self.wait_future(self.params.call_async(req)).result
        if not updated.successful:
            raise RuntimeError('goal tolerance refused: '+updated.reason)
        if self.requested is not goal:
            self.emit('result',gen=goal['gen'],status='canceled',detail='canceled before dispatch')
            return
        req = NavigateToPose.Goal()
        if goal['has_yaw']:
            req.behavior_tree = str(STUDY/'jazzy_pose.xml')
        req.pose.header.frame_id = 'map'
        # GoalUpdater compares stamps. A new task supersedes all earlier approaches.
        req.pose.header.stamp = self.get_clock().now().to_msg()
        req.pose.pose.position.x,req.pose.pose.position.y = gx,gy
        orient(req.pose.pose.orientation,yaw)
        self.gen_start = self.get_clock().now().nanoseconds
        self.paused = False
        handle = self.wait_future(self.nav.send_goal_async(req))
        if not handle.accepted:
            if self.requested is goal:
                self.requested = None
            self.emit('result',gen=goal['gen'],status='failed',detail='Nav2 rejected goal')
            return
        self.active,self.action_handle,self.result = goal,handle,handle.get_result_async()

    def record_planner_failure(self, goal, code):
        # The Nav2 code for an exhausted first expansion also covers unknown footprint cells.
        # Keep the surrounding observations and the last native published grids for replay.
        snapshots = []
        for grid in self.recent_global:
            meta = grid.metadata
            snapshots.append(dict(stamp_ns=stamp(grid.header.stamp), frame=grid.header.frame_id,
                resolution=meta.resolution,w=meta.size_x,h=meta.size_y,
                origin=[meta.origin.position.x,meta.origin.position.y,0.],
                data=base64.b64encode(grid.data.tobytes()).decode()))
        file = Path('/run-data') / f"planner-failure-{goal['gen']}.json.gz"
        with gzip.open(file,'wt') as out:
            json.dump(dict(code=code,goal=goal,states=list(self.recent_states),
                           observed=list(self.recent_inputs),global_costmaps=snapshots),out)

    def finish(self):
        goal = self.retiring = self.active
        self.active = None  # disarm before pumping callbacks or waiting on the old action
        stale = not self.fresh()
        if not self.result.done():
            self.wait_future(self.action_handle.cancel_goal_async(),3.)
        outcome = self.wait_future(self.result,5.)
        self.action_handle = None
        if self.requested is goal:
            self.requested = None
        status = {GoalStatus.STATUS_SUCCEEDED:'succeeded',GoalStatus.STATUS_CANCELED:'canceled'}.get(
            outcome.status,'failed')
        detail = f'Nav2 {outcome.result.error_code} {outcome.result.error_msg}'.strip()
        if status == 'failed' and not outcome.result.error_code:
            detail = f'Nav2 failed without an error code {outcome.result.error_msg}'.strip()
        self.emit('result',gen=goal['gen'],status='failed' if stale else status,
                  no_progress=not stale and outcome.status == GoalStatus.STATUS_ABORTED and
                  outcome.result.error_code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS,
                  path_blocked=not stale and outcome.status == GoalStatus.STATUS_ABORTED and
                  outcome.result.error_code in (ComputePathToPose.Result.GOAL_OCCUPIED,
                                                 ComputePathToPose.Result.NO_VALID_PATH),
                  detail='stale pose or observed scan' if stale else detail)
        if 200 <= outcome.result.error_code < 300:
            self.record_planner_failure(goal,outcome.result.error_code)
        # Lifecycle deactivation joins the controller action thread, including a delayed FollowPath
        # halt. Future generations also reject all TwistStamped messages older than their own start.
        self.transition('controller_server',Transition.TRANSITION_DEACTIVATE)
        self.transition('controller_server',Transition.TRANSITION_ACTIVATE)
        self.retiring = None

    def close(self):
        self.active = self.requested = None
        for proc in reversed(self.servers):
            proc.terminate()
        for proc in self.servers:
            try:
                proc.wait(3.)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--emit-costmaps',action='store_true')
    options = parser.parse_args()
    # ROS console libraries also write to fd 1. Keep the transport exclusively JSON lines.
    output = os.fdopen(os.dup(1), 'w', buffering=1)
    os.dup2(2,1)
    motion = yaml.safe_load((STUDY/'motion.yaml').read_text())
    rclpy.init(args=[])
    node = Endpoint(output,motion,options.emit_costmaps)
    try:
        node.run(Path('/run-data'))
    except EOFError:
        pass
    except Exception as exc:
        node.emit('fault',detail=str(exc))
        raise
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
