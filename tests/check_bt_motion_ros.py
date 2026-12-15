#!/usr/bin/env python3
"""Run the public motion actions through the real ROS server and simulated chassis."""

from collections import deque
import math
import subprocess
import time
from urllib.parse import urlparse

import actionlib
from actionlib_msgs.msg import GoalID, GoalStatus
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rosgraph
import rospy
from sensor_msgs.msg import Imu, LaserScan
from slicer_base.motion_guard import swept_clear
from slicer_interfaces.msg import (BaseGoAction, BaseGoGoal, BaseTurnAction, BaseTurnGoal, NavigationVelocity,
                                   NavigateDirectAction, NavigateDirectActionGoal, NavigateDirectGoal,
                                   NavigateToPointAction, NavigateToPointGoal, UgvStatus)
from slicer_interfaces.srv import Control, NavigationAuthority
from slicer_navigation.observed_space import grid_cell, grid_occupancy

from check_local_ros import Plant, goal as planned_goal, wait_for


class MotionPlant(Plant):
    def __init__(self):
        self.commands = deque(maxlen=250)
        super().__init__()
        self.publish_scan = False
        self.wall_x = None
        self.scanning = True
        self.gyro_enabled = True
        self.gyro = rospy.Publisher("/livox/imu", Imu, queue_size=1)
        self.scan_timer = rospy.Timer(rospy.Duration(.05), self.scan_tick)

    def on_velocity(self, message):
        super().on_velocity(message)
        self.commands.append((message.twist.linear.x, message.twist.angular.z))

    def scan_tick(self, _event):
        if self.gyro_enabled:
            with self.lock:
                command = self.last_command
            yaw_rate = command.twist.angular.z if command is not None else 0.
            gyro = Imu()
            gyro.header.stamp, gyro.header.frame_id = rospy.Time.now(), "livox_frame"
            rate = gyro.angular_velocity
            rate.x, rate.y, rate.z = self.base_to_imu[2, :3] * yaw_rate
            gyro.angular_velocity_covariance = [.002, 0., 0., 0., .002, 0., 0., 0., .002]
            self.gyro.publish(gyro)
        if not self.scanning:
            return
        scan = LaserScan(angle_min=-math.pi, angle_max=math.pi - math.tau / 1440, angle_increment=math.tau / 1440,
                         range_min=.03, range_max=12.)
        scan.header.stamp = rospy.Time.now() - rospy.Duration(.10)
        scan.header.frame_id = "base_link"
        # Valid distant returns clear the former wall in both costmaps.
        scan.ranges = [scan.range_max - .1] * 1440
        with self.lock:
            wall_x, x, yaw = self.wall_x, self.x, self.yaw
        if wall_x is not None:
            for beam in range(len(scan.ranges)):
                dx = math.cos(yaw + scan.angle_min + beam * scan.angle_increment)
                if abs(dx) > 1e-8:
                    distance = (wall_x - x) / dx
                    if scan.range_min <= distance < scan.range_max:
                        scan.ranges[beam] = distance
        self.scan.publish(scan)


def direct_goal(x, y=0., timeout=18.):
    goal = NavigateDirectGoal(mode=NavigateDirectGoal.LOCAL_POSE, timeout=rospy.Duration.from_sec(timeout))
    goal.local_target.header.frame_id = "map"
    goal.local_target.pose.position.x, goal.local_target.pose.position.y = x, y
    goal.local_target.pose.orientation.z = 1.  # Arrival is position only.
    return goal


def go_goal(distance, timeout=10., *, disable_guard=False):
    return BaseGoGoal(distance_m=distance, max_speed_mps=.22, timeout=rospy.Duration.from_sec(timeout),
                      disable_guard=disable_guard)


def terminal(handle, code, state=None, stopped=False, timeout=22.):
    wait_for(handle.get_result, timeout)
    result = handle.get_result()
    assert result.code == getattr(result, code), (code, result)
    if state is not None:
        assert handle.get_goal_status() == state, (state, handle.get_goal_status(), result)
    if stopped:
        assert result.stop_valid and result.stopped, result
    return result


def active_motion(plant, handle):
    initial = plant.motion_count
    wait_for(lambda: plant.motion_count > initial or handle.get_result())
    assert handle.get_result() is None, handle.get_result()


def wall_present(plant, grid):
    # The 11.9 m background also creates lethal cells. Check the forward
    # centerline of the simulated vehicle on this odom-aligned local map.
    m = grid[-1]
    x, y, _ = point(plant)
    first, last = grid_cell(m, x, y), grid_cell(m, x + .8, y)
    assert first is not None and last is not None
    return 100 in m.data[first:last + 1]


def verify_actions(plant, clients, status, grid):
    go, turn, direct, planned, calibration = clients
    for distance in (.30, -.30):
        start = plant.x
        result = terminal(go.send_goal(go_goal(distance)), "SUCCESS", GoalStatus.SUCCEEDED, stopped=True)
        assert abs(result.traveled_m - distance) <= .03, result
        assert (plant.x - start) * distance > 0, (point(plant), start)
        assert any(vx * distance > 0. for vx, _ in plant.commands)

    for angle in (45., -45.):
        start = plant.yaw
        handle = turn.send_goal(BaseTurnGoal(angle_deg=angle, timeout=rospy.Duration(10)))
        result = terminal(handle, "SUCCESS", GoalStatus.SUCCEEDED, stopped=True)
        assert abs(result.turned_deg - angle) <= 3., result
        assert (plant.yaw - start) * angle < 0., (plant.yaw, start)

    relative = go.send_goal(go_goal(1.2))
    active_motion(plant, relative)
    invalid = terminal(go.send_goal(go_goal(math.nan)), "INVALID_GOAL", GoalStatus.REJECTED)
    assert math.isnan(invalid.traveled_m) and not invalid.stop_valid, invalid
    terminal(turn.send_goal(BaseTurnGoal(angle_deg=20.)), "BUSY")
    terminal(direct.send_goal(direct_goal(2.)), "BUSY")
    terminal(planned.send_goal(planned_goal(2.)), "HELD")
    retired = terminal(calibration.send_goal(NavigateToPointGoal()), "INVALID_GOAL", GoalStatus.REJECTED)
    assert not retired.stop_commanded, retired
    assert relative.get_result() is None
    relative.cancel()
    terminal(relative, "CANCELED", GoalStatus.PREEMPTED, stopped=True)

    timeout = go.send_goal(go_goal(2., timeout=.30))
    terminal(timeout, "TIMEOUT", stopped=True)
    navigate = direct.send_goal(direct_goal(plant.x + .60))
    terminal(navigate, "SUCCESS", GoalStatus.SUCCEEDED, stopped=True)

    with plant.lock:
        plant.wall_x = plant.x + .42
    wait_for(lambda: wall_present(plant, grid))
    terminal(direct.send_goal(direct_goal(plant.x + .8)), "BLOCKED", stopped=True)
    assert wall_present(plant, grid), "Stationary wall lost between consecutive guarded actions"
    terminal(go.send_goal(go_goal(.8)), "BLOCKED", stopped=True)
    footprint = rospy.get_param("/ugv/motion/footprint")
    with plant.lock:
        assert all(plant.x + x * math.cos(plant.yaw) - y * math.sin(plant.yaw) < plant.wall_x
                   for x, y in footprint), "The body reached the simulated wall"
        plant.wall_x = None
    wait_for(lambda: not wall_present(plant, grid))

    feedback = deque(maxlen=20)
    retry = direct.send_goal(direct_goal(plant.x + .8),
                             feedback_cb=lambda _, value: feedback.append(value))
    active_motion(plant, retry)
    plant.scanning = False
    wait_for(lambda: any(item.phase == item.PLANNING for item in feedback), 9.)
    assert retry.get_result() is None, retry.get_result()
    plant.scanning = True
    terminal(retry, "SUCCESS", GoalStatus.SUCCEEDED, stopped=True)

    stale = direct.send_goal(direct_goal(plant.x + 2.))
    active_motion(plant, stale)
    plant.scanning = False
    terminal(stale, "LOCALIZATION_UNAVAILABLE", stopped=True)
    # Lidar is still stale. Both unguarded actions use wheel/IMU feedback;
    # a subsequent guarded action must still require a fresh scan.
    result = terminal(go.send_goal(go_goal(-.25, disable_guard=True)), "SUCCESS", stopped=True)
    assert abs(result.traveled_m + .25) <= .03, result
    for angle in (30., -30.):
        result = terminal(turn.send_goal(BaseTurnGoal(angle_deg=angle, disable_guard=True)), "SUCCESS", stopped=True)
        assert abs(result.turned_deg - angle) <= 3., result
    terminal(go.send_goal(go_goal(.2)), "LOCALIZATION_UNAVAILABLE", stopped=True)

    imu_loss = go.send_goal(go_goal(1., disable_guard=True))
    active_motion(plant, imu_loss)
    plant.gyro_enabled = False
    terminal(imu_loss, "LOCALIZATION_UNAVAILABLE", stopped=True)
    terminal(turn.send_goal(BaseTurnGoal(angle_deg=30., disable_guard=True)),
             "LOCALIZATION_UNAVAILABLE", GoalStatus.REJECTED)
    plant.gyro_enabled = plant.scanning = True
    time.sleep(.6)

    held = go.send_goal(go_goal(1., disable_guard=True))
    active_motion(plant, held)
    assert rospy.ServiceProxy("/ugv/control/hold", Control)().accepted
    terminal(held, "HELD", stopped=True)
    wait_for(lambda: status[-1].hold and status[-1].stopped)
    held_epoch = status[-1].control_epoch
    assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
    wait_for(lambda: status[-1].control_epoch != held_epoch and not status[-1].hold and status[-1].stopped)

    mission = rospy.Publisher("/ugv/cmd_vel/mission", TwistStamped, queue_size=1)
    wait_for(mission.get_num_connections)
    takeover = go.send_goal(go_goal(1.))
    active_motion(plant, takeover)

    def send_mission(_event):
        zero = TwistStamped()
        zero.header.stamp, zero.header.frame_id = rospy.Time.now(), "base_link"
        mission.publish(zero)

    timer = rospy.Timer(rospy.Duration(.05), send_mission)
    try:
        terminal(takeover, "HELD", stopped=True)
        denied = go.send_goal(go_goal(.3))
        terminal(denied, "HELD")
    finally:
        timer.shutdown()
    time.sleep(.35)
    wait_for(lambda: status[-1].active_velocity_source == "zero" and status[-1].stopped)


def point(plant):
    with plant.lock:
        return plant.x, plant.y, plant.yaw


def verify_same_goal_id(plant, clients, status):
    _, _, _, planned, _ = clients
    goal_pub = rospy.Publisher("/ugv/navigate_direct/goal", NavigateDirectActionGoal, queue_size=1)
    stale_nav_speed = rospy.Publisher("/ugv/internal/nav_velocity", NavigationVelocity, queue_size=1)
    old_handle = planned.send_goal(planned_goal(plant.x + 2.))
    active_motion(plant, old_handle)
    stamp = rospy.Time.now()
    wait_for(lambda: status[-1].goal_id and status[-1].nav_goal_id)
    raw_id = status[-1].goal_id
    old_owner = status[-1].nav_goal_id
    wait_for(goal_pub.get_num_connections)
    wait_for(stale_nav_speed.get_num_connections)
    goal_pub.publish(NavigateDirectActionGoal(goal_id=GoalID(stamp=stamp, id=raw_id),
                                              goal=direct_goal(plant.x + 1.6)))
    terminal(old_handle, "REPLACED")
    wait_for(lambda: status[-1].goal_id == raw_id and status[-1].nav_goal_id not in ("", old_owner))
    old_handle.cancel()
    response = rospy.ServiceProxy("/ugv/internal/nav_authority", NavigationAuthority)(old_owner, False, 0)
    assert not response.accepted, response
    cursor = plant.x
    plant.commands.clear()
    for _ in range(4):
        stale = NavigationVelocity(goal_id=old_owner)
        stale.header.stamp, stale.header.frame_id = rospy.Time.now(), "base_link"
        stale.twist.linear.x = -.8
        stale_nav_speed.publish(stale)
        time.sleep(.07)
    assert plant.x > cursor, (point(plant), cursor, status[-1])
    assert all(vx >= 0. for vx, _ in tuple(plant.commands)), "The Mux forwarded a stale reverse command"
    wait_for(lambda: not status[-1].goal_id and status[-1].stop_valid and status[-1].stopped, timeout=18.)
    assert status[-1].last_goal_id == raw_id and status[-1].last_result_code == 0, status[-1]


def main():
    master = urlparse(rosgraph.get_master_uri())
    if master.hostname not in ("localhost", "127.0.0.1") or master.port in (None, 11311):
        raise RuntimeError("Use a dedicated loopback ROS Master on a non-field port")
    rospy.init_node("slicer_bt_motion_check")
    if rospy.get_param("/slicer_base_driver/mock", False) is not True:
        raise RuntimeError("The test requires the simulated driver on an isolated ROS Master")
    plant = MotionPlant()
    clients = [actionlib.ActionClient(name, kind) for name, kind in (
        ("/ugv/base/go", BaseGoAction), ("/ugv/base/turn", BaseTurnAction),
        ("/ugv/navigate_direct", NavigateDirectAction), ("/ugv/navigate", NavigateToPointAction),
        ("/ugv/calibrate_rtk", NavigateToPointAction),
    )]
    status, grid = deque(maxlen=1), deque(maxlen=1)
    rospy.Subscriber("/ugv/status", UgvStatus, status.append, queue_size=1)
    rospy.Subscriber("/ugv/internal/move_base/local_costmap/costmap", OccupancyGrid, grid.append, queue_size=1)
    footprint = rospy.get_param("/ugv/motion/footprint")

    def observed_corridors():
        occupancy = grid_occupancy(grid[-1]) if grid else None
        return occupancy is not None and all(swept_clear(point(plant), direction, 0., footprint, occupancy, .8)
                                             for direction in (-1., 1.))

    try:
        for client in clients:
            assert client.wait_for_server(rospy.Duration(8.)), "motion action is unavailable"
        wait_for(lambda: status and status[-1].pose_valid and status[-1].base_online and status[-1].stopped, 12.)
        rospy.wait_for_message("/ugv/internal/relative_odom", Odometry, timeout=8.)
        wait_for(observed_corridors, 12.)
        # A valid return beyond the body can still fall inside planner padding.
        with plant.lock:
            plant.wall_x = plant.x + max(x for x, _ in footprint) + .02
        wait_for(lambda: wall_present(plant, grid))
        with plant.lock:
            plant.wall_x = None
        wait_for(observed_corridors)
        assert plant.motion_count == 0
        assert rospy.ServiceProxy("/ugv/control/release", Control)().accepted
        wait_for(lambda: not status[-1].hold)
        verify_actions(plant, clients, status, grid)
        verify_same_goal_id(plant, clients, status)
        active = clients[0].send_goal(go_goal(.8))
        active_motion(plant, active)
        subprocess.run(["rosrun", "slicer_bringup", "quiesce_node.py", "--no-hold"], check=True, timeout=12.)
        terminal(active, "CANCELED", GoalStatus.PREEMPTED, stopped=True)
        print("ROS motion, per-goal Guard, stale IMU and scan, measured stop, Hold, mission and owner isolation passed")
    finally:
        plant.scan_timer.shutdown()
        plant.timer.shutdown()
        plant.scan_timer.join(timeout=1.)
        plant.timer.join(timeout=1.)


if __name__ == "__main__":
    main()
