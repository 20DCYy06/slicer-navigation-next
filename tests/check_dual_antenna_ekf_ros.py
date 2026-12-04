#!/usr/bin/env python3
"""Exercise dual-antenna corrections with hardware disabled and real Noetic EKFs.

On a dedicated loopback ROS Master, start localization.launch with
start_lio:=false using the candidate workspace, then run this script.
"""

from collections import deque
import math
import os
from urllib.parse import urlsplit

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rospy
from std_msgs.msg import Bool
import tf2_ros


def set_yaw(quaternion, yaw):
    quaternion.z, quaternion.w = math.sin(yaw / 2), math.cos(yaw / 2)


def yaw(quaternion):
    return math.atan2(2 * quaternion.w * quaternion.z, 1 - 2 * quaternion.z ** 2)


def near_yaw(actual, expected, tolerance):
    return abs(math.remainder(actual - expected, math.tau)) < tolerance


class Inputs:
    def __init__(self):
        self.lio = rospy.Publisher('/Odometry', Odometry, queue_size=5)
        self.wheel = rospy.Publisher('/ugv/internal/wheel_odom', Odometry, queue_size=5)
        self.active = rospy.Publisher('/ugv/localization/absolute_heading_active', Bool,
                                      queue_size=1, latch=True)
        self.gnss_yaw = rospy.Publisher('/ugv/localization/gnss_yaw', PoseWithCovarianceStamped, queue_size=5)
        self.gnss_xy = rospy.Publisher('/ugv/localization/gnss_xy', PoseWithCovarianceStamped, queue_size=5)
        self.active.publish(False)
        # The recorded FAST-LIO pose is at the IMU. Simulate the chassis
        # spinning about its origin using the candidate's planar IMU offset.
        laser_x, laser_y, _ = rospy.get_param('/slicer_lio_projector/base_to_laser/translation')
        imu_laser_x, imu_laser_y, _ = rospy.get_param('/slicer_lio_projector/fast_lio/mapping/extrinsic_T')
        self.imu_x, self.imu_y = laser_x - imu_laser_x, laser_y - imu_laser_y

    def run(self, seconds, chassis, heading=None, xy=None, delay=0.0):
        rate = rospy.Rate(20)
        history = deque()
        for step in range(round(seconds * 20)):
            t = step / 20
            stamp = rospy.Time.now()
            x, y, angle, forward_speed = chassis(t)
            lio = Odometry(child_frame_id='body')
            lio.header.frame_id, lio.header.stamp = 'camera_init', stamp
            lio.pose.pose.position.x = x + self.imu_x * math.cos(angle) - self.imu_y * math.sin(angle)
            lio.pose.pose.position.y = y + self.imu_x * math.sin(angle) + self.imu_y * math.cos(angle)
            set_yaw(lio.pose.pose.orientation, angle)
            self.lio.publish(lio)

            wheel = Odometry(child_frame_id='base_link')
            wheel.header.frame_id, wheel.header.stamp = 'odom', stamp
            wheel.twist.twist.linear.x = forward_speed
            wheel.twist.covariance[0] = .01
            self.wheel.publish(wheel)

            history.append((t, stamp))
            if step % 4 == 0 and t >= delay:
                while len(history) > 1 and history[1][0] <= t - delay + 1e-9:
                    history.popleft()
                observed_at, measured_stamp = history[0]
                if heading is not None:
                    message = PoseWithCovarianceStamped()
                    message.header.frame_id, message.header.stamp = 'map', measured_stamp
                    set_yaw(message.pose.pose.orientation, heading(observed_at))
                    message.pose.covariance[35] = math.radians(2) ** 2
                    self.gnss_yaw.publish(message)
                if xy is not None:
                    message = PoseWithCovarianceStamped()
                    message.header.frame_id, message.header.stamp = 'map', measured_stamp
                    message.pose.pose.position.x, message.pose.pose.position.y = xy(observed_at)
                    message.pose.pose.orientation.w = 1
                    message.pose.covariance[0] = message.pose.covariance[7] = .03 ** 2
                    self.gnss_xy.publish(message)
            rate.sleep()


def estimate(history):
    assert history, 'EKF did not publish filtered odometry'
    pose = history[-1].pose.pose
    return pose.position.x, pose.position.y, yaw(pose.orientation)


def main():
    uri = urlsplit(os.environ.get('ROS_MASTER_URI', ''))
    if uri.hostname != '127.0.0.1' or uri.port in (11311, None):
        raise SystemExit('Use a dedicated loopback ROS Master')
    rospy.init_node('isolated_dual_antenna_ekf_check')
    local, global_pose = deque(maxlen=128), deque(maxlen=128)
    subscribers = [rospy.Subscriber('/odom', Odometry, local.append),
                   rospy.Subscriber('/odometry/global', Odometry, global_pose.append)]
    transforms = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(transforms)
    inputs = Inputs()
    still = lambda _t: (0.0, 0.0, 0.0, 0.0)
    inputs.run(1.2, still)
    assert all(abs(value) < .02 for value in estimate(local)), estimate(local)
    assert all(abs(value) < .02 for value in estimate(global_pose)), estimate(global_pose)

    inputs.active.publish(True)
    inputs.run(2.4, still, heading=lambda _t: .60, xy=lambda _t: (.13, -.06), delay=.15)
    corrected = estimate(global_pose)
    assert near_yaw(corrected[2], .60, .055), corrected
    assert math.dist(corrected[:2], (.13, -.06)) < .045, corrected
    assert all(abs(value) < .02 for value in estimate(local)), estimate(local)
    map_to_odom = transforms.lookup_transform('map', 'odom', rospy.Time(), rospy.Duration(1)).transform
    assert near_yaw(yaw(map_to_odom.rotation), .60, .055), map_to_odom

    # Heading outage while turning and driving. Relative LIO should move the
    # global yaw from its corrected baseline, rather than undo the correction.
    inputs.run(1.5, lambda t: (0.0, 0.0, min(.40, .40 * t), 0.0), xy=lambda _t: (.13, -.06))
    assert near_yaw(estimate(local)[2], .40, .055), estimate(local)
    assert near_yaw(estimate(global_pose)[2], 1.00, .08), estimate(global_pose)

    def forward(t):
        distance = min(t, 1.0) * .30
        return distance * math.cos(.40), distance * math.sin(.40), .40, .30 if t < 1 else 0.0

    inputs.run(1.5, forward)
    expected_xy = .13 + .30 * math.cos(1.0), -.06 + .30 * math.sin(1.0)
    outage = estimate(global_pose)
    assert math.dist(outage[:2], expected_xy) < .075, outage
    assert near_yaw(outage[2], 1.00, .08), outage

    inputs.run(1.8, lambda _t: forward(1.5), heading=lambda _t: 1.18,
               xy=lambda _t: expected_xy, delay=.15)
    recovered = estimate(global_pose)
    assert near_yaw(recovered[2], 1.18, .055), recovered
    assert near_yaw(estimate(local)[2], .40, .055), estimate(local)

    # Keep turning while 5 Hz heading samples arrive 150 ms after measurement.
    # Compare both estimators at the same epoch, including the +/-180 degree wrap.
    def turn(t):
        x, y, _, _ = forward(1.5)
        return x, y, .40 + .9 * t, 0.0

    inputs.run(2.65, turn, heading=lambda t: 1.18 + .9 * t, xy=lambda _t: expected_xy, delay=.15)
    local_samples = {sample.header.stamp.to_nsec(): yaw(sample.pose.pose.orientation) for sample in tuple(local)}
    matches = [(yaw(sample.pose.pose.orientation), local_samples[sample.header.stamp.to_nsec()])
               for sample in tuple(global_pose) if sample.header.stamp.to_nsec() in local_samples]
    assert len(matches) >= 12, 'insufficient matched local and global EKF samples'
    assert matches[-1][0] < -2.5, matches[-1]
    errors = sorted(abs(math.remainder(global_yaw - local_yaw - .78, math.tau))
                    for global_yaw, local_yaw in matches[-12:])
    assert errors[10] < .075, errors
    assert all(a.header.stamp < b.header.stamp for a, b in zip(tuple(local), tuple(local)[1:]))
    print(f'Global yaw before outage {corrected[2]:.3f}, through outage {outage[2]:.3f}, '
          f'after recovery {recovered[2]:.3f} rad. Local odometry remained continuous. '
          f'Turning heading error with delay: second largest of last 12 matched samples {errors[10]:.3f} rad.')


if __name__ == '__main__':
    main()
