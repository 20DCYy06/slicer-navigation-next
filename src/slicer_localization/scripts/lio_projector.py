#!/usr/bin/env python3
"""Project FAST-LIO into a fixed planar chassis reference without publishing TF."""
import math

import numpy as np
import rospy
from geometry_msgs.msg import QuaternionStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_matrix, quaternion_from_euler, quaternion_from_matrix, quaternion_matrix

from slicer_localization.sensor_frames import mounting_transforms


class LioProjector:
    def __init__(self):
        _, base_to_imu = mounting_transforms()
        self.imu_to_base = np.linalg.inv(base_to_imu)
        self.variances = rospy.get_param("~lio_pose_variance")
        self.origin = None
        self.last_stamp = rospy.Time()
        self.last_planar_pose = None
        self.local = rospy.Publisher("/lio/odom", Odometry, queue_size=5)
        self.map_reference = rospy.Publisher("/lio/map_reference", Odometry, queue_size=5)
        self.global_motion = rospy.Publisher("/lio/global_motion", TwistWithCovarianceStamped, queue_size=5)
        self.base_attitude = rospy.Publisher("/lio/base_attitude", QuaternionStamped, queue_size=5)
        self.input = rospy.Subscriber("/Odometry", Odometry, self.project, queue_size=5)

    def project(self, msg):
        if (msg.header.frame_id != "camera_init" or msg.child_frame_id != "body"
                or msg.header.stamp <= self.last_stamp):
            return
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        xyz = [position.x, position.y, position.z]
        rotation = [q.x, q.y, q.z, q.w]
        if not np.all(np.isfinite(xyz + rotation)) or not .99 < np.linalg.norm(rotation) < 1.01:
            return
        world_to_imu = quaternion_matrix(rotation)
        world_to_imu[:3, 3] = xyz
        world_to_base = world_to_imu @ self.imu_to_base
        if self.origin is None:
            initial_yaw = euler_from_matrix(world_to_base)[2]
            world_to_origin = quaternion_matrix(quaternion_from_euler(0, 0, initial_yaw))
            world_to_origin[:3, 3] = world_to_base[:3, 3]
            self.origin = np.linalg.inv(world_to_origin)

        stamp = msg.header.stamp
        # Keep the original session origin, but don't replay stale motion into
        # either EKF after a backlog. Use the same LIO age as the motion guard.
        if (rospy.Time.now() - stamp).to_sec() > .5:
            return
        origin_to_base = self.origin @ world_to_base
        yaw = euler_from_matrix(origin_to_base)[2]
        x, y = map(float, origin_to_base[:2, 3])
        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = "odom"
        out.child_frame_id = "base_link"
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        orientation = out.pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = quaternion_from_euler(0, 0, yaw)
        for index in range(6):
            out.pose.covariance[index * 7] = 1e6
        for index, variance in zip((0, 7, 35), self.variances):
            out.pose.covariance[index] = variance
        self.local.publish(out)
        out.header.frame_id = "map"
        self.map_reference.publish(out)

        attitude = QuaternionStamped()
        attitude.header.stamp = stamp
        attitude.header.frame_id = "odom"
        q = attitude.quaternion
        q.x, q.y, q.z, q.w = quaternion_from_matrix(origin_to_base)
        self.base_attitude.publish(attitude)

        elapsed = stamp - self.last_stamp
        seconds = elapsed.to_sec()
        if self.last_planar_pose is not None and .02 <= seconds <= .25:
            self.publish_motion(x, y, yaw, seconds, self.last_stamp + elapsed * .5)
        self.last_planar_pose = x, y, yaw
        self.last_stamp = stamp

    def publish_motion(self, x, y, yaw, seconds, stamp):
        last_x, last_y, last_yaw = self.last_planar_pose
        delta_yaw = math.remainder(yaw - last_yaw, math.tau)
        middle_yaw = last_yaw + .5 * delta_yaw
        cosine, sine = math.cos(middle_yaw), math.sin(middle_yaw)
        dx, dy = x - last_x, y - last_y

        motion = TwistWithCovarianceStamped()
        motion.header.stamp = stamp
        motion.header.frame_id = "base_link"
        motion.twist.twist.linear.x = (cosine * dx + sine * dy) / seconds
        motion.twist.twist.linear.y = (-sine * dx + cosine * dy) / seconds
        motion.twist.twist.angular.z = delta_yaw / seconds
        for index in range(6):
            motion.twist.covariance[index * 7] = 1e6
        # Consecutive LIO pose errors are correlated. Use the stationary
        # increment spread from the 064123 replay. At 10 Hz these standard
        # deviations are 0.02 m/s and 0.007 rad/s.
        for index, std in zip((0, 7, 35), (.002, .002, .0007)):
            motion.twist.covariance[index] = (std / seconds) ** 2
        self.global_motion.publish(motion)


if __name__ == "__main__":
    rospy.init_node("slicer_lio_projector")
    projector = LioProjector()
    rospy.spin()
