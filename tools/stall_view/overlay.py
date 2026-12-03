#!/usr/bin/env python3
"""Expose hard/unknown local cells and optional reconstructions to RViz."""
import argparse
from bisect import bisect_left
from collections import defaultdict
import csv
from math import cos, sin

from geometry_msgs.msg import Point, Point32, PolygonStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from slicer_base.guard_debug import sweep_marker
from slicer_base.motion_guard import GuardTrace, MotionGuard, MotionLimits, body_twist_between
from slicer_interfaces.msg import NavigationVelocity
from std_msgs.msg import Header
from tf.transformations import euler_from_quaternion
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray
import yaml


MOVE_BASE = "/ugv/internal/move_base"
VIEW = "/stall_view"
POINT_FIELDS = [PointField(name, offset, PointField.FLOAT32, 1)
                for name, offset in (("x", 0), ("y", 4), ("z", 8))]


def planar_pose(pose):
    q = pose.orientation
    yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
    return pose.position.x, pose.position.y, yaw


def cells_cloud(header, indices, origin, resolution, elevation):
    ox, oy, theta = origin
    y, x = (indices + .5) * resolution
    c, s = cos(theta), sin(theta)
    xyz = np.empty((len(x), 3), dtype="<f4")
    xyz[:, 0] = ox + c*x - s*y
    xyz[:, 1] = oy + s*x + c*y
    xyz[:, 2] = elevation
    return PointCloud2(header=header, height=1, width=len(x), fields=POINT_FIELDS,
                      point_step=12, row_step=12*len(x), data=xyz.tobytes(), is_dense=True)


def polygon(stamp, vertices, padding):
    message = PolygonStamped(header=Header(stamp=stamp, frame_id="base_link"))
    message.polygon.points = [
        Point32(x + np.sign(x)*padding, y + np.sign(y)*padding, .03)
        for x, y in vertices
    ]
    return message


def draw_marker(frame, stamp, name, index, color, width, points):
    marker = Marker(header=Header(frame_id=frame, stamp=stamp), ns=name, id=index,
                    type=Marker.LINE_LIST, action=Marker.ADD, lifetime=rospy.Duration(.7))
    marker.pose.orientation.w = 1
    marker.scale.x = width
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    marker.points = points
    return marker


class Rollouts:
    def __init__(self, path, variant, arm, time_origin):
        self.time_origin = time_origin
        self.frames = {}
        if path:
            paths = defaultdict(lambda: defaultdict(list))
            colors = {}
            with open(path, newline="", encoding="utf-8") as stream:
                for row in csv.DictReader(stream):
                    if row["grid_variant"] != variant or row["arm"] != arm:
                        continue
                    stamp = float(row["bag_time_s"])
                    key = row["candidate_id"]
                    paths[stamp][key].append(Point(float(row["x"]), float(row["y"]), .075))
                    colors[stamp, key] = row["legal"].lower() in ("1", "true")
            for stamp, candidates in paths.items():
                legal, rejected = [], []
                for key, geometry in candidates.items():
                    lines = legal if colors[stamp, key] else rejected
                    for a, b in zip(geometry, geometry[1:]):
                        lines.extend((a, b))
                self.frames[stamp] = (legal, rejected)
        self.times = sorted(self.frames)

    def markers(self, now):
        target = now.to_sec() - self.time_origin
        i = bisect_left(self.times, target)
        choices = self.times[max(i-1, 0):i+1]
        if not choices:
            return MarkerArray()
        best = min(choices, key=lambda stamp: abs(stamp-target))
        if abs(best-target) > .22:
            return MarkerArray()
        legal, rejected = self.frames[best]
        return MarkerArray([
            draw_marker("odom", now, "replayed_legal", 0, (.25, .97, .45, .8), .008, legal),
            draw_marker("odom", now, "replayed_rejected", 1, (1., .35, .15, .42), .004, rejected),
        ])


class Overlay:
    def __init__(self, args):
        self.classes = (("lethal", 100, .055), ("inscribed", 99, .045), ("unknown", -1, .02))
        self.cells = {name: rospy.Publisher(f"{VIEW}/{name}", PointCloud2, queue_size=1, latch=True)
                      for name, _, _ in self.classes}
        self.rollouts = Rollouts(args.rollouts, args.variant, args.arm, args.start_stamp)
        self.candidates = rospy.Publisher(f"{VIEW}/replayed_dwa", MarkerArray, queue_size=1)
        self.motion = None
        self.observed = self.request = self.previous = None
        if args.motion:
            with open(args.motion, encoding="utf-8") as stream:
                self.motion = MotionGuard(MotionLimits(yaml.safe_load(stream)))
            self.padding = args.padding
            self.transforms = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.transforms)
            self.guard = rospy.Publisher(f"{VIEW}/replayed_guard", MarkerArray, queue_size=1)
            self.footprint = rospy.Publisher(f"{VIEW}/replayed_footprint", PolygonStamped, queue_size=1, latch=True)
            self.padded = rospy.Publisher(f"{VIEW}/replayed_padded_footprint", PolygonStamped, queue_size=1, latch=True)
            self.last_lio = None
            rospy.Subscriber("/lio/odom", Odometry, self.observe, queue_size=1)
            rospy.Subscriber("/ugv/internal/nav_velocity", NavigationVelocity, self.receive_request, queue_size=1)
            rospy.Subscriber("/ugv/internal/body_velocity", TwistStamped, self.receive_output, queue_size=1)
        rospy.Subscriber(f"{MOVE_BASE}/local_costmap/costmap", OccupancyGrid, self.draw, queue_size=1)

    def observe(self, message):
        stamp = message.header.stamp
        pose = planar_pose(message.pose.pose)
        if self.last_lio:
            previous_stamp, previous = self.last_lio
            elapsed = (stamp - previous_stamp).to_sec()
            if 0 < elapsed <= .5:
                self.observed = stamp, body_twist_between(previous, pose, elapsed)
        self.last_lio = stamp, pose

    def receive_request(self, message):
        self.request = message.header.stamp, (message.twist.linear.x, message.twist.angular.z)

    def receive_output(self, message):
        self.previous = message.header.stamp, (message.twist.linear.x, message.twist.angular.z)

    def draw(self, message):
        info = message.info
        values = np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width)
        origin = planar_pose(info.origin)
        for name, value, z in self.classes:
            self.cells[name].publish(cells_cloud(message.header, np.asarray(np.nonzero(values == value)),
                                                 origin, info.resolution, z))
        candidates = self.rollouts.markers(message.header.stamp)
        if candidates.markers:
            self.candidates.publish(candidates)
        if self.motion:
            self.draw_reconstruction(message, origin)

    def draw_reconstruction(self, message, origin):
        stamp = message.header.stamp
        footprint = self.motion.limits.footprint
        self.footprint.publish(polygon(stamp, footprint, 0.))
        self.padded.publish(polygon(stamp, footprint, self.padding))
        sources = (self.observed, self.request, self.previous)
        if any(sample is None or not -.1 <= (stamp - sample[0]).to_sec() < .30 for sample in sources):
            return
        try:
            tf = self.transforms.lookup_transform(message.header.frame_id, "base_link", rospy.Time(0)).transform
        except tf2_ros.TransformException:
            return
        q = tf.rotation
        pose = (tf.translation.x, tf.translation.y, euler_from_quaternion([q.x, q.y, q.z, q.w])[2])
        info = message.info
        grid = dict(origin=origin, width=info.width, height=info.height,
                    resolution=info.resolution, data=message.data)
        trace = GuardTrace()
        self.motion.command(self.request[1], self.previous[1], .05, pose, self.observed[1], grid, stamp, trace)
        markers = [
            sweep_marker(stamp, message.header.frame_id, name, sweep, footprint, name == trace.trigger)
            for name, sweep in trace.checks.items()
        ]
        if markers:
            self.guard.publish(MarkerArray(markers))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motion", help="recorded motion YAML for reconstructed Guard sweeps")
    parser.add_argument("--padding", type=float, default=.03, help="recorded local footprint padding")
    parser.add_argument("--rollouts", help="CSV of optional native DWA replay trajectories")
    parser.add_argument("--variant", default="before", help="CSV grid_variant to display")
    parser.add_argument("--arm", default="baseline_low", help="CSV ablation arm to display")
    parser.add_argument("--start-stamp", type=float, default=0., help="bag start epoch seconds")
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node("slicer_stall_view")
    overlay = Overlay(args)
    rospy.spin()


if __name__ == "__main__":
    main()
