#!/usr/bin/env python3
"""Produce finite navigation rays in the end-of-sweep MID360 frame."""

from collections import deque
import math
import struct

import genpy
import numpy as np
import rospy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
import tf2_ros
import yaml


LIDAR_FRAME = 'laser_link'
BASE_FRAME = 'base_link'
MOTION_FRAME = 'odom'

# Livox ROS1 CustomPoint is a packed 19-byte record. Decode the whole sweep
# without allocating a Python message per point (from adf4a62).
LIVOX_MESSAGE_MD5 = 'e4d6829bdfe657cb6c21a746c86b21a6'
LIVOX_POINT = np.dtype([
    ('offset_time', '<u4'), ('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
    ('reflectivity', 'u1'), ('tag', 'u1'), ('line', 'u1'),
])


def packed_message_type(message_type):
    if message_type._md5sum != LIVOX_MESSAGE_MD5:
        raise RuntimeError('Unexpected Livox CustomMsg wire definition')

    class PackedLivoxMessage(message_type):
        __slots__ = ('records',)

        def deserialize(self, payload):
            try:
                seq, secs, nsecs, frame_length = struct.unpack_from('<IIII', payload)
                prefix_offset = 16 + frame_length
                frame = payload[16:prefix_offset].decode('utf-8')
                self.timebase, self.point_num, self.lidar_id, count = struct.unpack_from(
                    '<QIB3xI', payload, prefix_offset)
                points = np.frombuffer(payload, dtype=LIVOX_POINT, offset=prefix_offset + 20)
                if len(points) != count:
                    raise ValueError('Livox point array size does not match its header')
            except (struct.error, ValueError) as error:
                raise genpy.DeserializationError(str(error)) from error
            self.header = Header(seq=seq, stamp=rospy.Time(secs, nsecs), frame_id=frame)
            self.records = np.column_stack([points[key] for key in ('x', 'y', 'z', 'offset_time', 'tag', 'line')])
            return self

    return PackedLivoxMessage


def rotate(points, quaternion):
    axis = quaternion[..., :3]
    twice_cross = 2 * np.cross(axis, points)
    return points + quaternion[..., 3, None] * twice_cross + np.cross(axis, twice_cross)


def interpolate_rotation(fractions, first, last):
    amount = fractions[:, None]
    dot = float(np.dot(first, last))
    if dot < 0:
        last, dot = -last, -dot
    if dot > .9995:
        interpolated = (1 - amount) * first + amount * last
        return interpolated / np.linalg.norm(interpolated, axis=1, keepdims=True)
    angle = math.acos(dot)
    return (np.sin((1 - amount) * angle) * first + np.sin(amount * angle) * last) / math.sin(angle)


def deskew(points, fractions, first, last):
    """Express the return and its acquisition origin in sweep-end laser_link."""
    first_xyz, first_q = first
    last_xyz, last_q = last
    rotations = interpolate_rotation(fractions, first_q, last_q)
    offset = (1 - fractions[:, None]) * (first_xyz - last_xyz)
    inverse_end = last_q * [-1, -1, -1, 1]
    return rotate(rotate(points, rotations) + offset, inverse_end), rotate(offset, inverse_end)


def transform_pose(stamped):
    p, q = stamped.transform.translation, stamped.transform.rotation
    position = np.array([p.x, p.y, p.z])
    rotation = np.array([q.x, q.y, q.z, q.w])
    magnitude = np.linalg.norm(rotation)
    if not np.isfinite(position).all() or not np.isfinite(magnitude) or magnitude == 0:
        raise ValueError('Invalid LiDAR transform')
    return position, rotation / magnitude


class RawScanProjector:
    def __init__(self, config):
        self.config = config
        self.crop_min = np.asarray(config['crop_min'], dtype=float)
        self.crop_max = np.asarray(config['crop_max'], dtype=float)
        if (self.crop_min.shape != (3,) or self.crop_max.shape != (3,)
                or not np.isfinite([self.crop_min, self.crop_max]).all()
                or not np.all(self.crop_min < self.crop_max)):
            raise ValueError('The self-filter needs two ordered finite XYZ corners in base_link')
        self.bin_count = int(config['scan_bins'])
        self.angle_min = -math.pi
        self.angle_increment = math.tau / self.bin_count

    def foremost(self, directions, publishable, blockers):
        radius = np.hypot(directions[:, 0], directions[:, 1])
        angles = np.arctan2(directions[:, 1], directions[:, 0])
        bins = np.floor((angles - self.angle_min) / self.angle_increment + .5).astype(int) % self.bin_count
        indices = np.flatnonzero((radius > 0) & blockers)
        # At equal range a blocked return wins, so it cannot create a clearing ray.
        ordered = indices[np.lexsort((publishable[indices], radius[indices], bins[indices]))]
        _, first = np.unique(bins[ordered], return_index=True)
        nearest = ordered[first]
        visible = nearest[publishable[nearest]]
        return visible, bins[visible], radius[visible]

    def project(self, records, mount, first, last, duration_ns):
        xyz = records[:, :3]
        valid = np.isfinite(xyz).all(axis=1) & np.any(xyz != 0, axis=1)
        points = xyz[valid]
        kept = records[valid]
        tags = kept[:, 4].astype(np.uint8) & 0x30
        quality = ((tags == 0) | (tags == 0x10)) & (kept[:, 5] < self.config['scan_lines'])
        mount_xyz, mount_q = mount
        acquired_base = rotate(points, mount_q) + mount_xyz
        cropped = np.all((acquired_base >= self.crop_min) & (acquired_base < self.crop_max), axis=1)

        fractions = kept[:, 3] / duration_ns if duration_ns else np.zeros(len(points))
        aligned, origins = deskew(points, fractions, first, last)
        height = (rotate(aligned, mount_q) + mount_xyz)[:, 2]
        radius = np.hypot(aligned[:, 0], aligned[:, 1])
        in_height = (height >= self.config['min_height']) & (height <= self.config['max_height'])
        in_range = (radius >= self.config['range_min']) & (radius < self.config['range_max'])
        publishable = quality & ~cropped & in_height & in_range
        blockers = in_height | cropped | ~quality | ~in_range

        # A return must be visible along the physical acquisition direction
        # and from the common scan-end origin before it can mark or clear.
        visible, _, _ = self.foremost(aligned - origins, publishable, blockers)
        publishable.fill(False)
        publishable[visible] = True
        _, bins, ranges = self.foremost(aligned, publishable, blockers)
        scan = np.full(self.bin_count, np.nan)
        scan[bins] = ranges
        return scan

    def packet(self, message, lookup):
        header = message.header
        if header.frame_id != LIDAR_FRAME or header.stamp.is_zero() or not len(message.records):
            return None
        duration_ns = int(np.max(message.records[:, 3]))
        end = header.stamp + rospy.Duration(0, duration_ns)
        mount = transform_pose(lookup(BASE_FRAME, LIDAR_FRAME, header.stamp))
        first = transform_pose(lookup(MOTION_FRAME, LIDAR_FRAME, header.stamp))
        last = transform_pose(lookup(MOTION_FRAME, LIDAR_FRAME, end)) if duration_ns else first
        ranges = self.project(message.records, mount, first, last, duration_ns)
        return LaserScan(header=Header(stamp=end, frame_id=LIDAR_FRAME), angle_min=self.angle_min,
                         angle_max=self.angle_min + (self.bin_count - 1) * self.angle_increment,
                         angle_increment=self.angle_increment, time_increment=0.,
                         range_min=self.config['range_min'], range_max=self.config['range_max'],
                         scan_time=duration_ns * 1e-9, ranges=ranges.tolist())


def main():
    from livox_ros_driver2.msg import CustomMsg

    rospy.init_node('slicer_raw_obstacle_scan')
    with open(rospy.get_param('~config_file'), encoding='utf-8') as stream:
        projector = RawScanProjector(yaml.safe_load(stream))
    tf_buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tf_buffer)
    publisher = rospy.Publisher('/ugv/internal/obstacle_scan', LaserScan, queue_size=1)
    pending = deque(maxlen=1)

    def lookup(target, source, stamp):
        return tf_buffer.lookup_transform(target, source, stamp, rospy.Duration(.15))

    def project_pending(_event):
        try:
            message = pending.popleft()
        except IndexError:
            return
        try:
            scan = projector.packet(message, lookup)
        except (tf2_ros.TransformException, ValueError) as error:
            rospy.logwarn_throttle(5, 'Raw navigation scan skipped: %s', error)
            return
        if scan is not None:
            publisher.publish(scan)

    # The sweep-end TF can arrive after ingestion. Keep only the latest packet
    # while the worker waits for the matching transform.
    subscriber = rospy.Subscriber('/livox/lidar', packed_message_type(CustomMsg), pending.append,
                                  queue_size=1, buff_size=1 << 20, tcp_nodelay=True)
    worker = rospy.Timer(rospy.Duration(.01), project_pending, reset=True)
    rospy.spin()


if __name__ == '__main__':
    main()
