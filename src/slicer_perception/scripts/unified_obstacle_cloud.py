#!/usr/bin/env python3
"""Project one MID360 observation into marking, clearing, and compatibility scans."""
from collections import deque
import math
import struct
from typing import NamedTuple, Optional

import genpy
import numpy as np
import rospy
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Header
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray
import yaml


LIDAR_FRAME = 'laser_link'
BASE_FRAME = 'base_link'
MOTION_FRAME = 'odom'


# Noetic Livox CustomPoint is a packed 19-byte record. Keep the transport's
# normal ROS type and MD5 negotiation and avoid allocating a Python object per ray.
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
                    raise ValueError('Livox point array size does not match the wire header')
            except (struct.error, ValueError) as err:
                raise genpy.DeserializationError(str(err)) from err
            self.header = Header(seq=seq, stamp=rospy.Time(secs, nsecs), frame_id=frame)
            self.records = np.column_stack([points[k] for k in ('x', 'y', 'z', 'offset_time', 'tag', 'line')])
            return self

    return PackedLivoxMessage
XYZ_FIELDS = [PointField(name=axis, offset=4*index, datatype=PointField.FLOAT32, count=1)
              for index, axis in enumerate('xyz')]
RAY_FIELDS = XYZ_FIELDS + [
    PointField(name='origin_' + axis, offset=12 + 4*index, datatype=PointField.FLOAT32, count=1)
    for index, axis in enumerate('xyz')
]
VOXEL_KEY_DTYPE = np.dtype([(axis, np.int64) for axis in 'xyz'])


def rotate(points, quaternion):
    """Rotate row-vector points by corresponding unit XYZW quaternions."""
    axis = quaternion[..., :3]
    twice_cross = 2 * np.cross(axis, points)
    return points + quaternion[..., 3, None] * twice_cross + np.cross(axis, twice_cross)


def interpolate_rotation(fractions, first, last):
    amount = fractions[:, None]
    dot = np.dot(first, last)
    if dot < 0:
        last = -last
        dot = -dot
    if dot > .9995:
        interpolated = (1 - amount) * first + amount * last
        return interpolated / np.linalg.norm(interpolated, axis=1, keepdims=True)
    angle = math.acos(dot)
    return (np.sin((1 - amount) * angle) * first + np.sin(amount * angle) * last) / math.sin(angle)


def deskew(points, fractions, first, last):
    """Transform endpoints and acquisition origins into the scan-end LiDAR frame."""
    first_xyz, first_q = first
    last_xyz, last_q = last
    rotations = interpolate_rotation(fractions, first_q, last_q)
    motion_from_end = (1 - fractions[:, None]) * (first_xyz - last_xyz)
    inverse_last = last_q * [-1, -1, -1, 1]
    aligned = rotate(rotate(points, rotations) + motion_from_end, inverse_last)
    return aligned, rotate(motion_from_end, inverse_last)


def transform_pose(stamped):
    p, q = stamped.transform.translation, stamped.transform.rotation
    position = np.array([p.x, p.y, p.z])
    rotation = np.array([q.x, q.y, q.z, q.w])
    magnitude = np.linalg.norm(rotation)
    if not np.isfinite(position).all() or not np.isfinite(magnitude) or magnitude == 0:
        raise ValueError("Invalid transform for raw near-field cloud")
    return position, rotation / magnitude


class ProjectedScan(NamedTuple):
    raw: Optional[np.ndarray]
    removed: Optional[np.ndarray]
    marking: np.ndarray
    clearing: np.ndarray
    clearing_origins: np.ndarray
    scan: np.ndarray
    scan_time: float


def crop_boxes(config):
    boxes = []
    for spec in config.get('crop_boxes', []):
        name = spec['name']
        low, high = np.asarray(spec['min'], dtype=float), np.asarray(spec['max'], dtype=float)
        if (not name or low.shape != (3,) or high.shape != (3,)
                or not np.isfinite(low).all() or not np.isfinite(high).all()
                or not np.all(low < high)):
            raise ValueError(f'Invalid crop box {name}: require two finite XYZ corners with min < max')
        boxes.append((name, low, high))
    if len({box[0] for box in boxes}) != len(boxes):
        raise ValueError('Crop box names must be unique')
    return boxes


def voxel_mask(config):
    spec = config.get('voxel_mask')
    if spec is None:
        return None, set()
    resolution = float(spec['resolution'])
    cells = np.asarray(spec['cells'], dtype=float)
    if (not math.isfinite(resolution) or resolution <= 0
            or (cells.size and (cells.ndim != 2 or cells.shape[1] != 3))
            or not np.isfinite(cells).all() or not np.all(np.floor(cells) == cells)):
        raise ValueError('Invalid voxel mask: require a finite positive resolution and integer XYZ indices')
    return resolution, {tuple(cell) for cell in cells.astype(int).reshape(-1, 3)}


def make_cloud(stamp, points, fields=XYZ_FIELDS):
    packed = np.ascontiguousarray(points, dtype='<f4')
    stride = 4 * len(fields)
    return PointCloud2(header=Header(stamp=stamp, frame_id=LIDAR_FRAME), height=1, width=len(packed),
                       fields=fields, is_bigendian=False, point_step=stride, row_step=stride*len(packed),
                       is_dense=False, data=packed.tobytes())


def make_clearing_cloud(stamp, frame):
    return make_cloud(stamp, np.column_stack((frame.clearing, frame.clearing_origins)), RAY_FIELDS)


class UnifiedProjector:
    def __init__(self, scan, config, scan_lines):
        self.scan = scan
        self.boxes = crop_boxes(config)
        self.voxel_resolution, self.voxels = voxel_mask(config)
        if self.voxels:
            cells = np.asarray(sorted(self.voxels), dtype=np.int64)
            self.voxel_bounds = (cells.min(axis=0), cells.max(axis=0))
            self.sorted_voxel_keys = cells.view(VOXEL_KEY_DTYPE).ravel()
        self.scan_lines = int(scan_lines)
        if self.scan_lines <= 0:
            raise ValueError('Invalid LiDAR scan line count')
        self.angle_min = float(scan['angle_min'])
        self.angle_increment = float(scan['angle_increment'])
        span = float(scan['angle_max']) - self.angle_min
        if not math.isfinite(span) or not math.isfinite(self.angle_increment) or not 0 < self.angle_increment <= span <= math.tau:
            raise ValueError('Require a finite scan angular increment and span in (0, 2π]')
        self.wrap = math.isclose(span, math.tau)
        self.bin_count = round(span / self.angle_increment)
        self.angles = self.angle_min + np.arange(self.bin_count) * self.angle_increment
        fov = float(scan['front_fov_deg'])
        if not 0 < fov <= 360:
            raise ValueError('front_fov_deg must be within (0, 360]')
        self.forward = np.abs(np.arctan2(np.sin(self.angles), np.cos(self.angles))) <= math.radians(fov/2)

    def foremost(self, points, publishable, blockers=None):
        """Find the nearest observed return in each sector, including masked blockers."""
        distance = np.hypot(points[:, 0], points[:, 1])
        angle = np.arctan2(points[:, 1], points[:, 0]) - self.angle_min
        if self.wrap:
            angle %= math.tau
        sectors = np.floor(angle / self.angle_increment).astype(int)
        valid = (distance > 0) & (sectors >= 0) & (sectors < self.bin_count)
        if blockers is not None:
            valid &= blockers
        indices = np.flatnonzero(valid)
        # Prefer the blocker if two observations have exactly the same range.
        ordered = indices[np.lexsort((publishable[indices], distance[indices], sectors[indices]))]
        _, first = np.unique(sectors[ordered], return_index=True)
        winner = ordered[first]
        visible = winner[publishable[winner]]
        return visible, sectors[visible], distance[visible]

    def mask_voxels(self, positions):
        masked = np.zeros(len(positions), dtype=bool)
        if not self.voxels:
            return masked
        indices = np.floor(positions / self.voxel_resolution)
        low, high = self.voxel_bounds
        nearby = np.all((indices >= low) & (indices <= high), axis=1)
        query = indices[nearby].astype(np.int64).view(VOXEL_KEY_DTYPE).ravel()
        matches = np.searchsorted(self.sorted_voxel_keys, query)
        # Candidates above every configured key are clamped for safe comparison.
        matches = np.minimum(matches, len(self.sorted_voxel_keys) - 1)
        masked[nearby] = self.sorted_voxel_keys[matches] == query
        return masked

    def project(self, records, mount, first, last, duration_ns, diagnostic=True):
        xyz = records[:, :3]
        positioned = np.isfinite(xyz).all(axis=1) & np.any(xyz != 0, axis=1)
        valid = records[positioned]
        points = valid[:, :3]
        tags = valid[:, 4].astype(np.uint8) & 0x30
        quality = ((tags == 0x00) | (tags == 0x10)) & (valid[:, 5] < self.scan_lines)
        mount_xyz, mount_q = mount
        acquired_base = rotate(points, mount_q) + mount_xyz
        cropped = np.zeros(len(points), dtype=bool)
        for _, low, high in self.boxes:
            cropped |= np.all((acquired_base >= low) & (acquired_base < high), axis=1)
        if self.voxels:
            cropped |= self.mask_voxels(acquired_base)

        fractions = valid[:, 3] / duration_ns if duration_ns else np.zeros(len(points))
        aligned, origins = deskew(points, fractions, first, last)
        reference_base = rotate(aligned, mount_q) + mount_xyz
        x, y, z = reference_base.T
        radius = np.hypot(x, y)
        in_height = (z >= self.scan['min_height']) & (z <= self.scan['max_height'])
        in_range = (radius >= self.scan['range_min']) & (radius <= self.scan['range_max'])
        retained = quality & ~cropped & in_height & in_range

        # A ground or overhead return outside the obstacle height band does
        # not occlude a measured in-band endpoint merely by sharing azimuth.
        blockers = cropped | ~quality | ~in_range | in_height
        # Compare the actual ray directions in the common scan-end axes.
        # Using endpoints alone would separate same-ray blockers under translation.
        clearing, _, _ = self.foremost(aligned - origins, retained, blockers)
        _, bins, ranges = self.foremost(reference_base, retained)
        scan = np.full(self.bin_count, np.nan)
        scan[bins] = ranges
        raw, removed = (aligned, aligned[cropped]) if diagnostic else (None, None)
        return ProjectedScan(raw, removed, aligned[retained], aligned[clearing],
                             origins[clearing], scan, duration_ns*1e-9 or self.scan['scan_time'])

    def packet(self, message, lookup, diagnostic=True):
        header = message.header
        if header.frame_id != LIDAR_FRAME or header.stamp.is_zero() or not len(message.records):
            return None
        records = message.records
        duration_ns = int(np.max(records[:, 3]))
        end = header.stamp + rospy.Duration(0, duration_ns)
        mount = transform_pose(lookup(BASE_FRAME, LIDAR_FRAME, header.stamp))
        first = transform_pose(lookup(MOTION_FRAME, LIDAR_FRAME, header.stamp))
        last = transform_pose(lookup(MOTION_FRAME, LIDAR_FRAME, end)) if duration_ns else first
        return end, self.project(records, mount, first, last, duration_ns, diagnostic=diagnostic)

    def make_scan(self, stamp, ranges, scan_time, front=False):
        if front:
            ranges = np.where(self.forward, ranges, np.nan)
        return LaserScan(header=Header(stamp=stamp, frame_id=BASE_FRAME), angle_min=self.angle_min,
                         angle_max=self.angles[-1], angle_increment=self.angle_increment, time_increment=0.,
                         range_min=self.scan['range_min'], range_max=self.scan['range_max'],
                         scan_time=scan_time, ranges=ranges.tolist())

    def markers(self, stamp):
        markers = []
        for index, (name, low, high) in enumerate(self.boxes):
            marker = Marker(header=Header(stamp=stamp, frame_id=BASE_FRAME), ns=name, id=index,
                            type=Marker.CUBE, action=Marker.ADD)
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = (low+high)/2
            marker.pose.orientation.w = 1.
            marker.scale.x, marker.scale.y, marker.scale.z = high-low
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = .9, .35, .15, .3
            markers.append(marker)
        if self.voxels:
            resolution = self.voxel_resolution
            marker = Marker(header=Header(stamp=stamp, frame_id=BASE_FRAME), ns='self_filter_voxels',
                            id=len(markers), type=Marker.CUBE_LIST, action=Marker.ADD)
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = marker.scale.z = resolution
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = .9, .35, .15, .35
            marker.points = [Point(*((np.asarray(cell)+.5)*resolution)) for cell in sorted(self.voxels)]
            markers.append(marker)
        return MarkerArray(markers=markers)


def config_param(name):
    with open(rospy.get_param(name), encoding='utf-8') as stream:
        return yaml.safe_load(stream)


def main():
    from livox_ros_driver2.msg import CustomMsg

    rospy.init_node('slicer_unified_obstacle_cloud')
    projector = UnifiedProjector(config_param('~scan_config'), config_param('~filter_config'),
                                 rospy.get_param('/preprocess/scan_line', 4))
    if not projector.boxes and not projector.voxels:
        rospy.logwarn('Unified cloud is uncalibrated: no self-filter boxes or voxels configured')
    tf_buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tf_buffer)
    marking = rospy.Publisher('/cloud_nav_filtered', PointCloud2, queue_size=1)
    clearing = rospy.Publisher('/cloud_nav_clearing', PointCloud2, queue_size=1)
    scans = [rospy.Publisher(topic, LaserScan, queue_size=1) for topic in ('/scan', '/scan_raw', '/scan_front')]
    debug = rospy.get_param('~debug', False)
    if debug:
        raw = rospy.Publisher('/cloud_nav_debug/raw', PointCloud2, queue_size=1)
        removed = rospy.Publisher('/cloud_nav_debug/removed', PointCloud2, queue_size=1)
        retained = rospy.Publisher('/cloud_nav_debug/retained', PointCloud2, queue_size=1)
        boxes = rospy.Publisher('/cloud_nav_debug/crop_boxes', MarkerArray, queue_size=1, latch=True)

    def lookup(target, source, stamp):
        return tf_buffer.lookup_transform(target, source, stamp, rospy.Duration(.15))

    pending = deque(maxlen=2)

    def process_pending(_event):
        try:
            packet = pending.popleft()
        except IndexError:
            return
        try:
            observation = projector.packet(packet, lookup, diagnostic=debug)
        except (tf2_ros.TransformException, ValueError) as err:
            rospy.logwarn_throttle(5, 'Navigation cloud skipped: %s', err)
            return
        if observation is None:
            return
        stamp, frame = observation
        mark_cloud = make_cloud(stamp, frame.marking)
        marking.publish(mark_cloud)
        clearing.publish(make_clearing_cloud(stamp, frame))
        scan = projector.make_scan(stamp, frame.scan, frame.scan_time)
        scans[0].publish(scan)
        scans[1].publish(scan)
        scans[2].publish(projector.make_scan(stamp, frame.scan, frame.scan_time, front=True))
        if debug:
            raw.publish(make_cloud(stamp, frame.raw))
            removed.publish(make_cloud(stamp, frame.removed))
            retained.publish(mark_cloud)
            boxes.publish(projector.markers(stamp))

    # TF for the end of a sweep may arrive after the next receive callback.
    # Keep network ingestion independent of the worker's TF wait and projection.
    subscriber = rospy.Subscriber('/livox/lidar', packed_message_type(CustomMsg), pending.append, queue_size=1,
                                  buff_size=1 << 20, tcp_nodelay=True)
    worker = rospy.Timer(rospy.Duration(.01), process_pending, reset=True)
    rospy.spin()


if __name__ == '__main__':
    main()
