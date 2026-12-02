"""Project recorded clouds into the same navigation geometry as LaserScan."""
import numpy as np
from sensor_msgs.msg import PointField
from tf.transformations import quaternion_matrix


def cloud_xyz(message):
    fields = {field.name: field for field in message.fields}
    coordinates = [fields[k] for k in ('x', 'y', 'z')]
    if any(f.datatype != PointField.FLOAT32 or f.count != 1 for f in coordinates):
        raise ValueError('Expected XYZ float32 in the recorded cloud')
    dtype = '>f4' if message.is_bigendian else '<f4'
    return np.column_stack([
        np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                   offset=field.offset, strides=(message.row_step, message.point_step)).ravel()
        for field in coordinates
    ])


def to_base(points, frame, mounts):
    if frame == 'base_link':
        return points
    transform = mounts[frame]
    q = transform.rotation
    v = transform.translation
    rotation = quaternion_matrix((q.x, q.y, q.z, q.w))[:3, :3]
    return points @ rotation.T + (v.x, v.y, v.z)


def projectable(points, scan, self_filter):
    """Apply the existing height/range and scan self-filter to XYZ points."""
    x, y, z = points.T
    radius = np.hypot(x, y)
    padding = self_filter['sensors']['self_filter_padding']
    half_x = self_filter['chassis']['body_length'] / 2 + padding
    half_y = self_filter['chassis']['body_width'] / 2 + padding
    in_scan_mask = (np.abs(x) <= half_x) & (np.abs(y) <= half_y)
    return (np.isfinite(points).all(axis=1)
            & (z >= scan['min_height']) & (z <= scan['max_height'])
            & (radius >= scan['range_min']) & (radius <= scan['range_max'])
            & ~in_scan_mask)


def raw_near(message, mounts, scan, self_filter, lio):
    """Use static raw returns discarded by the LiDAR-origin FAST-LIO blind cut."""
    offsets = [point.offset_time for point in message.points]
    source_end_ns = message.header.stamp.to_nsec() + max(offsets, default=0)
    if not offsets:
        return source_end_ns, np.empty((0, 3))
    values = np.array([(p.x, p.y, p.z, p.tag, p.line) for p in message.points], dtype=np.float32)
    xyz = values[:, :3]
    tag = values[:, 3].astype(np.uint8) & 0x30
    radius_3d = np.linalg.norm(xyz, axis=1)
    eligible = ((tag == 0x00) | (tag == 0x10)) & (values[:, 4] < lio['scan_line'])
    xyz = xyz[eligible & (radius_3d > 1e-4) & (radius_3d <= lio['blind'])]
    base = to_base(xyz, message.header.frame_id, mounts)
    x, y, z = base.T
    arm = self_filter['navigation']['travel_envelope']
    arm_z = self_filter['sensors']['arm_self_filter_min_z']
    arm_mask = (x >= arm['rear_x']) & (x <= arm['front_x']) & (np.abs(y) <= arm['half_width']) & (z >= arm_z)
    keep = projectable(base, scan, self_filter) & ~arm_mask & (np.hypot(x, y) <= .30)
    return source_end_ns, base[keep]
