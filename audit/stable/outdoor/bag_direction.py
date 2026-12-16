"""Run the directional audit on recorded fixes only. No ROS node or playback."""
import math
import sys
from pathlib import Path

import rosbag
from tf.transformations import euler_from_quaternion
from slicer_localization.alignment import AlignmentPair, PlanarPose, interpolate_pose
from slicer_localization.antenna_geometry import AntennaMount, Tilt, level_vector
from slicer_localization.geographic_node import _pose
from slicer_localization.geographic_transform import EnuFrame, GeoPoint
from slicer_localization.heading import antenna_heading_to_enu
from direction import report

TRACKS = ('/ugv/internal/wheel_odom', '/lio/odom', '/odometry/global')
TOPICS = (*TRACKS, '/tf_static', '/lio/base_attitude', '/gnss/fix',
          '/gnss/fix_quality', '/gnss/heading', '/ugv/internal/geographic_reference')


def audit(path):
    tracks = {k: [] for k in TRACKS}
    fixes, headings, tilts, good, refs, antennas = {}, {}, [], set(), set(), set()
    with rosbag.Bag(str(path), 'r') as bag:
        for k, m, _ in bag.read_messages(topics=TOPICS):
            if k == '/tf_static':
                for x in m.transforms:
                    if x.header.frame_id == 'base_link' and x.child_frame_id == 'gnss_link':
                        d = x.transform.translation
                        antennas.add((d.x,d.y,d.z))
                continue
            t = m.header.stamp.to_nsec()
            if k in tracks:
                if m.child_frame_id == 'base_link':
                    tracks[k].append(_pose(m))
            elif k == '/lio/base_attitude':
                q = m.quaternion
                r,p,_ = euler_from_quaternion((q.x,q.y,q.z,q.w))
                tilts.append(PlanarPose(t,r,p,0.))
            elif k == '/gnss/fix_quality':
                attrs = {v.key:v.value for d in m.status for v in d.values}
                if attrs.get('fresh_rtk_usable')=='true' and attrs.get('gga_quality')=='4':
                    good.add(t)
            elif k == '/gnss/fix':
                if m.header.frame_id == 'gnss_link' and m.status.status >= 0:
                    fixes[t] = GeoPoint(m.latitude,m.longitude,m.altitude)
            elif k == '/gnss/heading' and m.usable:
                headings[t] = m.heading_deg
            elif k == '/ugv/internal/geographic_reference' and m.ready:
                refs.add((m.version,m.map_from_enu.theta))
    (arm,), ((version, angle),) = antennas, refs
    for track in [*tracks.values(), tilts]:
        if any(b.stamp_ns <= a.stamp_ns for a,b in zip(track,track[1:])):
            raise ValueError("non-monotonic source stamps")
    mount = AntennaMount(arm, 0., -90.)  # only used for ANT1 -> ANT2 tilt correction
    frame = EnuFrame(fixes[min(good & fixes.keys())])
    pairs, yaw = [], {}
    for t in sorted(good & fixes.keys()):
        try:
            tilt = interpolate_pose(tilts,t,200_000_000)
            pose = interpolate_pose(tracks['/odometry/global'],t,200_000_000)
        except ValueError:
            continue
        lever = level_vector(arm,tilt.x,tilt.y)[:2]
        pairs.append(AlignmentPair(pose,frame.project(fixes[t])[:2],lever))
        if t in headings and math.isfinite(headings[t]):
            yaw[t] = mount.base_yaw(antenna_heading_to_enu(headings[t],-90.), Tilt(t,tilt.x,tilt.y))
    print(path.parent.name,'transform',version,'fix pairs',len(pairs),'dual',len(yaw))
    report(pairs, tracks[TRACKS[0]],tracks[TRACKS[1]],yaw,angle)


if __name__ == '__main__':
    audit(Path(sys.argv[1]))
