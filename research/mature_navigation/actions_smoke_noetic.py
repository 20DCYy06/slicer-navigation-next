"""Serialize one measured-format Noetic goal and hand its map pose to the Jazzy fixture."""
import io
import json
from pathlib import Path
import sys

from slicer_interfaces.msg import NavigateToPointGoal


def export(directory):
    goal = NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE,
                               has_yaw=True, yaw_enu_rad=0.0,
                               xy_tolerance_m=0.12, yaw_tolerance_rad=0.20)
    goal.local_target.header.frame_id = 'map'
    goal.local_target.pose.position.x = 1.35
    goal.local_target.pose.orientation.w = 1.0
    wire = io.BytesIO()
    goal.serialize(wire)
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'noetic_goal.ros1').write_bytes(wire.getvalue())
    decoded = NavigateToPointGoal().deserialize(wire.getvalue())
    assert decoded.mode == decoded.LOCAL_POSE and decoded.has_yaw
    pose = decoded.local_target
    neutral = dict(frame=pose.header.frame_id, x=pose.pose.position.x,
                   y=pose.pose.position.y, yaw=decoded.yaw_enu_rad,
                   xy_tol=decoded.xy_tolerance_m, yaw_tol=decoded.yaw_tolerance_rad)
    (directory / 'map_goal.json').write_text(json.dumps(neutral) + '\n')
    print(decoded._type, decoded._md5sum, len(wire.getvalue()), neutral)


if __name__ == '__main__':
    export(Path(sys.argv[1]))
