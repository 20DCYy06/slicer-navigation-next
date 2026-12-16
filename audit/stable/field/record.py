"""The installed field topic inventory plus raw Livox and observation timing."""
import os
from pathlib import Path
import runpy

run = Path(os.environ['SLICER_TRIAL_DIR'])
install = Path(__file__).resolve().parent / 'release' / 'install'
source = runpy.run_path(str(install / 'lib/slicer_bringup/record_run.py'))
# The UI relay uses /ugv/display/map. Record its source without duplicating the grid.
topics = dict.fromkeys(source['TOPICS'] + source['GUARD_TOPICS'] + (
    '/slicer_operator_ui/map_point','/slicer_operator_ui/waypoint_point',
    '/ugv/internal/manual_override','/livox/lidar', '/livox/imu', '/cloud_registered_body', '/teleop/cmd_vel',
    '/ugv/internal/relative_odom', '/ugv/internal/move_base/current_goal',
    '/ugv/internal/move_base/recovery_status', '/rosout_agg'))
topics.pop('/map', None)
(run/'topics.txt').write_text('\n'.join(topics) + '\n')
os.execv('/opt/ros/noetic/lib/rosbag/record', [
    'record', '--split', '--duration=45', '--lz4', '--buffsize=128',
    '--min-space=2G', '-O', str(run/'field.bag'), *topics, '__name:=trial_recorder'])
