"""Make a field-only copy. The sealed A/B releases and the team's symlinks stay intact."""
from pathlib import Path
from hashlib import sha256
import shutil
import subprocess
import sys
import yaml


def replace(path, before, after):
    text = path.read_text()
    if text.count(before) != 1:
        raise ValueError(f"unexpected input in {path}: {before}")
    path.write_text(text.replace(before, after))


def stage(source, dest):
    subprocess.run(['sha256sum','--quiet','-c','SHA256SUMS'],cwd=source,check=True)
    shutil.copytree(source, dest)
    install = dest/'release/install'
    motion = install/'share/slicer_bringup/config/motion_c30d_v110_field.yaml'
    limits = yaml.safe_load(motion.read_text())
    limits.update(max_linear_mps=.20,navigation_cruise_mps=.20,max_angular_rps=.45)
    motion.write_text(yaml.safe_dump(limits,sort_keys=False))
    # Keep the raw receiver topics for replay. No absolute observations in the map EKF.
    loc = install/'share/slicer_localization/launch/localization.launch'
    anchor = '    <remap from="odometry/filtered" to="/odometry/global"/>'
    replace(loc,anchor,anchor+"""
    <remap from="/ugv/localization/gnss_xy" to="/research/unfed_position"/>
    <remap from="/ugv/localization/gnss_yaw" to="/research/unfed_yaw"/>""")
    # No automatic geographic alignment or geographic goal during local navigation.
    anchor = '    <rosparam command="load" ns="geographic" file="$(find slicer_localization)/config/um982_mount.yaml"/>'
    replace(loc, anchor, anchor+'\n    <remap from="/gnss/heading" to="/research/unfed_heading"/>')
    replace(dest/'a.launch','<arg name="start_gnss" value="$(arg rtk)"/>',
            '<arg name="start_gnss" value="true"/>\n    <arg name="ntrip" value="true"/>')
    replace(dest/'session.py',"DATA = HOME/'workspace/data/field-1217'", "DATA = HOME/'workspace/data/field-1219/runs'")
    replace(dest/'env','data/field-1217/prep','data/field-1219/prep')
    replace(dest/'session.py',"previous_hold=state['hold'],rtk=rtk,", "previous_hold=state['hold'],rtk=rtk,gnss_record_only=True,")
    # Raw Livox is retained. Only the duplicate decimated registered cloud is omitted.
    replace(dest/'record.py',"'/cloud_registered_body',", "'/ugv/internal/guard_sweep', '/diagnostics',")
    replace(dest/'record.py','--duration=45','--duration=30')
    replace(dest/'observe.py',"'/point_filter_num','/preprocess'","""'/point_filter_num','/preprocess',
            '/slicer_sensor_geometry','/slicer_relative_motion_ekf','/mapping','/common',
            '/publish','/filter_size_map','/filter_size_surf','/slicer_geographic_localization'""")
    tag = install/'.slicer-candidate-revision'
    inputs = [motion,loc,dest/'a.launch',dest/'record.py',dest/'session.py',dest/'env',dest/'observe.py']
    stamp = sha256(b''.join(x.read_bytes() for x in inputs)).hexdigest()[:12]
    tag.write_text(tag.read_text().strip()+'-1219-slow-'+stamp+'\n')
    files = sorted(p for p in dest.rglob('*') if p.is_file() and p != dest/'SHA256SUMS')
    with (dest/'SHA256SUMS').open('w') as out:
        for path in files:
            out.write(sha256(path.read_bytes()).hexdigest()+'  '+str(path.relative_to(dest))+'\n')
    print(tag.read_text().strip(),len(files),'files')


if __name__=='__main__':
    stage(*map(Path,sys.argv[1:]))
