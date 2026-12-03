#!/usr/bin/env python3
"""Record a field run and preserve its candidate identity and effective ROS parameters."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import yaml


MOVE_BASE = "/ugv/internal/move_base"
DWA = f"{MOVE_BASE}/DWAPlannerROS"
GUARD_COSTMAP = "/ugv/internal/guard_costmap/costmap"
PERCEPTION_NODE = "/slicer_unified_obstacle_cloud"
FIELD_ACTION_TOPICS = tuple(
    f"{action}/{channel}"
    for action in ("/ugv/base/go", "/ugv/base/turn", "/ugv/calibrate_rtk")
    for channel in ("goal", "cancel", "status", "feedback", "result")
)
TOPICS = (
    "/ugv/navigate/goal", "/ugv/navigate/cancel", "/ugv/navigate/feedback",
    "/ugv/navigate/result", "/ugv/navigate/status", "/ugv/status",
    "/ugv/internal/base_status", "/ugv/internal/navigation_status",
    "/ugv/internal/geographic_status", "/ugv/internal/wheel_odom",
    "/odom", "/odometry/global", "/lio/odom", "/tf", "/tf_static",
    "/gnss/fix", "/gnss/fix_quality", "/gnss/nmea", "/ugv/localization/gnss_xy",
    f"{DWA}/command", f"{DWA}/global_plan", f"{DWA}/local_plan",
    f"{DWA}/parameter_updates", f"{MOVE_BASE}/status",
    "/ugv/cmd_vel/mission", "/ugv/internal/nav_velocity", "/ugv/internal/move_base/unrouted_cmd_vel",
    "/ugv/internal/body_velocity", "/ugv/internal/mcu_feedback", "/scan",
    "/ugv/internal/move_base/global_costmap/costmap",
    "/ugv/internal/move_base/local_costmap/costmap",
    "/ugv/internal/move_base/plan", "/map",
)
DWA_DIAGNOSTIC_TOPICS = (f"{DWA}/cost_cloud", f"{DWA}/trajectory_cloud",
                         f"{DWA}/parameter_descriptions", "/rosout")
PERCEPTION_TOPICS = (
    "/livox/lidar", "/cloud_registered_body", "/cloud_nav_filtered", "/scan_raw",
    "/cloud_nav_clearing", "/cloud_nav_debug/raw", "/cloud_nav_debug/removed",
    "/cloud_nav_debug/retained", "/cloud_nav_debug/crop_boxes",
    "/scan", "/lio/odom", "/tf", "/tf_static",
    f"{MOVE_BASE}/global_costmap/costmap", f"{MOVE_BASE}/local_costmap/costmap",
)
FIELD_MEASUREMENT_TOPICS = (
    f"{MOVE_BASE}/local_costmap/footprint", f"{MOVE_BASE}/local_costmap/costmap_updates",
    f"{MOVE_BASE}/global_costmap/costmap_updates", "/livox/lidar",
    "/cloud_nav_filtered", "/cloud_nav_clearing",
)
GUARD_TOPICS = (
    "/ugv/internal/guard_debug", "/ugv/internal/guard_sweep", "/ugv/internal/driver_status",
    "/cup_nav/emergency_stop", "/scan_raw",
)


def save_config(run, identity, name, content):
    (run / f"{name}.yaml").write_bytes(content)
    identity[f"{name}_sha256"] = hashlib.sha256(content).hexdigest()


def record_parameters(run, identity, diagnostics):
    params = [
        ("motion", ("/ugv/motion",)), ("dwa", (DWA,)),
        ("move_base_controller_frequency", (f"{MOVE_BASE}/controller_frequency",)),
    ]
    if diagnostics:
        params.extend([
            ("local_costmap", (f"{MOVE_BASE}/local_costmap", GUARD_COSTMAP)),
            ("global_costmap", (f"{MOVE_BASE}/global_costmap",)),
            ("move_base", (MOVE_BASE,)),
            ("sensor_geometry", ("/slicer_sensor_geometry",)),
            ("perception", (PERCEPTION_NODE,)),
            ("navigate_server", ("/ugv/internal/slicer_navigate",)),
        ])
    for name, paths in params:
        for path in paths:
            config = subprocess.run(["rosparam", "get", path], capture_output=True, timeout=5, check=False)
            if config.returncode == 0:
                save_config(run, identity, name, config.stdout)
                break
    config = run / "perception.yaml"
    if config.is_file():
        perception = yaml.safe_load(config.read_bytes()) or {}
        for name in ("filter_config", "scan_config"):
            path = perception.get(name)
            if isinstance(path, str) and Path(path).is_file():
                save_config(run, identity, name, Path(path).read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default=os.environ.get("SLICER_RUN_DIR", "field-data"))
    parser.add_argument("--manifest", default=os.environ.get("SLICER_RELEASE_MANIFEST"))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--perception-snapshot", action="store_true",
                      help="record eight seconds of perception and lidar odometry")
    mode.add_argument("--guard", action="store_true",
                      help="record Guard decisions, commands and measured chassis motion")
    mode.add_argument("--dwa-diagnostics", action="store_true",
                      help="record 15 seconds of DWA, Guard and perception diagnostics")
    mode.add_argument("--field-diagnostics", action="store_true",
                      help="record full perception, planning and chassis diagnostics until Ctrl+C")
    args = parser.parse_args()
    started = datetime.now(timezone.utc)
    run = Path(args.output).expanduser().resolve() / started.strftime("%Y%m%dT%H%M%S.%fZ")
    run.mkdir(parents=True)
    identity = json.loads(Path(args.manifest).read_text()) if args.manifest else {
        "verification": "development run, no release manifest"
    }
    record_parameters(run, identity, args.field_diagnostics or args.dwa_diagnostics or args.guard)
    if (run / "motion.yaml").is_file():
        motion = yaml.safe_load((run / "motion.yaml").read_text())
        if isinstance(motion, dict) and "max_linear_mps" in motion:
            identity["drive_profile"] = f"{float(motion['max_linear_mps']):.2f}"
    identity["record_started_utc"] = started.isoformat()
    (run / "run.json").write_text(json.dumps(identity, indent=2) + "\n")
    if args.perception_snapshot:
        bag = "perception.bag"
        flags = ["--duration=8"]
        topics = PERCEPTION_TOPICS
    else:
        bag = "guard.bag" if args.guard else "navigation.bag"
        flags = []
        topics = list(TOPICS)
        if args.guard:
            topics.extend(GUARD_TOPICS)
        if args.dwa_diagnostics:
            bag = "dwa-diagnostics.bag"
            flags = ["--duration=15"]
        if args.dwa_diagnostics or args.field_diagnostics:
            topics.extend(DWA_DIAGNOSTIC_TOPICS + GUARD_TOPICS + FIELD_MEASUREMENT_TOPICS)
        if args.field_diagnostics:
            topics.extend(FIELD_ACTION_TOPICS)
        discovered = subprocess.run(["rostopic", "list"], capture_output=True, text=True, timeout=5)
        topics.extend(topic for topic in discovered.stdout.splitlines()
                      if topic.startswith(f"{MOVE_BASE}/")
                      and topic.endswith(("/plan", "/smoothing_status")))
    print(run, flush=True)
    os.execvp("rosbag", ["rosbag", "record", "-O", str(run / bag), *flags, *dict.fromkeys(topics)])


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.TimeoutExpired) as error:
        sys.exit(str(error))
