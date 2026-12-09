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


MOVE_BASE = "/ugv/internal/move_base"
DWA = f"{MOVE_BASE}/DWAPlannerROS"
ACTION_TOPICS = tuple(
    f"{action}/{channel}"
    for action in ("/ugv/navigate", "/ugv/base/go", "/ugv/base/turn", "/ugv/navigate_direct",
                   "/ugv/calibrate_rtk", MOVE_BASE)
    for channel in ("goal", "cancel", "status", "feedback", "result")
)
TOPICS = ACTION_TOPICS + (
    "/ugv/status",
    "/ugv/internal/base_status", "/ugv/internal/navigation_status",
    "/ugv/internal/geographic_status", "/ugv/internal/wheel_odom", "/ugv/internal/relative_odom",
    "/odom", "/odometry/global", "/Odometry", "/lio/odom", "/livox/imu", "/tf", "/tf_static",
    "/gnss/fix", "/gnss/fix_quality", "/gnss/nmea", "/gnss/heading", "/gnss/diagnostics",
    "/ugv/localization/gnss_xy", "/ugv/localization/gnss_yaw",
    "/lio/base_attitude", "/lio/global_motion", "/ugv/internal/geographic_reference",
    f"{MOVE_BASE}/GlobalPlanner/plan", f"{DWA}/command", f"{DWA}/global_plan", f"{DWA}/local_plan",
    f"{DWA}/parameter_updates",
    "/ugv/cmd_vel/mission", "/ugv/internal/nav_velocity", "/ugv/internal/move_base/unrouted_cmd_vel",
    "/ugv/internal/body_velocity", "/ugv/internal/mcu_feedback", "/scan", "/ugv/internal/obstacle_scan",
    "/ugv/internal/move_base/global_costmap/costmap",
    "/ugv/internal/move_base/local_costmap/costmap",
    "/ugv/internal/move_base/plan", "/map",
)
PERCEPTION_TOPICS = (
    "/livox/lidar", "/livox/imu", "/cloud_registered_body", "/cloud_nav_filtered", "/scan_raw",
    "/scan", "/ugv/internal/obstacle_scan", "/lio/odom", "/tf", "/tf_static",
)
GUARD_TOPICS = (
    "/ugv/internal/guard_debug", "/ugv/internal/guard_sweep", "/ugv/internal/driver_status",
    f"{MOVE_BASE}/local_costmap/published_footprint",
    "/cup_nav/emergency_stop", "/scan_raw",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default=os.environ.get("SLICER_RUN_DIR", "field-data"))
    parser.add_argument("--manifest", default=os.environ.get("SLICER_RELEASE_MANIFEST"))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--perception-snapshot", action="store_true",
                      help="record eight seconds of perception and lidar odometry")
    mode.add_argument("--guard", action="store_true",
                      help="record Guard decisions, commands and measured chassis motion")
    args = parser.parse_args()
    started = datetime.now(timezone.utc)
    run = Path(args.output).expanduser().resolve() / started.strftime("%Y%m%dT%H%M%S.%fZ")
    run.mkdir(parents=True)
    identity = json.loads(Path(args.manifest).read_text()) if args.manifest else {
        "verification": "development run, no release manifest"
    }
    # Keep this scoped to noncredential motion parameters.
    config = subprocess.run(
        ["rosparam", "get", "/ugv/motion"], capture_output=True, timeout=5, check=False,
    )
    if config.returncode == 0:
        (run / "motion.yaml").write_bytes(config.stdout)
        identity["motion_sha256"] = hashlib.sha256(config.stdout).hexdigest()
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
        discovered = subprocess.run(["rostopic", "list"], capture_output=True, text=True, timeout=5)
        topics.extend(topic for topic in discovered.stdout.splitlines()
                      if topic.startswith(f"{MOVE_BASE}/") and topic.endswith("/plan"))
    print(run, flush=True)
    os.execvp("rosbag", ["rosbag", "record", "-O", str(run / bag), *flags, *dict.fromkeys(topics)])


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.TimeoutExpired) as error:
        sys.exit(str(error))
