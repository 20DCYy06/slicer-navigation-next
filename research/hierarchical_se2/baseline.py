#!/usr/bin/env python3
"""Replay the installed Noetic planner plugins on frozen grids with an isolated master."""

import argparse
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import shlex
import signal
import socket
import subprocess
import tempfile
import time
import xmlrpc.client

import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml


HERE = Path(__file__).resolve().parent
RELEASE_SHA = "20049633cdb3dc69e242e9b1005473dab103a5b0"
NODE = "/slicer_hierarchical_baseline"


def default_release():
    common = subprocess.check_output(
        ["git", "rev-parse", "--git-common-dir"], cwd=HERE, text=True).strip()
    return (HERE / common).resolve().parent / "releases" / RELEASE_SHA


def installed_environment(release, scratch):
    # Ignore overlays sourced by an operator shell and inherit only basic tools.
    preserved = ("PATH", "USER", "LOGNAME", "LANG", "LC_ALL")
    env = {name: os.environ[name] for name in preserved if name in os.environ}
    env.update(ROS_IP="127.0.0.1", ROS_HOME=str(scratch), ROS_LOG_DIR=str(scratch / "log"))
    capture = subprocess.check_output(
        ["bash", "--noprofile", "--norc", "-c",
         'source /opt/ros/noetic/setup.bash && source "$1" && env -0', "load-release",
         str(release / "install/setup.bash")],
        env=env)
    return dict(os.fsdecode(entry).split("=", 1) for entry in capture.split(b"\0") if entry)


def build(executable, env):
    flags = subprocess.check_output(
        ["pkg-config", "--cflags", "--libs", "roscpp", "costmap_2d", "nav_core", "pluginlib",
         "tf2_geometry_msgs", "tf2_ros", "nav_msgs"], env=env, text=True)
    subprocess.run(
        ["g++", "-std=c++17", "-O3", "-Wall", "-Wextra", str(HERE / "baseline_replay.cpp"),
         "-o", str(executable), *shlex.split(flags)],
        check=True, env=env)


@contextmanager
def isolated_master(env, log_dir):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as reserve:
        reserve.bind(("127.0.0.1", 0))
        port = reserve.getsockname()[1]
    env = dict(env, ROS_MASTER_URI=f"http://127.0.0.1:{port}")
    with (log_dir / "baseline_master.log").open("w") as log:
        core = subprocess.Popen(
            ["roscore", "-p", str(port)], env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        try:
            master = xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"])
            deadline = time.monotonic() + 10.
            while time.monotonic() < deadline:
                if core.poll() is not None:
                    raise RuntimeError("isolated roscore exited; see baseline_master.log")
                try:
                    if master.getPid(NODE)[0] == 1:
                        break
                except OSError:
                    time.sleep(.05)
            else:
                raise RuntimeError("isolated roscore did not start; see baseline_master.log")
            yield env, master
        finally:
            if core.poll() is None:
                os.killpg(core.pid, signal.SIGINT)
                try:
                    core.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    os.killpg(core.pid, signal.SIGKILL)
                    core.wait()


def read_scene(path):
    with (path / "scene.txt").open() as source:
        width, height, resolution, x0, y0 = map(float, source.readline().split())
        footprint = list(map(float, source.readline().split()))
        start = list(map(float, source.readline().split()))
        gx, gy, gyaw, xy_tolerance, yaw_tolerance = map(float, source.readline().split())
        rows = [source.readline().strip() for _ in range(int(height))]
    if any(len(row) != int(width) for row in rows):
        raise ValueError("invalid occupancy grid row length")
    data = np.frombuffer("".join(rows).encode("ascii"), dtype="S1").reshape(int(height), int(width))
    grid = dict(width=int(width), height=int(height), resolution=resolution, origin_x=x0, origin_y=y0)
    return grid, data, footprint, start, [gx, gy, gyaw], xy_tolerance, yaw_tolerance


def project_cells(mask, x_min, x_max, y_min, y_max):
    # Count source square interiors that overlap each destination square.
    integral = np.pad(mask.astype(np.int32), ((1, 0), (1, 0))).cumsum(axis=0).cumsum(axis=1)
    return (integral[np.ix_(y_max, x_max)] - integral[np.ix_(y_min, x_max)]
            - integral[np.ix_(y_max, x_min)] + integral[np.ix_(y_min, x_min)])


def rebuild_grid(source, data, profile, footprint, dest):
    res = float(profile["resolution"])
    ratio = res / source["resolution"]
    height, width = data.shape
    shape = tuple(math.ceil(size / ratio - 1e-9) for size in (height, width))

    def bounds(size, target_size):
        edges = np.arange(target_size + 1) * ratio
        first = np.floor(edges[:-1] + 1e-9).astype(np.int32)
        last = np.minimum(np.ceil(edges[1:] - 1e-9).astype(np.int32), size)
        return first, last, edges[1:] > size + 1e-9

    x_min, x_max, x_unknown = bounds(width, shape[1])
    y_min, y_max, y_unknown = bounds(height, shape[0])
    occupied = project_cells(data == b"#", x_min, x_max, y_min, y_max) > 0
    unknown = (project_cells(data == b"?", x_min, x_max, y_min, y_max) > 0
               ) | x_unknown[None, :] | y_unknown[:, None]
    costs = np.where(unknown, 255, 0).astype(np.uint8)
    if occupied.any():
        distances = distance_transform_edt(~occupied) * res
        padding = float(profile.get("footprint_padding", 0.))
        inscribed = min(abs(limit) for limit in footprint) + padding
        inflation = profile["inflation_layer"]
        soft = (252 * np.exp(-float(inflation["cost_scaling_factor"]) * (distances - inscribed))
                ).clip(0, 252).astype(np.uint8)
        radius = math.ceil(float(inflation["inflation_radius"]) / res) * res
        costs[(~unknown) & (distances <= radius)] = soft[(~unknown) & (distances <= radius)]
        costs[distances <= min(inscribed, radius)] = 253
        costs[occupied] = 254
    costs.tofile(dest)
    return dict(source, width=shape[1], height=shape[0], resolution=res, cells=str(dest),
                frame_to_scene=[0., 0., 0.], source="regenerated_static_grid")


def prepare(scene, work, profile, footprint, plan_only):
    grid, data, _, start, goal, xy_tolerance, yaw_tolerance = read_scene(scene)
    metadata_path = scene / "provenance.json"
    provenance = json.loads(metadata_path.read_text()) if metadata_path.exists() else {}
    replay = provenance.get("baseline") or {}
    grids = []
    for kind in (["global"] if plan_only else ["global", "local"]):
        captured = replay.get(f"{kind}_grid")
        if captured:
            result = dict(captured, cells=str((scene / captured["cells"]).resolve()))
            result.setdefault("source", "frozen_published_costmap_decoded_bytes")
        else:
            result = rebuild_grid(grid, data, profile[f"{kind}_costmap"], footprint, work / f"{kind}.bin")
        grids.append(result)

    manifest = work / "manifest.txt"
    with manifest.open("w") as stream:
        for line in (start, goal):
            stream.write(" ".join(map(str, line)) + "\n")
        for description in grids:
            origin = [description[key] for key in ("width", "height", "resolution", "origin_x", "origin_y")]
            stream.write(" ".join(map(str, [*origin, *description.get("frame_to_scene", [0., 0., 0.])])) + "\n")
    return manifest, grids, replay, xy_tolerance, yaw_tolerance


def parameters(planner, profile, motion, xy_tolerance, yaw_tolerance):
    names = {
        "max_vel_x": "max_linear_mps", "max_vel_trans": "max_linear_mps",
        "max_vel_theta": "max_angular_rps", "acc_lim_x": "linear_acceleration_mps2",
        "acc_lim_trans": "linear_acceleration_mps2", "acc_lim_theta": "angular_acceleration_rps2",
        "trans_stopped_vel": "stop_linear_mps", "theta_stopped_vel": "stop_angular_rps",
    }
    dwa = dict(planner["DWAPlannerROS"], odom_topic="/baseline_odometry",
               xy_goal_tolerance=xy_tolerance,
               **{key: float(motion[value]) for key, value in names.items()})
    if yaw_tolerance >= 0.:
        dwa["yaw_goal_tolerance"] = yaw_tolerance
    if "min_navigation_linear_mps" in motion:
        dwa["min_vel_trans"] = float(motion["min_navigation_linear_mps"])
    config = dict(planner, DWAPlannerROS=dwa, latch_xy_goal_tolerance=dwa["latch_xy_goal_tolerance"])
    for kind in ("global", "local"):
        costmap = profile[f"{kind}_costmap"]
        config[f"{kind}_grid"] = dict(
            global_frame=f"frozen_{kind}", robot_base_frame="base_link",
            update_frequency=0., publish_frequency=0., rolling_window=bool(costmap["rolling_window"]),
            footprint=motion["footprint"], footprint_padding=float(costmap["footprint_padding"]), plugins=[])
    config["plant"] = dict(linear_acceleration=motion["linear_acceleration_mps2"],
                           linear_deceleration=motion["normal_decel_mps2"],
                           angular_acceleration=motion["angular_acceleration_rps2"])
    return config


def evaluate(scene, output, args, release_config, profile, motion, executable, env, master, scratch):
    output.mkdir(parents=True, exist_ok=True)
    (output / "A_dwa.csv").unlink(missing_ok=True)
    (output / "baseline_native.json").unlink(missing_ok=True)
    with tempfile.TemporaryDirectory(dir=scratch) as directory:
        manifest, grids, recorded_profile, xy_tol, yaw_tol = prepare(
            scene, Path(directory), profile,
            [min(p[0] for p in motion["footprint"]), max(p[0] for p in motion["footprint"]),
             min(p[1] for p in motion["footprint"]), max(p[1] for p in motion["footprint"])],
            args.plan_only)
        planner = parameters(release_config, profile, motion, xy_tol, yaw_tol)
        code, message, _ = master.setParam(NODE, NODE, planner)
        if code != 1:
            raise RuntimeError(message)
        with (output / "baseline_replay.log").open("w") as log:
            subprocess.run([str(executable), str(manifest), grids[0]["cells"],
                            grids[1]["cells"] if len(grids) == 2 else "-", str(output)],
                           env=env, stdout=log, stderr=subprocess.STDOUT, timeout=180, check=True)
    tmp_report = output / "baseline_native.json"
    report = json.loads(tmp_report.read_text())
    tmp_report.unlink()
    report.update(
        detail="A.csv is the installed global plugin guide. A_dwa.csv is the separate frozen-map ideal-plant replay.",
        release=str(args.release),
        source_revision=json.loads((args.release / "release.json").read_text())["source_revision"],
        raw_recording_release=recorded_profile.get("release"),
        planner=dict(global_plugin=planner["base_global_planner"], local_plugin=planner["base_local_planner"],
                     footprint=motion["footprint"], xy_tolerance_m=xy_tol, yaw_tolerance_rad=yaw_tol),
        grid_inputs=[{key: value for key, value in grid.items() if key != "cells"} for grid in grids])
    (output / "baseline.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"{scene.name}: {report['status']}, {report['elapsed_ms']:.2f} ms, DWA {report['dwa']['status']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenes", type=Path, nargs="+", help="scenario directories holding scene.txt")
    parser.add_argument("--results", type=Path, required=True, help="creates one results subdirectory per scene")
    parser.add_argument("--release", type=Path, default=default_release(), help="installed Noetic release path")
    parser.add_argument("--plan-only", action="store_true", help="run the installed global plugin only")
    args = parser.parse_args()
    args.release = args.release.resolve()
    results = args.results.resolve()
    results.mkdir(parents=True, exist_ok=True)
    nav = args.release / "install/share/slicer_navigation/config"
    bringup = args.release / "install/share/slicer_bringup/config"
    config = yaml.safe_load((nav / "planner.yaml").read_text())
    profile = yaml.safe_load((nav / "costmaps.yaml").read_text())
    motion = yaml.safe_load((bringup / "motion_c30d_v110_field.yaml").read_text())
    with tempfile.TemporaryDirectory(prefix="hierarchical-baseline-") as directory:
        scratch = Path(directory)
        env = installed_environment(args.release, scratch)
        executable = scratch / "baseline_replay"
        build(executable, env)
        with isolated_master(env, results) as (env, master):
            for scene in args.scenes:
                evaluate(scene.resolve(), results / scene.name, args, config, profile, motion, executable,
                         env, master, scratch)


if __name__ == "__main__":
    main()
