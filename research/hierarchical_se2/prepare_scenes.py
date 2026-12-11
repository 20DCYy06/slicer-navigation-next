#!/usr/bin/env python3
"""Export standalone planner scenes from Dec 9 data without a ROS master."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


AROUND_AISLE = "slicer-aisle-replay-20261209"
FIXTURE_ROOT = "slicer-perception-hardening-20261209"
FROZEN = f"{AROUND_AISLE}/current-p1-freeze.DQxWgY1j"
FIELD_RELEASE = "d9844c1753458bafe4f8d89b03da9ddd4cbb12d7"
MOVE_BASE = "/ugv/internal/move_base"
GLOBAL = MOVE_BASE + "/global_costmap/costmap"
LOCAL = MOVE_BASE + "/local_costmap/costmap"
PLAN = MOVE_BASE + "/GlobalPlanner/plan"
SCAN = "/scan"
FOOTPRINT_PARAMETER = "/ugv/motion/footprint"
RESOLUTION = 0.02


def yaw(quaternion):
    x, y, z, w = (quaternion[name] for name in ("x", "y", "z", "w"))
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def transform_message(translation, rotation):
    return translation["x"], translation["y"], yaw(rotation)


def transform_pose(frame_to_scene, pose):
    x, y, heading = frame_to_scene
    c, s = math.cos(heading), math.sin(heading)
    return x + c * pose[0] - s * pose[1], y + s * pose[0] + c * pose[1], math.remainder(heading + pose[2], math.tau)


def inverse_pose(pose):
    x, y, heading = pose
    c, s = math.cos(heading), math.sin(heading)
    return -c * x - s * y, s * x - c * y, -heading


def read_footprint(path):
    raw = json.loads(path.read_text())[FOOTPRINT_PARAMETER]
    vertices = np.asarray(raw, dtype=float)
    if vertices.shape != (4, 2) or not np.isfinite(vertices).all():
        raise ValueError(f"{FOOTPRINT_PARAMETER} must have four finite (x, y) points")
    xmin, ymin = vertices.min(axis=0)
    xmax, ymax = vertices.max(axis=0)
    corners = {(xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)}
    if len(corners) != 4 or corners != set(map(tuple, vertices)):
        raise ValueError(f"{FOOTPRINT_PARAMETER} must be a base_link axis-aligned rectangle")
    return xmin, xmax, ymin, ymax


def scene_counts(grid):
    return {name: int(np.count_nonzero(grid == value))
            for name, value in (("free", 0), ("occupied", 100), ("unknown", -1))}


def save_scene(folder, grid, resolution, origin, start, goal, footprint, metadata):
    folder.mkdir(parents=True, exist_ok=True)
    height, width = grid.shape
    lines = [(width, height, resolution, *origin), footprint, start, goal]
    table = np.full(102, ord("?"), dtype=np.uint8)
    table[[1, 101]] = [ord("."), ord("#")]
    if sum(scene_counts(grid).values()) != grid.size:
        raise ValueError("Scene contains an unclassified cell")
    image = table[grid.astype(np.int16) + 1]
    with (folder / "scene.txt").open("wb") as out:
        for row in lines:
            out.write((" ".join(map(str, row)) + "\n").encode("ascii"))
        for row in image:
            out.write(row.tobytes() + b"\n")
    descriptor = {"name": folder.name, **metadata, "cell_counts": scene_counts(grid),
                  "footprint_parameter": FOOTPRINT_PARAMETER, "footprint_m": footprint}
    (folder / "provenance.json").write_text(json.dumps(descriptor, indent=2, ensure_ascii=False) + "\n")
    print(f"{folder.name} {resolution:.3f} m {scene_counts(grid)}", flush=True)


def array_from_msg(message):
    info = message.info
    if (info.origin.orientation.x, info.origin.orientation.y,
        info.origin.orientation.z, info.origin.orientation.w) != (0, 0, 0, 1):
        raise ValueError("Expected an axis-aligned published grid")
    return (np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width),
            float(info.resolution), (info.origin.position.x, info.origin.position.y),
            message.header.stamp.to_sec(), message.header.frame_id)


def frozen_geometry(published):
    # ROS inflation can write 253 (published as 99) even to a cell that was
    # unknown before inflation. Classify that value as unknown conservatively.
    if np.any((published < -1) | (published > 100)):
        raise ValueError("Published grid is outside the nav_msgs/OccupancyGrid value range")
    return np.where(published == 100, 100, np.where((published >= 0) & (published < 99), 0, -1)).astype(np.int8)


def save_baseline_grid(folder, label, source, frame_to_scene):
    grid, resolution, origin, stamp, frame = source
    # ROS OccupancyGrid compresses 1..252 to 1..98. Match the prior
    # planner-fixtures.py exporter by using the upper end of each bucket.
    costs = np.zeros(102, dtype=np.uint8)
    for cost in range(1, 253):
        costs[2 + 97 * (cost - 1) // 251] = cost
    costs[[0, 100, 101]] = [255, 253, 254]
    folder.mkdir(parents=True, exist_ok=True)
    name = "baseline-" + label + ".bin"
    costs[grid.astype(np.int16) + 1].tofile(folder / name)
    height, width = grid.shape
    return {"width": width, "height": height, "resolution": resolution, "origin_x": origin[0],
            "origin_y": origin[1], "cells": name, "stamp": stamp, "frame": frame,
            "frame_to_scene": frame_to_scene, "soft_cost_decode": "upper bound of published bucket"}


def crop_frozen(source, start, goal, margin=2.5):
    grid, resolution, origin, _, _ = source
    box = np.asarray((start[:2], goal[:2]))
    lower = np.maximum(0, np.floor((box.min(axis=0) - margin - origin) / resolution).astype(int))
    upper = np.minimum(grid.shape[::-1], np.ceil((box.max(axis=0) + margin - origin) / resolution).astype(int))
    cropped = grid[lower[1]:upper[1], lower[0]:upper[0]]
    return frozen_geometry(cropped), resolution, tuple(np.asarray(origin) + lower * resolution)


def load_npz_grid(path):
    with np.load(path) as source:
        return (source["grid"], float(source["resolution"]), tuple(source["origin"]),
                float(source["stamp"]), str(source["frame"]))


def aisle_circle_comparison(directory, global_grid, start):
    grid, resolution, origin, _, _ = global_grid
    occupied_y, occupied_x = np.nonzero(grid == 100)
    centers = origin + (np.column_stack((occupied_x, occupied_y)) + .5) * resolution
    sample_file = "centerline-sweep-samples.csv"
    with (directory / sample_file).open(newline="") as samples:
        poses = np.array([(float(row["map_x_m"]), float(row["map_y_m"]), float(row["travelled_m"]))
                          for row in csv.DictReader(samples)])
    if not np.allclose(poses[0, :2], start[:2], rtol=0, atol=1e-9):
        raise ValueError("Historical 85 cm centerline has a different start")
    observed_file = "centerline-sweep-result.json"
    saved = json.loads((directory / observed_file).read_text())
    radius = saved["r_m"]

    def circle_clearance(point):
        delta = np.maximum(np.abs(centers - point) - resolution / 2, 0)
        distances = np.hypot(delta[:, 0], delta[:, 1]) - radius
        index = int(np.argmin(distances))
        return float(distances[index]), (int(occupied_x[index]), int(occupied_y[index]))

    clearance = [circle_clearance(pose[:2]) for pose in poses]
    worst = min(range(len(clearance)), key=lambda index: clearance[index][0])
    margin, limiting_cell = clearance[worst]
    return {
        "source_files": [sample_file, observed_file, "global.npz"],
        "metric": ("Distance from recorded centerline sample to the nearest original full "
                   "10 cm value-100 square minus the vehicle's circumscribed circle radius."),
        "scope": "Historical geometric reference. Only known occupied squares are tested.",
        "samples": len(poses),
        "circle_radius_m": radius,
        "circle_margin_at_start_m": clearance[0][0],
        "circle_minimum_margin_m": margin,
        "circle_negative_samples": sum(margin < 0 for margin, _ in clearance),
        "circle_minimum_travelled_m": poses[worst, 2],
        "circle_limiting_source_cell_xy": limiting_cell,
        "rectangle_minimum_margin_m_from_source": saved["overall"]["global_rectangle"]["margin_m"],
        "rectangle_negative_samples_from_source": saved["overall"]["global_rectangle"]["negative_samples"],
    }


def freeze_aisle(data, output, footprint):
    directory = data / FROZEN
    source = json.loads((directory / "entry-start-and-formal-goal.json").read_text())
    capture = json.loads((directory / "snapshot.json").read_text())
    link = capture["transforms"]["map<-odom"]["transform"]
    map_to_odom = inverse_pose(transform_message(link["translation"], link["rotation"]))
    start = transform_pose(map_to_odom, source["start_map"])
    goal = (*transform_pose(map_to_odom, (*source["goal_map"], source["goal_yaw"])), 0.20, 0.30)
    global_grid = load_npz_grid(directory / "global.npz")
    local_grid = load_npz_grid(directory / "local.npz")
    folder = output / "aisle85-frozen"
    a = {"release": "0df135f",
         "global_grid": save_baseline_grid(folder, "global", global_grid, map_to_odom),
         "local_grid": save_baseline_grid(folder, "local", local_grid, (0, 0, 0))}
    save_scene(folder, *crop_frozen(local_grid, start, goal), start, goal, footprint, {
        "kind": "frozen_costmap_fallback",
        "source": [f"{FROZEN}/{name}" for name in
                   ("local.npz", "global.npz", "snapshot.json", "entry-start-and-formal-goal.json")],
        "frame": "odom",
        "map_from_odom": inverse_pose(map_to_odom),
        "source_map_stamp": local_grid[3],
        "known_cell_policy": ("Preserve whole source cells. 100 occupied, -1 unknown, "
                              "99 unresolved by inflation, 0..98 known-free underneath soft inflation."),
        "limitations": ("No synchronized old /scan for this 85 cm capture. Frozen after the vehicle "
                        "had advanced and stopped. Known free inherits ROS marking/clearing and is "
                        "limited to the frozen map. Original 5 cm cell squares remain at their native "
                        "size and orientation in odom. Native global grid is supplied separately for A."),
        "goal_semantics": "RViz pose yaw; experiment uses 0.20 m / 0.30 rad position/yaw tolerance.",
        "historical_circle_comparison": aisle_circle_comparison(directory, global_grid, source["start_map"]),
        "baseline": a,
    })


def interpolate_tf(samples, stamp):
    index = int(np.searchsorted(samples[:, 0], stamp))
    if index < len(samples) and samples[index, 0] == stamp:
        return tuple(samples[index, 1:])
    if index == 0 or index == len(samples):
        return None
    before, after = samples[index - 1], samples[index]
    gap = after[0] - before[0]
    if gap > 0.25:
        return None
    t = (stamp - before[0]) / gap
    adjusted_yaw = before[3] + t * math.remainder(after[3] - before[3], math.tau)
    xy = before[1:3] + t * (after[1:3] - before[1:3])
    return (*xy, adjusted_yaw)


def infer_vehicle_interior(grid, resolution, origin, pose, footprint):
    rows, cols = np.indices(grid.shape)
    dx = origin[0] + (cols + .5) * resolution - pose[0]
    dy = origin[1] + (rows + .5) * resolution - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    x = c * dx + s * dy
    y = -s * dx + c * dy
    half_square_projection = (abs(c) + abs(s)) * resolution / 2
    xmin, xmax, ymin, ymax = footprint
    contained = ((x - half_square_projection >= xmin) & (x + half_square_projection <= xmax) &
                 (y - half_square_projection >= ymin) & (y + half_square_projection <= ymax))
    inferred = contained & (grid == -1)
    grid[inferred] = 0
    return int(inferred.sum())


def scan_map(scans, transforms, start, goal, footprint):
    """Mark every finite return in range and retain cells crossed by finite rays."""
    resolution = RESOLUTION
    points = np.asarray((start[:2], goal[:2]))
    origin = np.floor((points.min(axis=0) - 3.5) / resolution) * resolution
    width, height = np.ceil((points.max(axis=0) + 3.5 - origin) / resolution).astype(int)
    grid = np.full((height, width), -1, dtype=np.int8)
    hits = np.zeros(grid.shape, dtype=bool)
    free = np.zeros(grid.shape, dtype=bool)
    accepted = []

    def mark(mask, x, y):
        col = np.floor((x - origin[0]) / resolution).astype(int)
        row = np.floor((y - origin[1]) / resolution).astype(int)
        inside = (col >= 0) & (row >= 0) & (col < width) & (row < height)
        mask[row[inside], col[inside]] = True

    for scan in scans:
        if scan.header.frame_id != "base_link" or scan.time_increment != 0:
            raise ValueError("Expected the legacy zero-increment /scan in base_link")
        stamp = scan.header.stamp.to_sec()
        odom_in_map = interpolate_tf(transforms[("map", "odom")], stamp)
        base_in_odom = interpolate_tf(transforms[("odom", "base_link")], stamp)
        if odom_in_map is None or base_in_odom is None:
            continue
        x, y, heading = transform_pose(odom_in_map, base_in_odom)
        ranges = np.asarray(scan.ranges)
        finite = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        angles = (heading + scan.angle_min + np.arange(len(ranges)) * scan.angle_increment)[finite]
        distances = ranges[finite]
        c, s = np.cos(angles), np.sin(angles)
        nearby = distances <= 7.0
        mark(hits, x + (distances * c)[nearby], y + (distances * s)[nearby])
        # A 5 mm step hits only actual measured-ray cells. Leaving tiny
        # unvisited corner crossings unknown is conservative.
        rays = np.arange(scan.range_min, min(7.5, scan.range_max), resolution / 4)
        beam, offset = np.nonzero(rays[None, :] < distances[:, None])
        mark(free, x + c[beam] * rays[offset], y + s[beam] * rays[offset])
        accepted.append(stamp)

    if not accepted:
        raise ValueError("No /scan frames had interpolation brackets in both recorded TF links")
    grid[free] = 0
    grid[hits] = 100
    inferred = infer_vehicle_interior(grid, resolution, origin, start, footprint)
    return grid, resolution, tuple(origin), {
        "scans_selected": len(scans), "scans_used": len(accepted),
        "scan_header_interval": [min(accepted), max(accepted)],
        "inferred_vehicle_interior_free_cells": inferred,
        "unknown_policy": ("Finite /scan endpoints up to 7 m mark occupied. A finite ray is free "
                           "evidence out to 7.5 m, sampled at 5 mm before its return. Inf/NaN provide "
                           "no free evidence. Occupied evidence dominates any free ray in the full "
                           "capture window. Only wholly-contained cells inside the measured footprint "
                           "at the start can additionally move from unknown to free."),
    }


def recorded_inputs(data, key):
    import genpy
    import rosbag

    fixtures = json.loads((data / FIXTURE_ROOT / "planner-fixture-source.json").read_text())
    reference = fixtures[key]
    relative_bag = Path(AROUND_AISLE) / Path(reference["bag"]).parent.name / "course.bag"
    bag_path = data / relative_bag
    result_path = relative_bag.with_name("result.json")
    result = json.loads((data / result_path).read_text())
    t0 = reference["goal_time"]
    start = tuple(reference["start_map"])
    goal = (*reference["goal_map"], 0, result["tolerance_m"], -1)
    transforms = {("map", "odom"): {}, ("odom", "base_link"): {}}
    scans = []
    grids = {}
    recorded_plan = None
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, receipt in bag.read_messages(
                topics=[SCAN, "/tf", GLOBAL, LOCAL, PLAN],
                start_time=genpy.Time.from_sec(t0 - 4.50),
                end_time=genpy.Time.from_sec(t0 + 0.60)):
            received = receipt.to_sec()
            if topic == "/tf":
                for entry in msg.transforms:
                    samples = transforms.get((entry.header.frame_id, entry.child_frame_id))
                    if samples is None:
                        continue
                    tr = entry.transform.translation
                    q = entry.transform.rotation
                    samples[entry.header.stamp.to_sec()] = transform_message(
                        {"x": tr.x, "y": tr.y},
                        {"x": q.x, "y": q.y, "z": q.z, "w": q.w})
            elif topic == SCAN and t0 - 4 <= received <= t0:
                scans.append(msg)
            elif topic in (GLOBAL, LOCAL) and received <= t0:
                grids[topic] = array_from_msg(msg)
            elif topic == PLAN and received >= t0 and msg.poses and recorded_plan is None:
                recorded_plan = msg

    if recorded_plan is None or GLOBAL not in grids or LOCAL not in grids:
        raise ValueError(f"{key} has no start-bracketing maps and plan")
    series = {link: np.array([(t, *tf) for t, tf in sorted(samples.items())])
              for link, samples in transforms.items()}
    local_to_map = interpolate_tf(series[("map", "odom")], grids[LOCAL][3])
    if local_to_map is None or grids[LOCAL][4] != "odom" or grids[GLOBAL][4] != "map":
        raise ValueError(f"{key} has no source frame transform for the frozen native maps")
    if recorded_plan.header.frame_id != "map":
        raise ValueError(f"{key} recorded plan is outside map")
    if math.dist(goal[:2], (recorded_plan.poses[-1].pose.position.x,
                             recorded_plan.poses[-1].pose.position.y)) > 0.01:
        raise ValueError(f"{key} recorded plan does not end at the result's target")
    return start, goal, grids, local_to_map, recorded_plan, scans, series, {
        "source": [str(relative_bag), str(result_path),
                   f"{FIXTURE_ROOT}/planner-fixture-source.json"],
        "goal_stamp": t0,
        "goal_semantics": "NavigateToPoint LOCAL_POSE, has_yaw=false",
        "recorded_outcome": result["legs"][0],
    }


def bag_scenes(data, output, key, name, variants, footprint):
    start, goal, grids, local_to_map, recorded_plan, scans, series, metadata = recorded_inputs(data, key)
    for variant in variants:
        folder = output / (name + "-" + variant)
        if variant == "scan":
            grid, resolution, origin, observation = scan_map(scans, series, start, goal, footprint)
            frame = "map"
            path_tf = (0, 0, 0)
            scene_start, scene_goal = start, goal
            scene_sources = {"kind": "recorded_legacy_scan_rebuild", **observation}
        else:
            frame = "odom"
            path_tf = inverse_pose(local_to_map)
            scene_start = transform_pose(path_tf, start)
            scene_goal = (*transform_pose(path_tf, goal), *goal[3:])
            grid, resolution, origin = crop_frozen(grids[LOCAL], scene_start, scene_goal)
            scene_sources = {
                "kind": "frozen_costmap_fallback",
                "source_map_stamp": grids[LOCAL][3],
                "known_cell_policy": ("Original 5 cm cells preserved. 100 occupied, -1 unknown, "
                                      "99 unresolved by inflation, 0..98 known free under soft inflation."),
                "limitations": ("Paired frozen costmap fallback. The native map used the recorded "
                                "candidate perception/clearing profile, so its occupancy may differ "
                                "from the reconstructed legacy /scan variant."),
            }
        a = {"release": FIELD_RELEASE,
             "global_grid": save_baseline_grid(folder, "global", grids[GLOBAL], path_tf),
             "local_grid": save_baseline_grid(folder, "local", grids[LOCAL],
                                             transform_pose(path_tf, local_to_map))}
        plan_file = "recorded_plan.csv"
        with (folder / plan_file).open("w", newline="") as out:
            writer = csv.writer(out, lineterminator="\n")
            writer.writerow(("x", "y", "yaw"))
            for entry in recorded_plan.poses:
                p, q = entry.pose.position, entry.pose.orientation
                heading = yaw({"x": q.x, "y": q.y, "z": q.z, "w": q.w})
                writer.writerow(transform_pose(path_tf, (p.x, p.y, heading)))
        save_scene(folder, grid, resolution, origin, scene_start, scene_goal, footprint, {
            **metadata, **scene_sources, "frame": frame, "map_from_odom": local_to_map, "baseline": a,
            "recorded_plan": plan_file, "recorded_plan_stamp": recorded_plan.header.stamp.to_sec(),
        })


def synthetic(output, name, footprint, origin, size, walls, start, goal, meaning, documented=False):
    resolution = RESOLUTION
    width, height = (round(extent / resolution) for extent in size)
    rows, cols = np.indices((height, width))
    x = origin[0] + (cols + .5) * resolution
    y = origin[1] + (rows + .5) * resolution
    if documented:
        known = (abs(y) < 1.6) | ((y < 5.) & (x < 9.5) & (y >= 1.6))
        grid = np.where(known, 0, -1).astype(np.int8)
    else:
        grid = np.zeros(x.shape, dtype=np.int8)
    # Mark the full real area of each overlapping wall cell, including any
    # wall less than one cell wide. Use an open overlap at shared boundaries.
    half = resolution / 2
    for x0, x1, y0, y1 in walls:
        area = ((x + half > x0 + 1e-9) & (x - half < x1 - 1e-9) &
                (y + half > y0 + 1e-9) & (y - half < y1 - 1e-9))
        grid[area] = 100
    metadata = {"kind": "synthetic_geometry", "frame": "scenario", "purpose": meaning,
                "wall_rectangles_m": walls}
    if documented:
        metadata["source"] = [f"{FIXTURE_ROOT}/planner-fixtures.py",
                              f"{FIXTURE_ROOT}/planner-fixtures/{name[len('synthetic-') :]}.txt"]
    save_scene(output / name, grid, resolution, origin, start, goal, footprint, metadata)


def synthetic_scenes():
    return {
        "synthetic-narrow-straight": (
            (-1, -1), (4, 2), [(-1, 3, -1, -.22), (-1, 3, .22, 1)],
            (0, 0, 0), (2, 0, 0, .05, -1), "44 cm: rectangle clearance with circumscribed circle rejected", False),
        "synthetic-offset": (
            (-1, -1), (4, 2), [(-1, 3, -1, -.34), (-1, 3, .34, 1)],
            (0, -.12, 0), (.82, .12, 0, .05, -1), "68 cm near offset position-only goal", False),
        "synthetic-final-heading": (
            (-1, -1), (4, 2), [(-1, 3, -1, -.28), (-1, 3, .28, 1)],
            (0, 0, 0), (1.8, 0, math.pi / 2, .06, .12), "Explicit terminal orientation in 56 cm aisle", False),
        "synthetic-long-wall": (
            (-5, -8), (30, 16), [(6, 6.3, -7.99, 3.55)], (0, 0, 0), (20, 0, 0, .12, -1),
            "Nominal geometry reconstructed from Dec 9 synthetic long-wall fixture. Beyond observed "
            "coverage the robot may need to stop at a verified local exit.", True),
        "synthetic-solid-partition": (
            (-5, -8), (30, 16), [(6, 6.3, -8, 8)], (0, 0, 0), (20, 0, 0, .12, -1),
            "Dec 9 synthetic solid partition across entire map", True),
        "synthetic-u-trap": (
            (-3, -3), (7, 6), [(-.24, 1.36, -.96, -.76), (-.24, 1.36, .76, .96), (1.16, 1.36, -.96, .96)],
            (.68, 0, 0), (2.3, 0, 0, .07, -1), "Must leave U to the rear before turning toward goal", False),
        "synthetic-coarse-gap": (
            (0, 0), (10, 7), [(5, 5.02, 0, 5.4)], (2, 2.1, 0), (8, 2.1, 0, .09, -1),
            "Thin wall falsely appears crossable in the coarse field. The fine exit is around its upper end.", False),
        "synthetic-sealed": (
            (-1, -1), (4, 2), [(.98, 1.12, -1, 1)],
            (0, 0, 0), (2, 0, 0, .05, -1), "Locally impossible, wall meets both map bounds", False),
    }


def main():
    synthetic_cases = synthetic_scenes()
    names = ["aisle85-frozen", "metal-gate-scan", "metal-gate-frozen",
             "white-wall-scan", "white-wall-frozen", *synthetic_cases]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-root", type=Path, default=Path.home() / "workspace/data")
    parser.add_argument("--out", type=Path, default=Path("build/scenes"))
    parser.add_argument("--only", action="append", choices=names, help="Repeat to select individual scenes")
    parser.add_argument("--footprint-params", type=Path,
                        default=Path(__file__).with_name("footprint.json"),
                        help=f"JSON snapshot containing {FOOTPRINT_PARAMETER}")
    args = parser.parse_args()
    footprint = read_footprint(args.footprint_params)
    selection = set(args.only or names)
    if "aisle85-frozen" in selection:
        freeze_aisle(args.data_root, args.out, footprint)
    for key, name in (("metal", "metal-gate"), ("white-wall-plastic", "white-wall")):
        variants = [kind for kind in ("scan", "frozen") if name + "-" + kind in selection]
        if variants:
            bag_scenes(args.data_root, args.out, key, name, variants, footprint)
    for name, case in synthetic_cases.items():
        if name in selection:
            synthetic(args.out, name, footprint, *case)


if __name__ == "__main__":
    main()
