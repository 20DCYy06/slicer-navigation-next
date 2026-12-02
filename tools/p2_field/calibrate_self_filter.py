#!/usr/bin/env python3
"""Fit fixed self-return regions from independent, stationary MID360 bags."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np
import yaml


BODY_MIN = np.array([-.16, -.155])
BODY_MAX = np.array([.11, .155])


def persistent_cells(poses, resolution, min_fraction):
    common = set.intersection(*(
        {cell for cell, hits in counts.items() if hits >= math.ceil(frames * min_fraction)}
        for frames, counts in poses
    ))
    inside = {
        cell for cell in common
        if np.all(np.array(cell[:2]) * resolution >= BODY_MIN - 1e-9)
        and np.all((np.array(cell[:2]) + 1) * resolution <= BODY_MAX + 1e-9)
    }
    return inside, common - inside


def fit_boxes(cells, resolution, max_boxes):
    remaining = set(cells)
    regions = []
    while remaining:
        low = min(remaining)
        high = [axis + 1 for axis in low]
        region = {low}
        for axis in range(3):
            while True:
                limits = [range(a, b) for a, b in zip(low, high)]
                limits[axis] = [high[axis]]
                face = {(x, y, z) for x in limits[0] for y in limits[1] for z in limits[2]}
                if not face.issubset(remaining):
                    break
                region.update(face)
                high[axis] += 1
        remaining.difference_update(region)
        regions.append((len(region), low, high))

    largest = sorted(regions, key=lambda region: (-region[0], region[1]))[:max_boxes]
    boxes = [
        {"name": f"observed_{index:02}", "min": [v * resolution for v in low],
         "max": [v * resolution for v in high]}
        for index, (_, low, high) in enumerate(largest, 1)
    ]
    return boxes, sum(size for size, _, _ in largest)


def filter_mask(points, model):
    removed = np.zeros(len(points), dtype=bool)
    for box in model.get("crop_boxes") or []:
        removed |= np.all((points >= box["min"]) & (points < box["max"]), axis=1)
    voxel = model.get("voxel_mask")
    if voxel and voxel["cells"]:
        cells = {tuple(cell) for cell in voxel["cells"]}
        indices = np.floor(points / voxel["resolution"]).astype(np.int64)
        removed |= np.array([tuple(index) in cells for index in indices], dtype=bool)
    return removed


def mount_from_bag(bag):
    from tf.transformations import quaternion_matrix

    for _, message, _ in bag.read_messages(topics=["/tf_static"]):
        for stamped in message.transforms:
            if (stamped.header.frame_id.lstrip("/"), stamped.child_frame_id.lstrip("/")) != (
                "base_link", "laser_link"
            ):
                continue
            rotation = stamped.transform.rotation
            translation = stamped.transform.translation
            matrix = quaternion_matrix([rotation.x, rotation.y, rotation.z, rotation.w])
            matrix[:3, 3] = [translation.x, translation.y, translation.z]
            return matrix
    raise ValueError("bag lacks static base_link <- laser_link transform")


def read_frames(path, consume, expected_mount=None):
    import rosbag

    with rosbag.Bag(str(path)) as bag:
        mount = mount_from_bag(bag)
        if expected_mount is not None and not np.allclose(mount, expected_mount, atol=1e-5):
            raise ValueError(f"{path}: lidar mount differs from the calibration bags")
        frame_count = 0
        for _, message, stamp in bag.read_messages(topics=["/livox/lidar"]):
            if message.header.frame_id.lstrip("/") != "laser_link":
                raise ValueError(f"{path}: unexpected raw frame {message.header.frame_id!r}")
            returns = np.array(
                [(point.x, point.y, point.z) for point in message.points
                 if 0 <= point.line < 4 and (point.tag & 0x30) in (0, 0x10)],
                dtype=float,
            ).reshape(-1, 3)
            returns = returns[np.all(np.isfinite(returns), axis=1)]
            squared_ranges = np.einsum("ij,ij->i", returns, returns)
            returns = returns[(squared_ranges > 0) & (squared_ranges <= .50 ** 2)]
            base = returns @ mount[:3, :3].T + mount[:3, 3]
            points = base[(base[:, 2] >= .05) & (base[:, 2] <= .50)]
            consume(points, stamp.to_sec())
            frame_count += 1
    if frame_count < 30:
        raise ValueError(f"{path}: expected at least 30 raw lidar packets, got {frame_count}")
    return frame_count, mount


def validate(path, mount, models, roi):
    counts = {name: Counter() for name in models}
    series = []
    low = np.array(roi[::2]) if roi else None
    high = np.array(roi[1::2]) if roi else None

    def record(points, stamp):
        selected = np.all((points >= low) & (points < high), axis=1) if roi else None
        row = {"stamp": stamp}
        if roi:
            row["roi_points"] = int(selected.sum())
        for name, model in models.items():
            removed = filter_mask(points, model)
            counts[name].update({"near_raw": len(points), "near_removed": int(removed.sum())})
            if roi:
                masked = int((selected & removed).sum())
                counts[name].update({"roi_raw": row["roi_points"], "roi_removed": masked})
                row[f"{name}_roi_removed"] = masked
        series.append(row)

    frames, _ = read_frames(path, record, mount)
    return {"bag": str(path), "frames": frames, "board_roi": roi,
            "counts": counts, "per_packet": series}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", type=Path, nargs=3, metavar="POSE_BAG")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--template", type=Path, help="existing unified-filter YAML")
    parser.add_argument("--resolution", type=float, default=.01)
    parser.add_argument("--min-fraction", type=float, default=.25)
    parser.add_argument("--max-boxes", type=int, default=12)
    parser.add_argument("--validation", type=Path, help="independent pose with a near-field board")
    parser.add_argument("--board-roi", nargs=6, type=float,
                        metavar=("XMIN", "XMAX", "YMIN", "YMAX", "ZMIN", "ZMAX"))
    args = parser.parse_args()
    if not (0 < args.resolution <= .05 and 0 < args.min_fraction <= 1 and args.max_boxes > 0):
        parser.error("invalid voxel resolution, packet fraction, or box count")
    paths = {path.resolve() for path in args.bags}
    if len(paths) != 3 or (args.validation and args.validation.resolve() in paths):
        parser.error("use three distinct fitting poses and a separate validation bag")
    if args.board_roi and (not args.validation or
                           any(a >= b for a, b in zip(args.board_roi[::2], args.board_roi[1::2]))):
        parser.error("a valid board ROI requires an independent validation bag")

    poses = []
    mount = None
    for path in args.bags:
        counts = Counter()

        def record(points, _stamp):
            if len(points) == 0:
                return
            unique = np.unique(np.floor(points / args.resolution).astype(np.int64), axis=0)
            counts.update(tuple(int(v) for v in cell) for cell in unique)

        frames, mount = read_frames(path, record, mount)
        poses.append((frames, counts))

    cells, exterior = persistent_cells(poses, args.resolution, args.min_fraction)
    if not cells:
        parser.error("no repeatable return cells within the measured body envelope")
    boxes, covered = fit_boxes(cells, args.resolution, args.max_boxes)
    template = yaml.safe_load(args.template.read_text()) if args.template else {}
    models = {
        "boxes": dict(template, crop_boxes=boxes, voxel_mask={"resolution": args.resolution, "cells": []}),
        "voxels": dict(template, crop_boxes=[], voxel_mask={"resolution": args.resolution,
                                                           "cells": [list(cell) for cell in sorted(cells)]}),
    }
    report = {
        "poses": [{"path": str(path), "packets": frames, "observed_cells": len(observed)}
                  for path, (frames, observed) in zip(args.bags, poses)],
        "mount_base_from_laser": mount.tolist(),
        "resolution_m": args.resolution,
        "minimum_packet_fraction_per_pose": args.min_fraction,
        "voxel_cells": len(cells), "boxes": len(boxes), "cells_covered_by_boxes": covered,
        "repeated_cells_outside_body_for_review_only": sorted(exterior),
    }
    if args.validation:
        report["validation"] = validate(args.validation, mount, models, args.board_roi)
    args.out.mkdir(parents=True, exist_ok=True)
    for name, model in models.items():
        (args.out / f"self-{name}.yaml").write_text(yaml.safe_dump(model, sort_keys=False))
    (args.out / "review.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"{len(cells)} stable body cells, {len(boxes)} boxes cover {covered}, "
          f"{len(exterior)} recurring exterior cells kept for review")


if __name__ == "__main__":
    main()
