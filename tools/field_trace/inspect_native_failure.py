#!/usr/bin/env python3
"""Inspect one captured native planning failure without connecting to ROS."""
import argparse
import array
from collections import Counter
import json
import math
from pathlib import Path
import sys


POT_HIGH = 1e10


def read_capture(path):
    metadata = json.loads(path.read_text())
    if not metadata.get("has_search_arrays", True):
        return metadata, b"", ()
    cost = path.with_suffix(".grid.u8").read_bytes()
    potential = array.array("f")
    potential.frombytes(path.with_suffix(".potential.f32").read_bytes())
    if metadata["potential_byte_order"] != sys.byteorder:
        potential.byteswap()
    expected = metadata["width"] * metadata["height"]
    if len(cost) != expected or len(potential) != expected:
        raise ValueError(f"expected {expected} cells, got {len(cost)} costs and {len(potential)} potentials")
    return metadata, cost, potential


def pose_xy_yaw(pose):
    x, y, _ = pose["position"]
    qx, qy, qz, qw = pose["quaternion_xyzw"]
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return x, y, yaw


def export_grid(path, metadata, cost):
    header = ("captured_failure", metadata["width"], metadata["height"], metadata["resolution_m"],
              *metadata["origin_xy"], *pose_xy_yaw(metadata["start"]), *pose_xy_yaw(metadata["goal"]), 0)
    with path.open("w") as stream:
        print(*header, file=stream)
        width = metadata["width"]
        for offset in range(0, len(cost), width):
            print(*cost[offset:offset + width], file=stream)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("metadata", type=Path)
    parser.add_argument("--grid-out", type=Path, help="export actual cost bytes and poses for the native A/B harness")
    args = parser.parse_args()
    data, cost, potential = read_capture(args.metadata)
    if not cost:
        if args.grid_out:
            parser.error("this failure contains no captured search arrays")
        print(json.dumps(data, indent=2, allow_nan=False))
        return
    width, height = data["width"], data["height"]
    counts = Counter(cost)
    data["cost_counts"] = {"free": counts[0], "inscribed": counts[253], "occupied": counts[254], "unknown": counts[255]}
    data["reachable_potential_cells"] = sum(math.isfinite(value) and value < POT_HIGH for value in potential)
    for point in ("start", "goal"):
        x, y = map(int, data[f"{point}_grid_xy"])
        if 0 <= x < width and 0 <= y < height:
            index = y * width + x
            value = potential[index]
            data[f"{point}_cell"] = {"cost": cost[index], "potential": value if math.isfinite(value) else None,
                                     "reachable": math.isfinite(value) and value < POT_HIGH}
    print(json.dumps(data, indent=2, allow_nan=False))
    if args.grid_out:
        export_grid(args.grid_out, data, cost)


if __name__ == "__main__":
    main()
