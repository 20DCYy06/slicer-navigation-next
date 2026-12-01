#!/usr/bin/env python3
"""Compare Guard worktrees on identical synthetic grids and a delayed stop model."""

import argparse
from collections import deque
import csv
import importlib
import importlib.util
import math
from pathlib import Path
import sys
from unittest.mock import patch

import yaml


ORIGIN = -.80
CELL = .05
DT = .05
ZERO = (0., 0.)
STILL = (0., 0., 0.)
POSE = (0., 0., 0.)


def load_guard(root, index):
    package = root / "src/slicer_base/src/slicer_base"
    alias = f"guard_comparison_{index}"
    spec = importlib.util.spec_from_file_location(alias, package / "__init__.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[alias] = module
    spec.loader.exec_module(module)
    guard = importlib.import_module(f"{alias}.motion_guard")
    profile = root / "src/slicer_bringup/config/motion_c30d_v110_field.yaml"
    return guard, guard.MotionLimits(yaml.safe_load(profile.read_text()))


def grid(occupied=(), width=40):
    height = 32
    data = [0] * (width * height)
    for x, y, value in occupied:
        col, row = round((x - ORIGIN) / CELL), round((y - ORIGIN) / CELL)
        data[row * width + col] = value
    return dict(origin=(ORIGIN, ORIGIN, 0.), resolution=CELL, width=width, height=height, data=data)


def snapshots(guard, limits):
    forward, turning = (.10, 0.), (0., .25)
    cases = (
        ("open", forward, ZERO, STILL, grid(), True),
        ("side", forward, forward, (.10, 0., 0.), grid([(.25, .25, 100)]), True),
        ("front", forward, forward, (.10, 0., 0.), grid([(.25, 0., 100)]), False),
        ("rear", (-.10, 0.), (-.10, 0.), (-.10, 0., 0.), grid([(-.30, 0., 100)]), False),
        ("unknown", forward, ZERO, STILL, grid([(.25, 0., -1)]), False),
        ("map_edge", forward, ZERO, STILL, grid(width=21), False),
        ("stale", forward, forward, (.10, 0., 0.), None, False),
        ("open_turn", turning, ZERO, STILL, grid(), True),
        ("blocked_turn", turning, ZERO, STILL, grid([(.10, .20, 100)]), False),
        ("drive_to_turn", turning, forward, (.10, 0., 0.), grid([(0., .30, 100)]), None),
        ("drive_to_reverse", (-.10, 0.), forward, (.10, 0., 0.), grid([(-.30, 0., 100)]), None),
        ("actual_motion_budget", forward, ZERO, (.80, 0., 0.), grid([(.95, 0., 100)]), False),
        ("executable_budget", (.80, 0.), (.80, 0.), (.10, 0., 0.), grid([(.65, 0., 100)]), True),
    )
    for name, request, previous, observed, local, should_move in cases:
        args = request, previous, DT, POSE, observed, local, 1
        motion = guard.MotionGuard(limits)
        output, reason = motion.command(*args)
        if should_move is not None:
            assert (output != ZERO) == should_move, (name, output, reason)
        if name == "executable_budget":
            assert 0. < output[0] < request[0] and "physical braking budget" in reason, (output, reason)
        yield name, output[0], output[1], "", "", "", "", "", reason
        if name in ("drive_to_turn", "drive_to_reverse"):
            motion = guard.MotionGuard(limits)
            raw = (request[0], 0., request[1])
            executable = limits.output(request, previous, DT)
            assert raw not in (observed, (executable[0], 0., executable[1]))
            clearance = motion._clearance

            def ignore_only_raw(pose, twist, *rest):
                return math.inf if twist == raw else clearance(pose, twist, *rest)

            with patch.object(motion, "_clearance", side_effect=ignore_only_raw):
                without_raw, reason = motion.command(*args)
            assert output == ZERO and without_raw == executable, (name, output, without_raw, executable)
            yield name + "_without_raw_check", without_raw[0], without_raw[1], "", "", "", "", "", reason


def approach(guard, limits, blind_range=0., map_phase=0):
    # Fixed grid coordinates, new sensor frame every 250 ms, reaction delay and
    # constant deceleration from the existing profile. Hardware response is unmeasured.
    obstacle_x = .60
    obstacle = grid([(obstacle_x, row * CELL, 100) for row in range(-4, 5)])
    clear = grid()
    local = obstacle
    motion = guard.MotionGuard(limits)
    forward_edge = max(x for x, _ in limits.footprint)
    driver_delay = deque([0.] * round(limits.guard_reaction_sec / DT))
    speed, position = 0., 0.
    output = ZERO
    first_limit = first_zero = lost_at = None
    first_reason = ""
    contact = False
    for tick in range(1, 241):
        pose = (position, 0., 0.)
        gap = obstacle_x - forward_edge - position
        # This case assumes the first costmap update after the LiDAR loses the
        # target also clears its old cell. The physical target stays in place.
        frame = (tick + map_phase) // 5
        if (tick + map_phase) % 5 == 0 and lost_at is None and obstacle_x - position - .06 <= blind_range:
            local, lost_at = clear, gap
        output, reason = motion.command((.10, 0.), output, DT, pose, (speed, 0., 0.), local, frame)
        if reason and first_limit is None:
            first_limit, first_reason = gap, reason
        if output == ZERO and first_zero is None:
            first_zero = gap
        driver_delay.append(output[0])
        target = driver_delay.popleft()
        old_speed = speed
        speed = max(speed - DT * limits.linear_braking_mps2,
                    min(speed + DT * limits.linear_acceleration_mps2, target))
        position += (old_speed + speed) * DT / 2
        contact = not guard.footprint_clear((position, 0., 0.), limits.footprint, obstacle)
        if contact:
            break
    if not blind_range:
        assert not contact, position
    name = f"blind_approach_phase_{map_phase}" if blind_range else "delayed_approach"
    return (name, output[0], output[1], first_limit, first_zero,
            obstacle_x - forward_edge - position, lost_at, contact, first_reason)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("worktrees", type=Path, nargs="+", help="baseline and candidate source roots")
    args = parser.parse_args()
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("worktree", "case", "output_v_mps", "output_w_radps", "first_limit_gap_m",
                     "first_zero_gap_m", "final_gap_m", "lost_at_gap_m", "contact", "first_reason"))
    for index, root in enumerate(args.worktrees):
        guard, limits = load_guard(root.resolve(), index)
        blind = (approach(guard, limits, blind_range=.30, map_phase=phase) for phase in range(5))
        for case in (*snapshots(guard, limits), approach(guard, limits), *blind):
            formatted = (f"{value:.4f}" if isinstance(value, float) else value for value in case)
            writer.writerow((root.resolve().name, *formatted))


if __name__ == "__main__":
    main()
