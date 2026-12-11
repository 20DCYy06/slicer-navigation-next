"""Replay the stop after a saved terminal frame, keeping its observations frozen."""
import argparse
import csv
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np

from worlds import Simulator, WORLDS, WORLDS_HOLDOUT


def replay(summary_path):
    folder = summary_path.parent
    trial = json.loads(summary_path.read_text())
    world = {**WORLDS, **WORLDS_HOLDOUT}[trial['scene']]
    with (folder/'track.csv').open() as stream:
        last = list(csv.DictReader(stream))[-1]
    pose = tuple(float(last[key]) for key in ('x', 'y', 'yaw'))
    velocity = tuple(float(last[key]) for key in ('v', 'w'))
    with np.load(folder/'observed.npz') as saved:
        sim = Simulator(replace(world, start=pose), resolution=float(saved['resolution']))
        sim.x0, sim.y0 = saved['origin']
        sim.observed = saved['observed']
    sim.observed.flags.writeable = False
    sim.velocity = velocity
    initial_gap = math.dist(pose[:2], world.goal[:2])
    if not math.isclose(initial_gap, trial['goal_gap_m'], abs_tol=1e-9):
        raise ValueError(f'{folder}: last pose does not match the saved result')
    # Count full intervals that begin AND end at zero, excluding the deceleration step.
    held = 0
    first_zero = 0 if velocity == (0., 0.) else None
    for tick in range(1, 31):
        was_zero = sim.velocity == (0., 0.)
        sim.step(0., 0.)
        is_zero = sim.velocity == (0., 0.)
        if is_zero and first_zero is None:
            first_zero = tick
        held = held + 1 if was_zero and is_zero else 0
        if held >= 3:
            break
    data = sim.summary()
    final_gap = data['goal_gap_m']
    yaw_gap = abs(math.remainder(sim.pose[2] - world.goal[2], 2*math.pi))
    return dict(scene=world.name, native=trial['native'], original_status=trial['status'],
                start_v_mps=velocity[0], start_w_radps=velocity[1],
                added_distance_m=data['distance_m'], added_rotation_rad=data['absolute_yaw_rad'],
                first_zero_s=None if first_zero is None else first_zero / 10,
                zero_hold_s=held/10, added_time_s=tick/10, terminal_x=sim.pose[0],
                terminal_y=sim.pose[1], terminal_yaw=sim.pose[2], initial_gap_m=initial_gap,
                final_gap_m=final_gap, in_goal_tolerance=int(final_gap <= world.xy_tol and
                    (world.yaw_tol < 0 or yaw_gap <= world.yaw_tol)),
                guard_rejections=data['guard_rejections'], truth_rejections=data['truth_rejections'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bench', type=Path)
    root = parser.parse_args().bench
    records = [replay(p) for p in sorted(root.glob('*/*/summary.json'))]
    if not records:
        raise ValueError(f'{root}: no trials found')
    with (root/'terminal_stop.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
