"""Repeat three tasks with small signed lateral and heading offsets, using unchanged plugins."""
import argparse
from dataclasses import replace
import math
from pathlib import Path

from online import evaluate
from worlds import WORLDS, WORLDS_HOLDOUT


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--kind', required=True)
    parser.add_argument('--out', required=True, type=Path)
    args = parser.parse_args()
    for world in (WORLDS['corridor_085'], WORLDS['u_trap'], WORLDS_HOLDOUT['buildings_staggered']):
        x, y, yaw = world.start
        for sign, label in ((1, 'left'), (-1, 'right')):
            shift = sign * .05
            start = (x - shift * math.sin(yaw), y + shift * math.cos(yaw),
                     yaw + sign * math.radians(5))
            evaluate(replace(world, start=start), args.kind,
                     args.out / args.kind / world.name / label, 180)
