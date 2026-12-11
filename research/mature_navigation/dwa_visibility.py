"""Compare native DWA startup from identical poses with two simulated laser fields of view."""
import argparse
import json
from pathlib import Path

import numpy as np
import worlds
from ros1_runner import Session


def run(folder):
    readings = {}
    for label, angles in [('front270', worlds.ANGLES), ('panorama360', np.deg2rad(np.arange(-180.,180.,.5)))]:
        worlds.ANGLES = angles
        sim = worlds.Simulator(worlds.WORLDS['open_far'])
        sim.observe()
        goal = (sim.pose[0] + 4., sim.pose[1], 0.)
        with Session(folder/label, 'dwa') as worker:
            for step in range(12):
                command = worker.step(sim.costmap(), sim.resolution, sim.x0, sim.y0, sim.pose,
                                      sim.velocity, goal, replan=step == 0)
                sim.step(command['vx'],command['wz'])
        readings[label] = dict(global_valid=command['global_valid'], local_valid=command['valid'],
                               distance_m=sim.summary()['distance_m'])
    (folder/'result.json').write_text(json.dumps(readings,indent=2)+'\n')
    print(readings)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    run(parser.parse_args().out)
