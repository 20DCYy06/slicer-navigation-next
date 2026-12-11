"""Regression checks for the observation/braking sweep with partial rear visibility."""
import numpy as np
from worlds import Simulator, WORLDS, WORLDS_HOLDOUT, body_distance


def main():
    world = WORLDS['open_far']
    for command, should_pass in [((.254, .305), True), ((.2071459, -.2672858), True), ((0., .4), False), ((-.08, 0.), False)]:
        sim = Simulator(world)
        for _ in range(10):
            assert sim.step(*command) == should_pass, (command, sim.pose)
            sim.observe()
    sim = Simulator(world)
    for _ in range(28):
        assert sim.step(.3, 0.)
        sim.observe()
    for _ in range(5):
        assert sim.step(0., 0.)
    for _ in range(8):
        assert sim.step(-.1, 0.)
    assert sim.summary()['reverse_m'] > 0.
    s = Simulator(WORLDS['gate_occlusion'])
    s.pose = (10., 13., 0.)
    s.observe()

    def cell(x, y):
        return int(s.observed[int((y-s.y0)/s.resolution), int((x-s.x0)/s.resolution)])

    assert cell(11.5, 13.) == 0
    assert cell(12.01, 13.) == 100
    assert cell(13.01, 13.) == -1
    s.pose = (31., 23., 0.)
    s.observe()
    assert cell(12.01, 13.) == 100 and cell(13.01, 13.) == -1
    for world in WORLDS_HOLDOUT.values():
        sim = Simulator(world)
        assert sim.summary()['min_truth_clearance_m'] > 0
        # Hidden validation only. Confirm each holdout requires going around an obstacle.
        assert any(body_distance((1-t)*np.asarray(world.start)+t*np.asarray(world.goal), sim._obstacles) == 0.
                   for t in np.linspace(0., 1., 101))
    print('simulator geometry, rear occlusion, observed braking, retention and holdouts passed')


if __name__ == '__main__':
    main()
