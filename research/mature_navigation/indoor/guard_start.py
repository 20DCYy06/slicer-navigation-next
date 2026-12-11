"""Compare the two Guard versions on archived starting commands; never run a planner."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys
import time
import types

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'src/slicer_base/src'))
sys.path.insert(0, str(HERE.parent))
from slicer_base import motion_guard
from worlds import Simulator, WORLDS, WORLDS_HOLDOUT


def baseline():
    module = types.ModuleType('slicer_base.frozen_motion_guard')
    module.__package__ = 'slicer_base'
    sys.modules[module.__name__] = module
    code = subprocess.check_output(['git','show','6392020:src/slicer_base/src/slicer_base/motion_guard.py'],
                                   cwd=ROOT, text=True)
    exec(compile(code, '6392020:motion_guard.py', 'exec'), module.__dict__)
    return module


def run(data, output):
    original = baseline()
    profile = yaml.safe_load((HERE/'motion.yaml').read_text())
    records = []
    for world in {**WORLDS, **WORLDS_HOLDOUT}.values():
        for kind in ('lattice-rpp','teb'):
            with (data/kind/world.name/'track.csv').open() as rows:
                track = csv.DictReader(rows)
                tick_zero = next(track)
                first = tick_zero
                while first['guard_accepted'] != '1' or not (float(first['v']) or float(first['w'])):
                    first = next(track)
            sim = Simulator(world)
            grid = dict(origin=(sim.x0,sim.y0,0.), resolution=sim.resolution, width=sim.observed.shape[1],
                        height=sim.observed.shape[0],data=sim.observed.ravel().tolist())
            def evaluate(library, row):
                guard = library.MotionGuard(library.MotionLimits(profile))
                trace = library.GuardTrace()
                requested = float(row['command_v']), float(row['command_w'])
                started = time.perf_counter()
                sent, reason = guard.command(requested, (0.,0.), .05, world.start, (0.,0.,0.), grid, 1, trace)
                return dict(requested=requested, command=sent, reason=reason,
                            cause=trace.checks[trace.trigger].cause if trace.trigger else '',
                            elapsed_ms=(time.perf_counter()-started)*1000)
            record = dict(scene=world.name, kind=kind, first_moving_t=float(first['t']),
                          before=evaluate(original, first), after=evaluate(motion_guard, first),
                          tick_zero_after=evaluate(motion_guard, tick_zero),
                          tick_zero_simulated_accepted=bool(int(tick_zero['guard_accepted'])))
            records.append(record)
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(records, indent=2)+'\n')
    for key in ('before','after'):
        print(key, sum(r[key]['reason']=='' for r in records), '/', len(records))
    assert all(r['before']['cause'] == 'unknown' and not r['after']['reason'] for r in records)
    assert all(bool(r['tick_zero_after']['reason']) != r['tick_zero_simulated_accepted'] for r in records)
    print('raw first ticks agree with simulator', len(records), '/', len(records))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bench', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    run(args.bench,args.out)
