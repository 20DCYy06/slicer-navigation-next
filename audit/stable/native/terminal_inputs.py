"""Pair the optimizer inputs at the last available global pose before publication.
Use only untruncated, short map paths. Duplicate retries in the same stationary
pose should not dominate the distribution. All angles in radians in terminal.in.
"""
from pathlib import Path
import json, numpy as np, sys

def prior(data, stamp):
    i = np.searchsorted(data[:, 1], stamp, side='right') - 1
    if i < 0 or stamp - data[i, 1] > .25:
        return None
    return data[i]

def records(d):
    a = json.loads((d/'trial.json').read_text())
    if len(a['target']) != 2:
        return
    poses = np.loadtxt(d/'estimated.csv', delimiter=',')
    twists = np.loadtxt(d/'continuous.csv', delimiter=',')
    used = set()
    for t, stamp, frame, pts in json.loads((d/'plans.json').read_text()):
        if frame != 'map' or len(pts) < 2 or t < a['start']:
            continue
        robot, twist = prior(poses,t), prior(twists,t)
        if robot is None or twist is None:
            continue
        q = np.array(pts)
        dist = np.linalg.norm(q[-1]-robot[2:4])
        if np.linalg.norm(q[-1]-a['target']) > 1.e-5 or dist <= .20:
            continue
        if np.linalg.norm(np.diff(q,axis=0),axis=1).sum() >= 2.39:
            continue
        if np.linalg.norm(q[0]-robot[2:4]) > .20:
            continue
        key = (*np.round(robot[2:5],2), *np.round(twist[[5,7]],2))
        if key in used:
            continue
        used.add(key)
        yield [d.parent.name+'-'+d.name, t-a['start'], *robot[2:5], twist[5], twist[7], len(pts), *q.ravel()]

if __name__=='__main__':
    with open('terminal.in', 'w') as dst:
        for k in sys.argv[1:]:
            for d in sorted(Path(k).glob('leg-*')):
                if (d/'finished').exists():
                    for row in records(d):
                        print(*row,file=dst)
