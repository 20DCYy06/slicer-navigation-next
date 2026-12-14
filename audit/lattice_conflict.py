"""Offline, synthetic Smac recheck. Run beside build/nav2_worker in the study environment."""
import json
import os
from pathlib import Path
import shutil
import tempfile

import numpy as np
import yaml

from terminal import Native, field_params

# Artificial regression fixture reduced from the shape of an indoor conflict.
# Cell indices are (x, y). This is not an observation map for navigation.
CELLS = [(27, 21), (28, 21), (29, 21), (30, 21), (26, 22), (25, 23),
         (54, 25), (38, 26), (39, 26), (14, 31), (15, 31), (6, 33),
         (20, 33), (22, 33), (41, 33), (48, 33), (31, 41), (32, 42),
         (48, 45), (60, 46)]


def compare(worker):
    start = (.05, -.0864, 0.)
    target = (.9617, 1.8162, 1.1)
    origin = (-1., -1.)
    resolution = .05
    args = start, target, (*origin, resolution), (0., 0.)
    for label, cells in [('open', []), ('obstacles', CELLS)]:
        image = np.zeros((80, 78), dtype=np.uint8)
        for x, y in cells:
            image[y, x] = 254
        result = worker.step(image, *args, plan=1)
        path = np.asarray(result['global_plan'])
        if not len(path):
            raise RuntimeError(f'{label}: no path returned')
        checked = worker.step(None, *args, path=path)
        xy = np.floor((path[:, :2] - origin) / resolution).astype(int)
        inside = np.all((xy >= 0) & (xy < image.shape[::-1]))
        if not inside:
            raise RuntimeError(f'{label}: path outside grid')
        hits = np.flatnonzero(image[xy[:, 1], xy[:, 0]] == 254)
        print(json.dumps(dict(case=label, points=len(path), hard_centers=hits.tolist(),
                              polygon_valid=bool(checked['path_valid']))))


def main():
    if not os.getenv('NAV2_ROOTFS'):
        raise SystemExit('Set NAV2_ROOTFS to the extracted study image')
    folder = Path(__file__).resolve().parents[1] / 'research/mature_navigation/indoor'
    config = field_params(yaml.safe_load((folder / 'jazzy_nav.yaml').read_text()))
    config['Goal'] = {'stateful': False}
    config['Follow']['desired_linear_vel'] = .12
    here = Path.cwd()
    with tempfile.TemporaryDirectory() as scratch:
        (Path(scratch) / 'build').mkdir()
        shutil.copy2(here / 'build/nav2_worker', Path(scratch) / 'build')
        try:
            os.chdir(scratch)
            Path('params.yaml').write_text(yaml.safe_dump({'/**': {'ros__parameters': config}}))
            with Native('params.yaml', xy=.07) as worker:
                compare(worker)
        finally:
            os.chdir(here)


if __name__ == '__main__':
    main()
