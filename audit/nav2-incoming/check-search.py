"""Check returned A* poses independently of Nav2 grid rasterization.
Read the same archived CSVs as the arm64 probe and report per-case failures.
Only the returned poses imply a sampled-path collision. Interpolation is diagnostic.
"""
import csv
import gzip
import math
from itertools import groupby
from pathlib import Path
import runpy
import sys

here = Path(__file__).resolve().parent
sat = runpy.run_path(str(here / 'check-rectangle.py'))['separation']

def boundaries(p, mid):
    x, y, a = p
    c, s = math.cos(a), math.sin(a)
    x += mid*c
    y += mid*s
    dx, dy = .14*abs(c)+.18*abs(s), .18*abs(c)+.14*abs(s)
    return 1000*min(x-dx, 2.5-x-dx, y-dy, 2.5-y-dy)


def segment(p, q):
    dx, dy, da = q[0]-p[0], q[1]-p[1], math.remainder(q[2]-p[2], math.tau)
    # Each corner advances at most 1 mm per step along this interpolant.
    divisions = max(1, math.ceil((math.hypot(dx, dy)+.26*abs(da))/.001))
    for k in range(divisions):
        u = k/divisions
        yield p[0]+dx*u, p[1]+dy*u, p[2]+da*u


def evaluate(rows):
    first = rows[0]
    front = float(first["front"])
    y = int(first["cell_y"])
    mid = front-.14
    if first["valid"] == "0":
        assert len(rows)==1 and first["i"] == "-1"
        return (0,) + ("",)*8
    path = [(.05*float(r["x"]), .05*float(r["y"]), float(r["yaw"])) for r in rows]
    assert all(int(r['i']) == i for i, r in enumerate(rows))
    assert math.dist(path[0][:2], (.825, 1.225-.075*(y-24))) < 1e-5
    assert math.dist(path[-1][:2], (1.225, 1.225)) < 1e-5
    size = sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:]))
    edge = min(boundaries(p, mid) for p in path)
    native = tuple(sum(int(r[k]) for r in rows) for k in ("grid_hit", "perimeter_hit", "fill_hit"))
    if first["field"] == "0":
        return (len(path), round(size, 5), "", "", "", round(edge, 3), *native)
    distances = [sat(p,16,y,mid) for p in path]
    assert min(distances[0], distances[-1]) > 0
    dense = min(sat(p,16,y,mid) for a,b in zip(path, path[1:]) for p in segment(a,b))
    return (len(path), round(size, 5), sum(d < 0 for d in distances), round(min(distances), 3),
            round(min(dense, distances[-1]), 3), round(edge, 3), *native)


if __name__ == '__main__':
    folder = Path(sys.argv[1])
    out = csv.writer(sys.stdout,lineterminator='\n')
    out.writerow('build,front,cell_y,field,max_length,valid,expansions,poses,metres,overlap_count,axis_gap_mm,interpolated_gap_mm,edge_mm,grid_hits,perimeter_hits,fill_hits'.split(','))
    keys = 'front,cell_y,field,max_length,valid,expansions'.split(',')
    for version in ['red','green']:
        for length in [0,60]:
            src = folder / f'search-{version}-{length}.csv'
            stream = src.open() if src.exists() else gzip.open(str(src)+'.gz','rt')
            with stream:
                for case, rows in groupby(csv.DictReader(stream), lambda r: tuple(r[k] for k in keys)):
                    out.writerow([version,*case,*evaluate(list(rows))])
