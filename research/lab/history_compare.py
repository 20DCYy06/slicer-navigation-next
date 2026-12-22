"""Matched cold vs. seeded solves on the first stationary snapshot after a new goal."""
import argparse
import csv
import json
from pathlib import Path
import subprocess


def compare(data, task, directory, binary):
    meta = json.loads((directory/(task+'.json')).read_text())
    src = data/task
    if not src.with_suffix('.json').exists():
        src = data/'other'/task
    cfg = json.loads(src.with_suffix('.json').read_text())
    seed = ['--history', str(directory/(task+'.band'))]
    args = [str(binary), str(src.with_suffix('.json')), str(src.with_suffix('.bin')),
            '--grids', str(src.with_suffix('.grids.gz')), '--end', str(meta['start_s']+.001),
            '--repeat', '3', '--check', str(cfg['feasibility_check_no_poses'])]
    for mode, more in [('clean', []), ('ref', seed), ('geometry', seed+['--geometric-dt']),
                       ('expire', seed+['--expire-ms', '250'])]:
        file = directory/(task+'-'+mode+'.csv')
        if not file.exists():
            tmp = file.with_suffix('.partial')
            with tmp.open('w') as f:
                subprocess.run(args + more, stdout=f, check=True)
            tmp.replace(file)
        with file.open() as f:
            rows = list(csv.DictReader(f))
        if (len(rows) != 3 or any(int(r['rep']) != i or abs(float(r['t'])-meta['start_s']) > 1.e-6
                                  or int(r['field_n']) != meta['field_n'] for i,r in enumerate(rows))):
            raise ValueError(('not one matched snapshot', file))
        r = rows[0]
        yield dict(meta, mode=mode, first_n=r['n'], first_m=round(float(r['length']),4),
                   first_reject=r['reject_i'], first_ms=round(float(r['solver_ms']),2),
                   reset=r['reset'], next_n=rows[1]['n'], next_ms=round(float(rows[1]['solver_ms']),2),
                   last_n=rows[2]['n'], last_ms=round(float(rows[2]['solver_ms']),2),
                   usable=sum(int(x['ok']) and x['reset']=='0' and float(x['v'])>=-.01 and
                              float(x['solver_ms'])<=250. for x in rows))


if __name__ == '__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('data',type=Path,help='series.py inputs. Store extractions and the checker in data/history')
    ap.add_argument('out',type=Path)
    args=ap.parse_args()
    h=args.data/'history'
    rows=[r for path in sorted(h.glob('???.band')) for r in compare(args.data,path.stem,h,h/'checker')]
    with args.out.open('w',newline='') as f:
        w=csv.DictWriter(f,rows[0].keys(),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
